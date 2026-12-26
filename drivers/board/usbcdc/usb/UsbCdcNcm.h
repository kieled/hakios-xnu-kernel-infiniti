/* SPDX-License-Identifier: MIT
 * UsbCdcNcm.h -- Freestanding USB-IF CDC-NCM 1.0 + NTB16 framing engine.
 *
 * Compliant with USB-IF CDC NCM 1.0 (Errata 1), Windows 10/11 in-box UsbNcm.sys,
 * macOS AppleUSBNCM, and Linux cdc_ncm:
 *   - 16-bit NTB (NTH16 + NDP16 "NCM0" / "NCM1" RX support)
 *   - wNdpInDivisor = wNdpOutDivisor = 4 (>= 4 power-of-2 required by UsbNcm.sys)
 *   - wNdpInAlignment = wNdpOutAlignment = 4, remainder = 0
 *   - dwNtbInMaxSize = dwNtbOutMaxSize = 16384 (16 KiB, fits inside existing 128 KiB DMA arena)
 *   - Zero floating point (FP_ARITH=0), zero dynamic allocation, strict overflow/cycle guards.
 */
#ifndef USB_CDC_NCM_H
#define USB_CDC_NCM_H

#include <stddef.h>
#include <stdint.h>

/* USB-IF CDC-NCM 1.0 class / subclass / protocol codes */
#define USB_CDC_CLASS_COMM              0x02u
#define USB_CDC_SUBCLASS_NCM            0x0Du
#define USB_CDC_PROTOCOL_NONE           0x00u
#define USB_CDC_CLASS_DATA              0x0Au
#define USB_CDC_DATA_PROTOCOL_NTB       0x01u

/* CDC Functional Descriptor subtypes */
#define USB_CDC_DESC_CS_INTERFACE       0x24u
#define USB_CDC_SUBTYPE_HEADER          0x00u
#define USB_CDC_SUBTYPE_UNION           0x06u
#define USB_CDC_SUBTYPE_ETHERNET        0x0Fu
#define USB_CDC_SUBTYPE_NCM             0x1Au

/* CDC-NCM 1.0 Class-Specific Control Requests */
#define USB_NCM_REQ_SET_ETH_MCAST       0x40u
#define USB_NCM_REQ_SET_ETH_PKT_FILTER  0x43u
#define USB_NCM_REQ_GET_NTB_PARAMETERS  0x80u
#define USB_NCM_REQ_GET_NET_ADDRESS     0x81u
#define USB_NCM_REQ_SET_NET_ADDRESS     0x82u
#define USB_NCM_REQ_GET_NTB_FORMAT      0x83u
#define USB_NCM_REQ_SET_NTB_FORMAT      0x84u
#define USB_NCM_REQ_GET_NTB_INPUT_SIZE  0x85u
#define USB_NCM_REQ_SET_NTB_INPUT_SIZE  0x86u
#define USB_NCM_REQ_GET_MAX_DGRAM_SIZE  0x87u
#define USB_NCM_REQ_SET_MAX_DGRAM_SIZE  0x88u
#define USB_NCM_REQ_GET_CRC_MODE        0x89u
#define USB_NCM_REQ_SET_CRC_MODE        0x8Au

/* CDC-NCM Interrupt IN Notifications */
#define USB_NCM_NOTIF_NETWORK_CONN      0x00u
#define USB_NCM_NOTIF_SPEED_CHANGE      0x2Au

/* NTB16 Wire Signatures (Little-Endian) */
#define USB_NCM_NTH16_SIGNATURE         0x484D434Eu /* "NCMH" */
#define USB_NCM_NDP16_SIGNATURE_NOCRC   0x304D434Eu /* "NCM0" */
#define USB_NCM_NDP16_SIGNATURE_CRC     0x314D434Eu /* "NCM1" */
#define USB_NCM_NTH16_LEN               12u
#define USB_NCM_NDP16_HDR_LEN           8u
#define USB_NCM_NDP16_ENTRY_LEN         4u

/* Framing & Buffer Geometry */
#define USB_NCM_ETH_MIN_FRAME           14u
#define USB_NCM_ETH_MAX_SEGMENT         1514u
#define USB_NCM_ETH_MAX_FRAME           1518u /* allows 802.1Q VLAN tag */
#define USB_NCM_NTB_MIN_SIZE            2048u
#define USB_NCM_NTB_MAX_SIZE            16384u
#define USB_NCM_NDP_DIVISOR             4u    /* >= 4 power-of-2 (UsbNcm.sys requirement) */
#define USB_NCM_NDP_REMAINDER           0u
#define USB_NCM_NDP_ALIGNMENT           4u
#define USB_NCM_MAX_DATAGRAMS           32u
#define USB_NCM_MAX_NDPS_PER_NTB        8u
#define USB_NCM_PARAMS_BYTES            28u
#define USB_NCM_NOTIF_CONN_BYTES        8u
#define USB_NCM_NOTIF_SPEED_BYTES       16u

/* Deterministic locally-administered unicast MAC pair:
 *   Host-side NIC (iMACAddress string descriptor): 02:78:9A:00:00:01
 *   Device-side XNU en1 ifnet:                     02:78:9A:00:00:02
 * Distinct MACs avoid Windows/macOS duplicate-MAC ARP drops. */
#define USB_NCM_HOST_MAC_HEX            "02789A000001"
#define USB_NCM_DEV_MAC_BYTES           { 0x02u, 0x78u, 0x9Au, 0x00u, 0x00u, 0x02u }

/* NTB16 unpack result codes */
enum usb_ncm_status {
    USB_NCM_OK              = 0,
    USB_NCM_ERR_ARG         = -1,
    USB_NCM_ERR_SHORT       = -2,
    USB_NCM_ERR_BAD_NTH     = -3,
    USB_NCM_ERR_BAD_NDP     = -4,
    USB_NCM_ERR_CYCLE       = -5,
    USB_NCM_ERR_OVERFLOW    = -6,
    USB_NCM_ERR_NO_SPACE    = -7
};

struct usb_ncm_unpack_result {
    uint32_t datagrams_ok;
    uint32_t datagrams_bad;
    uint32_t ndps_walked;
    uint16_t sequence;
    uint16_t block_length;
};

struct usb_ncm_ntb16_entry {
    uint16_t index;
    uint16_t length;
};

struct usb_ncm_ntb16_builder {
    uint8_t *buf;
    uint32_t max_ntb_bytes;
    uint32_t max_datagrams;
    uint32_t cursor;
    uint32_t count;
    uint16_t sequence;
    struct usb_ncm_ntb16_entry entries[USB_NCM_MAX_DATAGRAMS];
};

typedef int (*usb_ncm_rx_frame_cb)(void *cookie, const uint8_t *frame, uint32_t len);

static inline uint16_t usb_ncm_get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t usb_ncm_get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void usb_ncm_put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void usb_ncm_put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline uint32_t usb_ncm_align4(uint32_t v)
{
    return (v + 3u) & ~3u;
}

static inline void usb_ncm_copy_bytes(uint8_t *dst, const uint8_t *src, uint32_t n)
{
    while (n >= 8u) {
        uint64_t v;
        __builtin_memcpy(&v, src, sizeof(v));
        __builtin_memcpy(dst, &v, sizeof(v));
        dst += 8u;
        src += 8u;
        n -= 8u;
    }
    while (n--) {
        *dst++ = *src++;
    }
}

static inline void usb_ncm_zero_bytes(uint8_t *dst, uint32_t n)
{
    while (n--) {
        *dst++ = 0u;
    }
}

/* Fill standard 28-byte GET_NTB_PARAMETERS response (CDC-NCM 1.0 Table 6-3). */
static inline void usb_ncm_build_ntb_parameters(uint8_t out[USB_NCM_PARAMS_BYTES])
{
    usb_ncm_zero_bytes(out, USB_NCM_PARAMS_BYTES);
    usb_ncm_put_le16(out + 0u,  (uint16_t)USB_NCM_PARAMS_BYTES);  /* wLength = 28 */
    usb_ncm_put_le16(out + 2u,  0x0001u);                         /* bmNtbFormatsSupported: NTB-16 */
    usb_ncm_put_le32(out + 4u,  USB_NCM_NTB_MAX_SIZE);            /* dwNtbInMaxSize = 16384 */
    usb_ncm_put_le16(out + 8u,  (uint16_t)USB_NCM_NDP_DIVISOR);   /* wNdpInDivisor = 4 */
    usb_ncm_put_le16(out + 10u, (uint16_t)USB_NCM_NDP_REMAINDER); /* wNdpInPayloadRemainder = 0 */
    usb_ncm_put_le16(out + 12u, (uint16_t)USB_NCM_NDP_ALIGNMENT); /* wNdpInAlignment = 4 */
    usb_ncm_put_le16(out + 14u, 0u);                              /* wReserved */
    usb_ncm_put_le32(out + 16u, USB_NCM_NTB_MAX_SIZE);            /* dwNtbOutMaxSize = 16384 */
    usb_ncm_put_le16(out + 20u, (uint16_t)USB_NCM_NDP_DIVISOR);   /* wNdpOutDivisor = 4 */
    usb_ncm_put_le16(out + 22u, (uint16_t)USB_NCM_NDP_REMAINDER); /* wNdpOutPayloadRemainder = 0 */
    usb_ncm_put_le16(out + 24u, (uint16_t)USB_NCM_NDP_ALIGNMENT); /* wNdpOutAlignment = 4 */
    usb_ncm_put_le16(out + 26u, (uint16_t)USB_NCM_MAX_DATAGRAMS); /* wNtbOutMaxDatagrams = 32 */
}

/* Fill 8-byte NETWORK_CONNECTION Interrupt IN notification (CDC 1.2 §6.3.1). */
static inline void usb_ncm_build_notif_conn(uint8_t out[USB_NCM_NOTIF_CONN_BYTES],
                                            uint16_t comm_iface, int connected)
{
    out[0] = 0xA1u;
    out[1] = USB_NCM_NOTIF_NETWORK_CONN;
    usb_ncm_put_le16(out + 2u, connected ? 1u : 0u);
    usb_ncm_put_le16(out + 4u, comm_iface);
    usb_ncm_put_le16(out + 6u, 0u);
}

/* Fill 16-byte CONNECTION_SPEED_CHANGE Interrupt IN notification (CDC 1.2 §6.3.3). */
static inline void usb_ncm_build_notif_speed(uint8_t out[USB_NCM_NOTIF_SPEED_BYTES],
                                             uint16_t comm_iface,
                                             uint32_t dl_bps, uint32_t ul_bps)
{
    out[0] = 0xA1u;
    out[1] = USB_NCM_NOTIF_SPEED_CHANGE;
    usb_ncm_put_le16(out + 2u, 0u);
    usb_ncm_put_le16(out + 4u, comm_iface);
    usb_ncm_put_le16(out + 6u, 8u);
    usb_ncm_put_le32(out + 8u, dl_bps);
    usb_ncm_put_le32(out + 12u, ul_bps);
}

/* Validate and clamp host SET_NTB_INPUT_SIZE request value (CDC-NCM 1.0 §6.2.5).
 * Returns 1 if valid and writes clamped size to *effective_out, 0 if invalid (< 2048). */
static inline int usb_ncm_validate_ntb_input_size(uint32_t requested, uint32_t *effective_out)
{
    if (requested < USB_NCM_NTB_MIN_SIZE) {
        return 0;
    }
    if (requested > USB_NCM_NTB_MAX_SIZE) {
        requested = USB_NCM_NTB_MAX_SIZE;
    }
    if (effective_out) {
        *effective_out = requested;
    }
    return 1;
}

/* Begin building an NTB16 packet (NTH16 at 0, payload 4B-aligned per NCM 1.0 §3.3.4, NDP16 at tail). */
static inline int usb_ncm_ntb16_begin(struct usb_ncm_ntb16_builder *b,
                                      uint8_t *buf, uint32_t max_ntb_bytes,
                                      uint16_t sequence)
{
    if (!b || !buf || max_ntb_bytes < USB_NCM_NTB_MIN_SIZE ||
        max_ntb_bytes > USB_NCM_NTB_MAX_SIZE) {
        return USB_NCM_ERR_ARG;
    }
    b->buf = buf;
    b->max_ntb_bytes = max_ntb_bytes;
    b->max_datagrams = USB_NCM_MAX_DATAGRAMS;
    /* Reserve 12B NTH16; first datagram starts at offset 14 so IP payload (14+14=28) is 4B-aligned. */
    b->cursor = USB_NCM_NTH16_LEN;
    b->count = 0u;
    b->sequence = sequence;
    usb_ncm_zero_bytes(buf, 16u);
    return USB_NCM_OK;
}

static inline void usb_ncm_ntb16_set_max_datagrams(struct usb_ncm_ntb16_builder *b,
                                                   uint32_t max_datagrams)
{
    if (!b) return;
    if (max_datagrams == 0u || max_datagrams > USB_NCM_MAX_DATAGRAMS) {
        max_datagrams = USB_NCM_MAX_DATAGRAMS;
    }
    b->max_datagrams = max_datagrams;
}

/* Append one Ethernet frame to the NTB16 under construction.
 * Returns USB_NCM_OK if added, USB_NCM_ERR_NO_SPACE if full (caller keeps frame for next NTB),
 * or USB_NCM_ERR_ARG if frame length is outside Ethernet bounds. */
static inline int usb_ncm_ntb16_add(struct usb_ncm_ntb16_builder *b,
                                    const uint8_t *frame, uint32_t frame_len)
{
    uint32_t dg_off, dg_end, ndp_off, ndp_len, max_dgrams;

    if (!b || !b->buf || !frame ||
        frame_len < USB_NCM_ETH_MIN_FRAME || frame_len > USB_NCM_ETH_MAX_FRAME) {
        return USB_NCM_ERR_ARG;
    }
    max_dgrams = (b->max_datagrams > 0u && b->max_datagrams <= USB_NCM_MAX_DATAGRAMS)
                 ? b->max_datagrams : USB_NCM_MAX_DATAGRAMS;
    if (b->count >= max_dgrams) {
        return USB_NCM_ERR_NO_SPACE;
    }
    /* NCM 1.0 §3.3.4: align (dg_off + 14) to wNdpInDivisor=4 with remainder=0 (matches Win11 UsbNcm). */
    dg_off = usb_ncm_align4(b->cursor + USB_NCM_ETH_MIN_FRAME) - USB_NCM_ETH_MIN_FRAME;
    if (dg_off > b->max_ntb_bytes || frame_len > b->max_ntb_bytes - dg_off) {
        return USB_NCM_ERR_NO_SPACE;
    }
    dg_end = dg_off + frame_len;
    ndp_off = usb_ncm_align4(dg_end);
    /* NDP16 = 8B header + 4B * (count + 1 datagrams) + 4B terminating (0,0) */
    ndp_len = USB_NCM_NDP16_HDR_LEN + USB_NCM_NDP16_ENTRY_LEN * (b->count + 2u);
    if (ndp_off > b->max_ntb_bytes || ndp_len > b->max_ntb_bytes - ndp_off) {
        return USB_NCM_ERR_NO_SPACE;
    }
    if (dg_off > b->cursor) {
        usb_ncm_zero_bytes(b->buf + b->cursor, dg_off - b->cursor);
    }
    usb_ncm_copy_bytes(b->buf + dg_off, frame, frame_len);
    b->entries[b->count].index = (uint16_t)dg_off;
    b->entries[b->count].length = (uint16_t)frame_len;
    b->count++;
    b->cursor = dg_end;
    return USB_NCM_OK;
}

/* Finalize NTH16 + NDP16 headers. Returns total NTB16 byte length (> 0) or 0 if empty/error. */
static inline uint32_t usb_ncm_ntb16_finish(struct usb_ncm_ntb16_builder *b)
{
    uint32_t ndp_off, ndp_len, total, i;
    uint8_t *ndp;

    if (!b || !b->buf || b->count == 0u || b->count > USB_NCM_MAX_DATAGRAMS) {
        return 0u;
    }
    ndp_off = usb_ncm_align4(b->cursor);
    ndp_len = USB_NCM_NDP16_HDR_LEN + USB_NCM_NDP16_ENTRY_LEN * (b->count + 1u);
    if (ndp_off > b->max_ntb_bytes || ndp_len > b->max_ntb_bytes - ndp_off) {
        return 0u;
    }
    total = ndp_off + ndp_len;
    if (total > 0xFFFFu) {
        return 0u;
    }
    if (ndp_off > b->cursor) {
        usb_ncm_zero_bytes(b->buf + b->cursor, ndp_off - b->cursor);
    }

    /* Write NDP16 at tail */
    ndp = b->buf + ndp_off;
    usb_ncm_put_le32(ndp + 0u, USB_NCM_NDP16_SIGNATURE_NOCRC);
    usb_ncm_put_le16(ndp + 4u, (uint16_t)ndp_len);
    usb_ncm_put_le16(ndp + 6u, 0u); /* wNextNdpIndex = 0 */
    for (i = 0u; i < b->count; i++) {
        uint8_t *e = ndp + USB_NCM_NDP16_HDR_LEN + i * USB_NCM_NDP16_ENTRY_LEN;
        usb_ncm_put_le16(e + 0u, b->entries[i].index);
        usb_ncm_put_le16(e + 2u, b->entries[i].length);
    }
    /* Terminating (0, 0) entry */
    usb_ncm_put_le32(ndp + USB_NCM_NDP16_HDR_LEN + b->count * USB_NCM_NDP16_ENTRY_LEN, 0u);

    /* Write NTH16 at offset 0 */
    usb_ncm_put_le32(b->buf + 0u, USB_NCM_NTH16_SIGNATURE);
    usb_ncm_put_le16(b->buf + 4u, (uint16_t)USB_NCM_NTH16_LEN);
    usb_ncm_put_le16(b->buf + 6u, b->sequence);
    usb_ncm_put_le16(b->buf + 8u, (uint16_t)total);
    usb_ncm_put_le16(b->buf + 10u, (uint16_t)ndp_off);
    return total;
}

/* Determine whether a completed NTB16 Bulk-IN transfer requires a terminating ZLP
 * per USB-IF CDC-NCM 1.0 §3.3.1. */
static inline int usb_ncm_needs_zlp(uint32_t ntb_bytes, uint32_t ntb_in_max, uint32_t packet_size)
{
    if (ntb_bytes == 0u || packet_size == 0u) {
        return 0;
    }
    return (ntb_bytes < ntb_in_max && (ntb_bytes % packet_size) == 0u) ? 1 : 0;
}

/* Unpack a received NTB16 buffer, invoking on_frame() for every valid Ethernet frame.
 * Strictly guards against truncated packets, bad signatures, integer overflows,
 * cyclic wNextNdpIndex chains, and out-of-bounds datagram pointers. */
static inline int usb_ncm_ntb16_unpack(const uint8_t *buf, uint32_t rx_len,
                                       usb_ncm_rx_frame_cb on_frame, void *cookie,
                                       struct usb_ncm_unpack_result *res_out)
{
    struct usb_ncm_unpack_result res;
    uint32_t sig, blk_len, ndp_idx;
    uint16_t hdr_len, seq, raw_blk;
    uint32_t visited[USB_NCM_MAX_NDPS_PER_NTB];
    uint32_t total_dgrams = 0u;

    res.datagrams_ok = 0u;
    res.datagrams_bad = 0u;
    res.ndps_walked = 0u;
    res.sequence = 0u;
    res.block_length = 0u;

    if (!buf || rx_len < USB_NCM_NTH16_LEN || rx_len > USB_NCM_NTB_MAX_SIZE) {
        if (res_out) *res_out = res;
        return (!buf) ? USB_NCM_ERR_ARG : USB_NCM_ERR_SHORT;
    }

    sig = usb_ncm_get_le32(buf + 0u);
    hdr_len = usb_ncm_get_le16(buf + 4u);
    seq = usb_ncm_get_le16(buf + 6u);
    raw_blk = usb_ncm_get_le16(buf + 8u);
    ndp_idx = usb_ncm_get_le16(buf + 10u);

    if (sig != USB_NCM_NTH16_SIGNATURE || hdr_len != USB_NCM_NTH16_LEN) {
        if (res_out) *res_out = res;
        return USB_NCM_ERR_BAD_NTH;
    }

    /* Per NCM 1.0 §3.2.1: wBlockLength == 0 means use actual USB short-packet rx_len. */
    blk_len = (raw_blk == 0u) ? rx_len : (uint32_t)raw_blk;
    if (blk_len < USB_NCM_NTH16_LEN || blk_len > rx_len) {
        if (res_out) *res_out = res;
        return USB_NCM_ERR_BAD_NTH;
    }

    res.sequence = seq;
    res.block_length = (uint16_t)blk_len;

    if (ndp_idx == 0u) {
        if (res_out) *res_out = res;
        return USB_NCM_OK; /* empty NTB with no NDP */
    }

    while (ndp_idx != 0u) {
        uint32_t ndp_sig, ndp_len, next_idx, off, i;
        int has_crc;

        if (res.ndps_walked >= USB_NCM_MAX_NDPS_PER_NTB) {
            if (res_out) *res_out = res;
            return USB_NCM_ERR_CYCLE;
        }
        for (i = 0u; i < res.ndps_walked; i++) {
            if (visited[i] == ndp_idx) {
                if (res_out) *res_out = res;
                return USB_NCM_ERR_CYCLE;
            }
        }
        visited[res.ndps_walked++] = ndp_idx;

        if (ndp_idx < USB_NCM_NTH16_LEN || ndp_idx > blk_len ||
            blk_len - ndp_idx < USB_NCM_NDP16_HDR_LEN + USB_NCM_NDP16_ENTRY_LEN) {
            if (res_out) *res_out = res;
            return USB_NCM_ERR_BAD_NDP;
        }

        ndp_sig = usb_ncm_get_le32(buf + ndp_idx + 0u);
        ndp_len = usb_ncm_get_le16(buf + ndp_idx + 4u);
        next_idx = usb_ncm_get_le16(buf + ndp_idx + 6u);

        if (ndp_sig == USB_NCM_NDP16_SIGNATURE_NOCRC) {
            has_crc = 0;
        } else if (ndp_sig == USB_NCM_NDP16_SIGNATURE_CRC) {
            has_crc = 1;
        } else {
            if (res_out) *res_out = res;
            return USB_NCM_ERR_BAD_NDP;
        }

        if (ndp_len < USB_NCM_NDP16_HDR_LEN + USB_NCM_NDP16_ENTRY_LEN ||
            (ndp_len & 3u) != 0u ||
            ndp_len > blk_len - ndp_idx) {
            if (res_out) *res_out = res;
            return USB_NCM_ERR_BAD_NDP;
        }

        for (off = USB_NCM_NDP16_HDR_LEN; off + USB_NCM_NDP16_ENTRY_LEN <= ndp_len;
             off += USB_NCM_NDP16_ENTRY_LEN) {
            uint32_t dg_idx = usb_ncm_get_le16(buf + ndp_idx + off + 0u);
            uint32_t dg_len = usb_ncm_get_le16(buf + ndp_idx + off + 2u);
            uint32_t frame_len;

            if (dg_idx == 0u && dg_len == 0u) {
                break;
            }
            if (total_dgrams >= (USB_NCM_MAX_DATAGRAMS * 2u)) {
                res.datagrams_bad++;
                break;
            }
            total_dgrams++;

            if (dg_idx < USB_NCM_NTH16_LEN || dg_idx >= blk_len || dg_len > blk_len - dg_idx) {
                res.datagrams_bad++;
                continue;
            }
            if (has_crc) {
                if (dg_len < USB_NCM_ETH_MIN_FRAME + 4u) {
                    res.datagrams_bad++;
                    continue;
                }
                frame_len = dg_len - 4u;
            } else {
                frame_len = dg_len;
            }
            if (frame_len < USB_NCM_ETH_MIN_FRAME || frame_len > USB_NCM_ETH_MAX_FRAME) {
                res.datagrams_bad++;
                continue;
            }
            if (on_frame) {
                if (on_frame(cookie, buf + dg_idx, frame_len) != 0) {
                    res.datagrams_bad++;
                    continue;
                }
            }
            res.datagrams_ok++;
        }
        ndp_idx = next_idx;
    }

    if (res_out) *res_out = res;
    return USB_NCM_OK;
}

#endif /* USB_CDC_NCM_H */
