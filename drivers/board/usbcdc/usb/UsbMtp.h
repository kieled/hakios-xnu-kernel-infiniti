/* SPDX-License-Identifier: MIT
 * UsbMtp.h -- Freestanding USB Still Image / MTP 1.1 & Microsoft OS 1.0 Descriptors.
 *
 * Compliant with:
 *   - USB Still Image Capture Device Definition Rev 1.0 (Class 0x06 / 0x01 / 0x01)
 *   - Media Transfer Protocol (MTP) v1.1 Specification
 *   - Microsoft OS 1.0 Descriptors Specification (String 0xEE "MSFT100" +
 *     Extended Compat ID Feature Descriptor wIndex=4, compatibleID="MTP")
 *   - Zero floating-point arithmetic (FP_ARITH=0), zero dynamic allocation.
 */
#ifndef USB_MTP_H
#define USB_MTP_H

#include <stddef.h>
#include <stdint.h>

/* USB Still Image / MTP 1.1 Interface Classification */
#define USB_MTP_CLASS                    0x06u
#define USB_MTP_SUBCLASS                 0x01u
#define USB_MTP_PROTOCOL                 0x01u

/* Composite Interface & Endpoint Geometry (IF 6, physical EPs 14 / 15 / 17) */
#define USB_MTP_IF_NUM                   6u
#define USB_MTP_STR_IDX                  5u
#define USB_MTP_EP_OUT_ADDR              0x07u
#define USB_MTP_EP_IN_ADDR               0x87u
#define USB_MTP_EP_INTR_ADDR             0x88u
#define USB_MTP_INTR_MAX_PACKET          28u
#define USB_MTP_BULK_DMA_BYTES           32768u

/* Microsoft OS 1.0 Descriptors (driverless Windows 10/11 WpdMtp.dll binding) */
#define USB_MTP_MS_OS_STR_IDX            0xEEu
#define USB_MTP_MS_VENDOR_CODE           0x01u
#define USB_MTP_MS_WINDEX_COMPAT_ID      0x0004u
#define USB_MTP_MS_WINDEX_EXT_PROPS      0x0005u
#define USB_MTP_MS_OS_STR_BYTES          18u
#define USB_MTP_MS_COMPAT_ID_BYTES       40u
#define USB_MTP_MS_EXT_PROPS_HDR_BYTES   10u

/* USB Still Image Class-Specific EP0 Control Requests (Section 5.2) */
#define USB_MTP_REQ_CANCEL               0x64u
#define USB_MTP_REQ_GET_EXT_EVENT_DATA   0x65u
#define USB_MTP_REQ_DEVICE_RESET         0x66u
#define USB_MTP_REQ_GET_DEVICE_STATUS    0x67u

/* Still Image Cancel & Device Status Codes (PIMA 15740) */
#define USB_MTP_CANCEL_CODE              0x4001u
#define USB_MTP_CANCEL_REQ_BYTES         6u
#define USB_MTP_DEV_STATUS_BYTES         4u
#define USB_MTP_DEV_STATUS_OK            0x2001u
#define USB_MTP_DEV_STATUS_BUSY          0x2019u
#define USB_MTP_DEV_STATUS_CANCELLED     0x201Fu

static inline uint16_t usb_mtp_get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t usb_mtp_get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void usb_mtp_put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static inline void usb_mtp_put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

/* Build 18-byte Microsoft OS 1.0 String Descriptor (index 0xEE, "MSFT100"). */
static inline uint32_t usb_mtp_build_ms_os_string(uint8_t out[USB_MTP_MS_OS_STR_BYTES])
{
    static const uint8_t desc[USB_MTP_MS_OS_STR_BYTES] = {
        USB_MTP_MS_OS_STR_BYTES, 0x03u,
        'M', 0x00u, 'S', 0x00u, 'F', 0x00u, 'T', 0x00u,
        '1', 0x00u, '0', 0x00u, '0', 0x00u,
        USB_MTP_MS_VENDOR_CODE, 0x00u
    };
    uint32_t i;
    for (i = 0u; i < USB_MTP_MS_OS_STR_BYTES; ++i) {
        out[i] = desc[i];
    }
    return USB_MTP_MS_OS_STR_BYTES;
}

/* Build 40-byte Microsoft OS 1.0 Extended Compat ID Feature Descriptor (wIndex=4).
 * Binds composite interface `first_if` (6) to compatibleID="MTP" for Windows WpdMtp.dll
 * while leaving COM6 (IF 0..1), COM7 (IF 2..3), and CDC-NCM (IF 4..5) completely untouched. */
static inline uint32_t usb_mtp_build_ms_compat_id(uint8_t out[USB_MTP_MS_COMPAT_ID_BYTES],
                                                  uint8_t first_if)
{
    uint32_t i;
    for (i = 0u; i < USB_MTP_MS_COMPAT_ID_BYTES; ++i) {
        out[i] = 0u;
    }
    /* Header (16 bytes) */
    usb_mtp_put_le32(out + 0u, USB_MTP_MS_COMPAT_ID_BYTES); /* dwLength = 40 */
    usb_mtp_put_le16(out + 4u, 0x0100u);                    /* bcdVersion = 1.00 */
    usb_mtp_put_le16(out + 6u, USB_MTP_MS_WINDEX_COMPAT_ID);/* wIndex = 0x0004 */
    out[8u] = 1u;                                           /* bCount = 1 function */
    /* bytes 9..15 reserved = 0 */

    /* Function Section 0 (24 bytes at offset 16) */
    out[16u] = first_if;                                    /* bFirstInterfaceNumber = 6 */
    out[17u] = 1u;                                          /* bReserved = 1 (required by MS spec) */
    out[18u] = 'M';
    out[19u] = 'T';
    out[20u] = 'P';
    /* bytes 21..25 compatibleID zero-padding, 26..33 subCompatibleID zero, 34..39 reserved zero */
    return USB_MTP_MS_COMPAT_ID_BYTES;
}

/* Build 10-byte empty Microsoft OS 1.0 Extended Properties Header (wIndex=5). */
static inline uint32_t usb_mtp_build_ms_ext_props_empty(uint8_t out[USB_MTP_MS_EXT_PROPS_HDR_BYTES])
{
    usb_mtp_put_le32(out + 0u, USB_MTP_MS_EXT_PROPS_HDR_BYTES);
    usb_mtp_put_le16(out + 4u, 0x0100u);
    usb_mtp_put_le16(out + 6u, USB_MTP_MS_WINDEX_EXT_PROPS);
    usb_mtp_put_le16(out + 8u, 0x0000u); /* wCount = 0 */
    return USB_MTP_MS_EXT_PROPS_HDR_BYTES;
}

/* Build 4-byte Still Image GetDeviceStatus (0x67) response payload. */
static inline uint32_t usb_mtp_build_device_status(uint8_t out[USB_MTP_DEV_STATUS_BYTES],
                                                   uint16_t status_code)
{
    usb_mtp_put_le16(out + 0u, USB_MTP_DEV_STATUS_BYTES);
    usb_mtp_put_le16(out + 2u, status_code);
    return USB_MTP_DEV_STATUS_BYTES;
}

/* Parse 6-byte Still Image Cancel Request (0x64) DATA OUT payload. */
static inline int usb_mtp_parse_cancel_req(const uint8_t buf[USB_MTP_CANCEL_REQ_BYTES],
                                           uint32_t *txid_out)
{
    uint16_t code;
    if (!buf) return 0;
    code = usb_mtp_get_le16(buf + 0u);
    if (code != USB_MTP_CANCEL_CODE) return 0;
    if (txid_out) *txid_out = usb_mtp_get_le32(buf + 2u);
    return 1;
}

/* Return 1 iff an MTP/PTP Bulk container of `total_bytes` requires a trailing 0-byte ZLP. */
static inline int usb_mtp_needs_zlp(uint64_t total_bytes, uint32_t max_packet_size)
{
    if (total_bytes == 0u || max_packet_size == 0u) return 0;
    return (total_bytes % (uint64_t)max_packet_size) == 0u ? 1 : 0;
}

#endif /* USB_MTP_H */
