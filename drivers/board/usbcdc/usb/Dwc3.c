/* SPDX-License-Identifier: MIT
 * Derived from Asahi Linux m1n1 v1.4.17 usb_dwc3.c.
 * Extended with Dual-CDC ACM IAD (Port 0 = console/SXNU1, Port 1 = 32 KiB high-speed binary data),
 * 3rd IAD USB-IF CDC-NCM 1.0 high-speed Ethernet (16 KiB NTB16), and 4th function USB Still Image /
 * MTP 1.1 (IF 6, EPs 14/15/17, Microsoft OS 1.0 Descriptors for driverless Win11/macOS).
 */
#include "Dwc3.h"
#include "Dwc3Regs.h"
#include "UsbCdcNcm.h"
#include "UsbMtp.h"

#ifndef DWC3_ENABLE_NCM
#if defined(XNU_QCOM_USB_DEBUG) && (XNU_QCOM_USB_DEBUG)
#define DWC3_ENABLE_NCM 1
#else
#define DWC3_ENABLE_NCM 0
#endif
#endif

#ifndef DWC3_ENABLE_MTP
#if defined(XNU_QCOM_USB_DEBUG) && (XNU_QCOM_USB_DEBUG)
#define DWC3_ENABLE_MTP 1
#else
#define DWC3_ENABLE_MTP 0
#endif
#endif

#define EP_COUNT 18u
#define EP_NOTIFY 3u
#define EP_OUT 4u
#define EP_IN 5u
#define EP_DATA_NOTIFY 7u
#define EP_DATA_OUT 8u
#define EP_DATA_IN 9u
#define EP_NCM_NOTIFY 11u
#define EP_NCM_OUT 12u
#define EP_NCM_IN 13u
#define EP_MTP_OUT 14u
#define EP_MTP_IN 15u
#define EP_MTP_INTR 17u
/* In Apple Mode, reuse COM7's hardware-proven Bulk OUT/IN (EP8/EP9, 0x04/0x84, TX FIFO 4, 32 KiB DMA). */
#define EP_MUX_OUT EP_DATA_OUT
#define EP_MUX_IN  EP_DATA_IN
#define USB_MUX_EP_OUT_ADDR   0x04u
#define USB_MUX_EP_IN_ADDR    0x84u
#define USB_APPLE_PTP_STR_IDX 4u
#define USB_APPLE_MUX_STR_IDX 5u
#define USB_APPLE_NCM_MAC_STR_IDX 6u
#define EVENT_BYTES 4096u
#define TRB_OFFSET 4096u
#define BUFFER_OFFSET 8192u
#define EP_BUFFER_BYTES 4096u
#define DATA_OUT_OFFSET  0x10000u
#define DATA_IN_OFFSET   0x18000u
#define DATA_EP_BYTES    32768u
/* High-Speed (480 Mbps) Bulk-IN per-TRB pacing cap (8 x 512 B = 4 KiB, identical to COM6):
 * prevents Windows 10/11 KMDF usbser.sys ContinuousReader silent 1024 B CE_RXOVER drops while
 * keeping full 32 KiB Bulk-OUT RX and full 32 KiB SuperSpeed Bulk-IN throughput. */
#define DATA_IN_HS_BYTES 4096u
#define DWC3_DATA_ERR_STREAK_MAX 4u
#define NCM_NOTIFY_OFFSET 0x20000u
#define NCM_OUT_OFFSET    0x24000u
#define NCM_IN_OFFSET     0x28000u
#define NCM_EP_BYTES      USB_NCM_NTB_MAX_SIZE
#define MTP_INTR_OFFSET   0x2C000u
#define MTP_OUT_OFFSET    0x30000u
#define MTP_IN_OFFSET     0x38000u
#define MTP_EP_BYTES      USB_MTP_BULK_DMA_BYTES
#define TX_BYTES DWC3_TX_BYTES
#define TX_MASK  (TX_BYTES - 1u)
#define DATA_RX_MASK (DWC3_DATA_RX_BYTES - 1u)
#define DATA_TX_MASK (DWC3_DATA_TX_BYTES - 1u)
#define COMMAND_POLLS 10000u
#define CONFIG_ACTION_INIT   (0u << 30)
#define CONFIG_ACTION_MODIFY (2u << 30)

enum control_state {
    CTRL_SETUP, CTRL_IN_WAIT, CTRL_IN_ACTIVE, CTRL_OUT_WAIT, CTRL_OUT_ACTIVE,
    CTRL_STATUS_IN_WAIT, CTRL_STATUS_IN_ACTIVE, CTRL_STATUS_OUT_WAIT,
    CTRL_STATUS_OUT_ACTIVE
};

enum control_out_op {
    CTRL_OUT_LINE_CODING = 0,
    CTRL_OUT_NCM_NTB_SIZE = 1,
    CTRL_OUT_NCM_MAX_DGRAM = 2,
    CTRL_OUT_NCM_MCAST = 3,
    CTRL_OUT_NCM_NET_ADDR = 4,
    CTRL_OUT_MTP_CANCEL = 5,
    CTRL_OUT_SET_SEL = 6
};

struct dwc3 {
    struct dwc3_platform io;
    uint8_t *dma_cpu;
    uint64_t dma_device;
    uint32_t event_offset, tx_head, tx_tail, tx_used, in_length;
    uint32_t rx_head, rx_tail, rx_used, rx_generation;
    uint64_t rx_overflow;
    uint32_t data_rx_head, data_rx_tail, data_rx_used, data_rx_generation;
    uint32_t data_tx_head, data_tx_tail, data_tx_used, data_in_length;
    uint32_t packet_size;
    uint32_t resource[EP_COUNT];
    uint8_t active[EP_COUNT];
    uint8_t tx[TX_BYTES], rx[DWC3_RX_BYTES];
    uint8_t data_rx[DWC3_DATA_RX_BYTES], data_tx[DWC3_DATA_TX_BYTES];
    uint8_t line_coding[7], data_line_coding[7], control_reply[512];
    uint16_t control_length;
    uint8_t control_state, control_three_stage, control_line_port, control_out_op;
    uint8_t configured, dtr, data_dtr;
    uint8_t zlp_pending, data_zlp_pending, running, initialized, full_speed, usb31, dwc32;
    uint8_t ss_capable, super_speed, ncm_ss_burst, mtp_ss_burst;
    uint8_t ss_sel[6];
    uint16_t ss_config_len;
    uint8_t ss_config[336];
    uint8_t ncm_enabled, ncm_alt, ncm_notify_stage, ncm_zlp_pending, ncm_rx_pending;
    uint8_t ncm_host_mac[6];
    uint16_t ncm_pkt_filter, ncm_max_datagram, ncm_ntb_in_max_dgrams;
    uint32_t ncm_ntb_in_size, ncm_rx_len, ncm_in_length, ncm_generation, ncm_txfifo_depth;
    uint32_t ncm_disable_reason, ncm_setup_reqs, ncm_stalls, ncm_last_setup_req;
    struct dwc3_init_diag init_diag;
    uint64_t ncm_notif_tx, ncm_rx_ntbs, ncm_rx_bytes, ncm_tx_ntbs, ncm_tx_bytes, ncm_tx_errors, ncm_rx_errors;
    uint8_t mtp_enabled, mtp_rx_pending, mtp_zlp_pending, mtp_intr_pending;
    uint16_t mtp_status_code, mtp_intr_len;
    uint32_t mtp_rx_len, mtp_in_length, mtp_generation, mtp_cancel_seq, mtp_cancel_txid, mtp_txfifo_depth;
    uint32_t mtp_disable_reason;
    uint64_t mtp_rx_bytes, mtp_tx_bytes, mtp_resets, mtp_drops;
    int failed;
    uint32_t events, commands, last_event;
    uint64_t dropped;
    uint8_t device_descriptor[18], manufacturer[64], product[64], serial[96], ncm_mac_string[32];
    uint8_t mtp_if_string[16], mtp_ms_os_string[USB_MTP_MS_OS_STR_BYTES];
    /* Keep Port 1 telemetry & fault-backoff counters at tail so COM6/EP0/NCM/MTP offsets stay invariant. */
    uint8_t data_rx_err_streak, data_tx_err_streak;
    uint64_t data_rx_bytes, data_tx_bytes, data_tx_chunks, data_tx_zlp;
    uint64_t data_tx_errors, data_rx_errors, data_rx_overflow;
    /* Apple USB Mode (0x05AC:0x12A8) USBMux state */
    uint8_t apple_mode, mux_enabled, mux_rx_pending, mux_zlp_pending;
    uint32_t mux_rx_len, mux_in_length, mux_generation;
    uint64_t mux_rx_bytes, mux_tx_bytes, mux_resets, mux_drops;
    uint8_t apple_ptp_string[16], apple_mux_string[48];
};

_Static_assert(sizeof(struct dwc3) <= DWC3_CONTEXT_BYTES,
               "DWC3 context exceeds the public storage budget");
_Static_assert(EP_COUNT * 64u <= BUFFER_OFFSET - TRB_OFFSET, "TRB region too small for EP_COUNT");
_Static_assert((TX_BYTES & (TX_BYTES - 1u)) == 0, "TX_BYTES must be pow2");
_Static_assert((DWC3_DATA_RX_BYTES & (DWC3_DATA_RX_BYTES - 1u)) == 0, "DATA_RX must be pow2");
_Static_assert((DWC3_DATA_TX_BYTES & (DWC3_DATA_TX_BYTES - 1u)) == 0, "DATA_TX must be pow2");
_Static_assert(DATA_IN_OFFSET + DATA_EP_BYTES <= NCM_NOTIFY_OFFSET, "COM7/NCM DMA overlap");
_Static_assert(NCM_NOTIFY_OFFSET + EP_BUFFER_BYTES <= NCM_OUT_OFFSET, "NCM notify/out overlap");
_Static_assert(NCM_OUT_OFFSET + NCM_EP_BYTES <= NCM_IN_OFFSET, "NCM out/in overlap");
_Static_assert(NCM_IN_OFFSET + NCM_EP_BYTES <= MTP_INTR_OFFSET, "NCM/MTP DMA overlap");
_Static_assert(MTP_INTR_OFFSET + EP_BUFFER_BYTES <= MTP_OUT_OFFSET, "MTP intr/out overlap");
_Static_assert(MTP_OUT_OFFSET + MTP_EP_BYTES <= MTP_IN_OFFSET, "MTP out/in overlap");
_Static_assert(MTP_IN_OFFSET + MTP_EP_BYTES <= DWC3_DMA_BYTES, "DMA arena too small for MTP");

/* USB 2.0 IAD composite device (EF/02/01) with two CDC ACM ports + optional 3rd CDC-NCM 1.0 IAD. */
static const uint8_t device_descriptor[] = {
    18, 1, 0x00, 0x02, 0xef, 0x02, 0x01, 64, 0, 0, 0, 0,
    0x00, 0x02, 1, 2, 3, 1
};
static const uint8_t qualifier[] = {10, 6, 0x00, 0x02, 0xef, 0x02, 0x01, 64, 1, 0};

/* USB 2.0 Apple iPhone Device Mode (0x05AC:0x12A8, bDeviceClass=0): IF 0 PTP + IF 1 USBMux. */
static const uint8_t device_descriptor_apple[] = {
    18, 1, 0x00, 0x02, 0x00, 0x00, 0x00, 64, 0xac, 0x05, 0xa8, 0x12,
    0x01, 0x16, 1, 2, 3, 1
};
static const uint8_t qualifier_apple[] = {10, 6, 0x00, 0x02, 0x00, 0x00, 0x00, 64, 1, 0};

/* USB 2.0 Apple iPhone Device Mode with opt-in CDC-NCM IAD (0xEF/0x02/0x01). */
static const uint8_t qualifier_apple_ncm[] = {10, 6, 0x00, 0x02, 0xef, 0x02, 0x01, 64, 1, 0};

/* USB 3.0 BOS Descriptor (22B): BOS header (5B) + USB 2.0 Ext (7B, LPM=0!) + SS Dev Cap (10B). */
static const uint8_t bos_descriptor[] = {
    5, 0x0f, 22, 0, 2,
    /* USB 2.0 Extension: bmAttributes=0x00000000 (bit 1 LPM strictly 0 per SM8750 USB2 redline). */
    7, 0x10, 0x02, 0x00, 0x00, 0x00, 0x00,
    /* SuperSpeed USB Device Capability: FS|HS|SS (0x0E), bFunctionalitySupport=1(FS), U1/U2=0. */
    10, 0x10, 0x03, 0x00, 0x0e, 0x00, 0x01, 0x00, 0x00, 0x00
};

/* 6-byte USB 3.0 SuperSpeed Endpoint Companion Descriptor (USB 3.0 sec 9.6.7 Table 9-20). */
#define SS_EP_COMP(max_burst, wbytes_lo, wbytes_hi) \
    6, 0x30, (max_burst), 0, (wbytes_lo), (wbytes_hi)

#define CDC_FUNC_SS(if_comm, if_data, ep_int, ep_out, ep_in) \
    8, 0x0b, if_comm, 2, 0x02, 0x02, 0x01, 0, \
    9, 4, if_comm, 0, 1, 0x02, 0x02, 0x01, 0, \
    5, 0x24, 0, 0x10, 1, \
    5, 0x24, 1, 0, if_data, \
    4, 0x24, 2, 2, \
    5, 0x24, 6, if_comm, if_data, \
    7, 5, ep_int, 3, 16, 0, 10, \
    SS_EP_COMP(0, 16, 0), \
    9, 4, if_data, 0, 2, 0x0a, 0, 0, 0, \
    7, 5, ep_out, 2, 0x00, 0x04, 0, \
    SS_EP_COMP(0, 0, 0), \
    7, 5, ep_in,  2, 0x00, 0x04, 0, \
    SS_EP_COMP(0, 0, 0)

#define CDC_NCM_FUNC_SS(if_comm, if_data, mac_str_idx, ep_int, ep_out, ep_in, intr_iv) \
    8, 0x0b, if_comm, 2, 0x02, 0x0d, 0x00, 0, \
    9, 4, if_comm, 0, 1, 0x02, 0x0d, 0x00, 0, \
    5, 0x24, 0x00, 0x10, 0x01, \
    5, 0x24, 0x06, if_comm, if_data, \
    13, 0x24, 0x0f, mac_str_idx, 0, 0, 0, 0, 0xea, 0x05, 0, 0, 0, \
    6, 0x24, 0x1a, 0x00, 0x01, 0x00, \
    7, 5, ep_int, 0x03, 64, 0, intr_iv, \
    SS_EP_COMP(0, 64, 0), \
    9, 4, if_data, 0, 0, 0x0a, 0x00, 0x01, 0, \
    9, 4, if_data, 1, 2, 0x0a, 0x00, 0x01, 0, \
    7, 5, ep_out, 0x02, 0x00, 0x04, 0, \
    SS_EP_COMP(0, 0, 0), \
    7, 5, ep_in,  0x02, 0x00, 0x04, 0, \
    SS_EP_COMP(0, 0, 0)

#define USB_MTP_FUNC_SS(if_num, str_idx, ep_out, ep_in, ep_int, intr_iv) \
    9, 4, if_num, 0, 3, USB_MTP_CLASS, USB_MTP_SUBCLASS, USB_MTP_PROTOCOL, str_idx, \
    7, 5, ep_out, 0x02, 0x00, 0x04, 0, \
    SS_EP_COMP(0, 0, 0), \
    7, 5, ep_in,  0x02, 0x00, 0x04, 0, \
    SS_EP_COMP(0, 0, 0), \
    7, 5, ep_int, 0x03, USB_MTP_INTR_MAX_PACKET, 0, intr_iv, \
    SS_EP_COMP(0, USB_MTP_INTR_MAX_PACKET, 0)

#define CDC_FUNC(if_comm, if_data, ep_int, ep_out, ep_in, mpslo, mpshi) \
    8, 0x0b, if_comm, 2, 0x02, 0x02, 0x01, 0, \
    9, 4, if_comm, 0, 1, 0x02, 0x02, 0x01, 0, \
    5, 0x24, 0, 0x10, 1, \
    5, 0x24, 1, 0, if_data, \
    4, 0x24, 2, 2, \
    5, 0x24, 6, if_comm, if_data, \
    7, 5, ep_int, 3, 16, 0, 10, \
    9, 4, if_data, 0, 2, 0x0a, 0, 0, 0, \
    7, 5, ep_out, 2, mpslo, mpshi, 0, \
    7, 5, ep_in,  2, mpslo, mpshi, 0

/* 85-byte CDC-NCM 1.0 IAD function: Comm IF 4 (02/0D/00, Intr 0x85) + Data IF 5 (0A/00/01, Alt0=0EP, Alt1=0x06/0x86). */
#define CDC_NCM_FUNC(if_comm, if_data, mac_str_idx, ep_int, ep_out, ep_in, mpslo, mpshi, intr_iv) \
    8, 0x0b, if_comm, 2, 0x02, 0x0d, 0x00, 0, \
    9, 4, if_comm, 0, 1, 0x02, 0x0d, 0x00, 0, \
    5, 0x24, 0x00, 0x10, 0x01, \
    5, 0x24, 0x06, if_comm, if_data, \
    13, 0x24, 0x0f, mac_str_idx, 0, 0, 0, 0, 0xea, 0x05, 0, 0, 0, \
    6, 0x24, 0x1a, 0x00, 0x01, 0x00, \
    7, 5, ep_int, 0x03, 64, 0, intr_iv, \
    9, 4, if_data, 0, 0, 0x0a, 0x00, 0x01, 0, \
    9, 4, if_data, 1, 2, 0x0a, 0x00, 0x01, 0, \
    7, 5, ep_out, 0x02, mpslo, mpshi, 0, \
    7, 5, ep_in,  0x02, mpslo, mpshi, 0

/* 30-byte USB Still Image / MTP 1.1 standalone interface (IF 6, 06/01/01, 0x07/0x87 Bulk, 0x88 Intr 28B). */
#define USB_MTP_FUNC(if_num, str_idx, ep_out, ep_in, ep_int, mpslo, mpshi, intr_iv) \
    9, 4, if_num, 0, 3, USB_MTP_CLASS, USB_MTP_SUBCLASS, USB_MTP_PROTOCOL, str_idx, \
    7, 5, ep_out, 0x02, mpslo, mpshi, 0, \
    7, 5, ep_in,  0x02, mpslo, mpshi, 0, \
    7, 5, ep_int, 0x03, USB_MTP_INTR_MAX_PACKET, 0, intr_iv

/* 23-byte Apple USBMux interface (0xFF/0xFE/0x02, Bulk OUT 0x04 / IN 0x84). */
#define USB_APPLE_MUX_FUNC(if_num, str_idx, ep_out, ep_in, mpslo, mpshi) \
    9, 4, if_num, 0, 2, 0xff, 0xfe, 0x02, str_idx, \
    7, 5, ep_out, 0x02, mpslo, mpshi, 0, \
    7, 5, ep_in,  0x02, mpslo, mpshi, 0

/* 62-byte Apple USB config (IF 0 PTP + IF 1 USBMux). */
#define CONFIG_APPLE_BYTES(mpslo, mpshi, dtype, mtp_iv) \
    9, dtype, 62, 0, 2, 1, 0, 0x80, 250, \
    USB_MTP_FUNC(0u, USB_APPLE_PTP_STR_IDX, USB_MTP_EP_OUT_ADDR, USB_MTP_EP_IN_ADDR, USB_MTP_EP_INTR_ADDR, mpslo, mpshi, mtp_iv), \
    USB_APPLE_MUX_FUNC(1u, USB_APPLE_MUX_STR_IDX, USB_MUX_EP_OUT_ADDR, USB_MUX_EP_IN_ADDR, mpslo, mpshi)

/* 32-byte Apple USB config fallback without MTP/PTP (IF 0 USBMux only). */
#define CONFIG_APPLE_NOMTP_BYTES(mpslo, mpshi, dtype) \
    9, dtype, 32, 0, 1, 1, 0, 0x80, 250, \
    USB_APPLE_MUX_FUNC(0u, USB_APPLE_MUX_STR_IDX, USB_MUX_EP_OUT_ADDR, USB_MUX_EP_IN_ADDR, mpslo, mpshi)

/* 147-byte Apple USB + opt-in CDC-NCM config (IF 0 PTP + IF 1 USBMux + IF 2/3 CDC-NCM). */
#define CONFIG_APPLE_NCM_BYTES(mpslo, mpshi, dtype, ncm_iv, mtp_iv) \
    9, dtype, 147, 0, 4, 1, 0, 0x80, 250, \
    USB_MTP_FUNC(0u, USB_APPLE_PTP_STR_IDX, USB_MTP_EP_OUT_ADDR, USB_MTP_EP_IN_ADDR, USB_MTP_EP_INTR_ADDR, mpslo, mpshi, mtp_iv), \
    USB_APPLE_MUX_FUNC(1u, USB_APPLE_MUX_STR_IDX, USB_MUX_EP_OUT_ADDR, USB_MUX_EP_IN_ADDR, mpslo, mpshi), \
    CDC_NCM_FUNC(2u, 3u, USB_APPLE_NCM_MAC_STR_IDX, 0x85, 0x06, 0x86, mpslo, mpshi, ncm_iv)

/* 117-byte Apple USB + opt-in CDC-NCM config without MTP/PTP (IF 0 USBMux + IF 1/2 CDC-NCM). */
#define CONFIG_APPLE_NOMTP_NCM_BYTES(mpslo, mpshi, dtype, ncm_iv) \
    9, dtype, 117, 0, 3, 1, 0, 0x80, 250, \
    USB_APPLE_MUX_FUNC(0u, USB_APPLE_MUX_STR_IDX, USB_MUX_EP_OUT_ADDR, USB_MUX_EP_IN_ADDR, mpslo, mpshi), \
    CDC_NCM_FUNC(1u, 2u, USB_APPLE_NCM_MAC_STR_IDX, 0x85, 0x06, 0x86, mpslo, mpshi, ncm_iv)

/* Legacy 2-IAD config: total length = 9 + 66 + 66 = 141 (0x8d) bytes, 4 interfaces. */
#define CONFIG_BYTES(mpslo, mpshi, dtype) \
    9, dtype, 141, 0, 4, 1, 0, 0x80, 250, \
    CDC_FUNC(0, 1, 0x81, 0x02, 0x82, mpslo, mpshi), \
    CDC_FUNC(2, 3, 0x83, 0x04, 0x84, mpslo, mpshi)

/* 3-IAD config (COM6 + COM7 + CDC-NCM 1.0): total length = 141 + 85 = 226 (0xe2) bytes, 6 interfaces. */
#define CONFIG_NCM_BYTES(mpslo, mpshi, dtype, intr_iv) \
    9, dtype, 226, 0, 6, 1, 0, 0x80, 250, \
    CDC_FUNC(0, 1, 0x81, 0x02, 0x82, mpslo, mpshi), \
    CDC_FUNC(2, 3, 0x83, 0x04, 0x84, mpslo, mpshi), \
    CDC_NCM_FUNC(4, 5, 4, 0x85, 0x06, 0x86, mpslo, mpshi, intr_iv)

/* 4-function config (COM6 + COM7 + CDC-NCM 1.0 + MTP 1.1): total length = 226 + 30 = 256 (0x0100) bytes, 7 interfaces. */
#define CONFIG_MTP_BYTES(mpslo, mpshi, dtype, ncm_iv, mtp_iv) \
    9, dtype, 0, 1, 7, 1, 0, 0x80, 250, \
    CDC_FUNC(0, 1, 0x81, 0x02, 0x82, mpslo, mpshi), \
    CDC_FUNC(2, 3, 0x83, 0x04, 0x84, mpslo, mpshi), \
    CDC_NCM_FUNC(4, 5, 4, 0x85, 0x06, 0x86, mpslo, mpshi, ncm_iv), \
    USB_MTP_FUNC(USB_MTP_IF_NUM, USB_MTP_STR_IDX, USB_MTP_EP_OUT_ADDR, USB_MTP_EP_IN_ADDR, USB_MTP_EP_INTR_ADDR, mpslo, mpshi, mtp_iv)

static const uint8_t config_hs[] = {CONFIG_BYTES(0, 2, 2)};
static const uint8_t config_fs[] = {CONFIG_BYTES(64, 0, 2)};
static const uint8_t other_hs[] = {CONFIG_BYTES(0, 2, 7)};
static const uint8_t other_fs[] = {CONFIG_BYTES(64, 0, 7)};
static const uint8_t config_hs_ncm[] = {CONFIG_NCM_BYTES(0, 2, 2, 7)};
static const uint8_t config_fs_ncm[] = {CONFIG_NCM_BYTES(64, 0, 2, 10)};
static const uint8_t other_hs_ncm[] = {CONFIG_NCM_BYTES(0, 2, 7, 7)};
static const uint8_t other_fs_ncm[] = {CONFIG_NCM_BYTES(64, 0, 7, 10)};
static const uint8_t config_hs_mtp[] = {CONFIG_MTP_BYTES(0, 2, 2, 7, 6)};
static const uint8_t config_fs_mtp[] = {CONFIG_MTP_BYTES(64, 0, 2, 10, 16)};
static const uint8_t other_hs_mtp[] = {CONFIG_MTP_BYTES(0, 2, 7, 7, 6)};
static const uint8_t other_fs_mtp[] = {CONFIG_MTP_BYTES(64, 0, 7, 10, 16)};
static const uint8_t config_hs_apple[] = {CONFIG_APPLE_BYTES(0, 2, 2, 6)};
static const uint8_t config_fs_apple[] = {CONFIG_APPLE_BYTES(64, 0, 2, 16)};
static const uint8_t other_hs_apple[] = {CONFIG_APPLE_BYTES(0, 2, 7, 6)};
static const uint8_t other_fs_apple[] = {CONFIG_APPLE_BYTES(64, 0, 7, 16)};
static const uint8_t config_hs_apple_nomtp[] = {CONFIG_APPLE_NOMTP_BYTES(0, 2, 2)};
static const uint8_t config_fs_apple_nomtp[] = {CONFIG_APPLE_NOMTP_BYTES(64, 0, 2)};
static const uint8_t other_hs_apple_nomtp[] = {CONFIG_APPLE_NOMTP_BYTES(0, 2, 7)};
static const uint8_t other_fs_apple_nomtp[] = {CONFIG_APPLE_NOMTP_BYTES(64, 0, 7)};
static const uint8_t config_hs_apple_ncm[] = {CONFIG_APPLE_NCM_BYTES(0, 2, 2, 7, 6)};
static const uint8_t config_fs_apple_ncm[] = {CONFIG_APPLE_NCM_BYTES(64, 0, 2, 10, 16)};
static const uint8_t other_hs_apple_ncm[] = {CONFIG_APPLE_NCM_BYTES(0, 2, 7, 7, 6)};
static const uint8_t other_fs_apple_ncm[] = {CONFIG_APPLE_NCM_BYTES(64, 0, 7, 10, 16)};
static const uint8_t config_hs_apple_nomtp_ncm[] = {CONFIG_APPLE_NOMTP_NCM_BYTES(0, 2, 2, 7)};
static const uint8_t config_fs_apple_nomtp_ncm[] = {CONFIG_APPLE_NOMTP_NCM_BYTES(64, 0, 2, 10)};
static const uint8_t other_hs_apple_nomtp_ncm[] = {CONFIG_APPLE_NOMTP_NCM_BYTES(0, 2, 7, 7)};
static const uint8_t other_fs_apple_nomtp_ncm[] = {CONFIG_APPLE_NOMTP_NCM_BYTES(64, 0, 7, 10)};
/* SuperSpeed configs (bMaxPower=62 * 8 mA = 496 mA, 1024B Bulk MPS + 6B 0x30 Companion). */
static const uint8_t config_ss[] = {
    9, 2, 177, 0, 4, 1, 0, 0x80, 62,
    CDC_FUNC_SS(0, 1, 0x81, 0x02, 0x82),
    CDC_FUNC_SS(2, 3, 0x83, 0x04, 0x84)
};
static const uint8_t config_ss_ncm[] = {
    9, 2, 0x18, 0x01, 6, 1, 0, 0x80, 62,
    CDC_FUNC_SS(0, 1, 0x81, 0x02, 0x82),
    CDC_FUNC_SS(2, 3, 0x83, 0x04, 0x84),
    CDC_NCM_FUNC_SS(4, 5, 4, 0x85, 0x06, 0x86, 7)
};
static const uint8_t config_ss_mtp[] = {
    9, 2, 0x48, 0x01, 7, 1, 0, 0x80, 62,
    CDC_FUNC_SS(0, 1, 0x81, 0x02, 0x82),
    CDC_FUNC_SS(2, 3, 0x83, 0x04, 0x84),
    CDC_NCM_FUNC_SS(4, 5, 4, 0x85, 0x06, 0x86, 7),
    USB_MTP_FUNC_SS(USB_MTP_IF_NUM, USB_MTP_STR_IDX, USB_MTP_EP_OUT_ADDR, USB_MTP_EP_IN_ADDR, USB_MTP_EP_INTR_ADDR, 6)
};
static const uint8_t language[] = {4, 3, 9, 4};

_Static_assert(sizeof(bos_descriptor) == 22, "bos_descriptor length mismatch");
_Static_assert(sizeof(config_hs) == 141, "config_hs length mismatch");
_Static_assert(sizeof(config_hs_ncm) == 226, "config_hs_ncm length mismatch");
_Static_assert(sizeof(config_fs_ncm) == 226, "config_fs_ncm length mismatch");
_Static_assert(sizeof(config_hs_mtp) == 256, "config_hs_mtp length mismatch");
_Static_assert(sizeof(config_fs_mtp) == 256, "config_fs_mtp length mismatch");
_Static_assert(sizeof(config_ss) == 177, "config_ss length mismatch");
_Static_assert(sizeof(config_ss_ncm) == 280, "config_ss_ncm length mismatch");
_Static_assert(sizeof(config_ss_mtp) == 328, "config_ss_mtp length mismatch");
_Static_assert(sizeof(config_hs_apple) == 62, "config_hs_apple length mismatch");
_Static_assert(sizeof(config_fs_apple) == 62, "config_fs_apple length mismatch");
_Static_assert(sizeof(config_hs_apple_nomtp) == 32, "config_hs_apple_nomtp length mismatch");
_Static_assert(sizeof(config_fs_apple_nomtp) == 32, "config_fs_apple_nomtp length mismatch");
_Static_assert(sizeof(config_hs_apple_ncm) == 147, "config_hs_apple_ncm length mismatch");
_Static_assert(sizeof(config_fs_apple_ncm) == 147, "config_fs_apple_ncm length mismatch");
_Static_assert(sizeof(other_hs_apple_ncm) == 147, "other_hs_apple_ncm length mismatch");
_Static_assert(sizeof(other_fs_apple_ncm) == 147, "other_fs_apple_ncm length mismatch");
_Static_assert(sizeof(config_hs_apple_nomtp_ncm) == 117, "config_hs_apple_nomtp_ncm length mismatch");
_Static_assert(sizeof(config_fs_apple_nomtp_ncm) == 117, "config_fs_apple_nomtp_ncm length mismatch");

static size_t identity_chars_max(const char *text, size_t max_chars)
{
    size_t n;
    if (!text) return 0;
    for (n = 0; n <= max_chars; ++n) {
        unsigned char c = (unsigned char)text[n];
        if (!c) return n;
        if (c < 32u || c > 126u) return 0;
    }
    return 0;
}
static void string_descriptor(uint8_t *out, const char *text, size_t chars)
{
    size_t i;
    out[0] = (uint8_t)(2 + 2 * chars); out[1] = 3;
    for (i = 0; i < chars; ++i) {
        out[2 + 2 * i] = (uint8_t)text[i]; out[3 + 2 * i] = 0;
    }
}
static void zero(void *p, size_t n)
{
    uint8_t *d = p;
    while (n--) *d++ = 0;
}
static void copy(void *to, const void *from, size_t n)
{
    uint8_t *d = to;
    const uint8_t *s = from;
    while (n >= 8u) {
        uint64_t v;
        __builtin_memcpy(&v, s, sizeof(v));
        __builtin_memcpy(d, &v, sizeof(v));
        d += 8u; s += 8u; n -= 8u;
    }
    while (n--) *d++ = *s++;
}
static void build_ss_config(struct dwc3 *d)
{
    const uint8_t *src;
    size_t len, off = 0u;
    uint8_t last_ep = 0u;
    if (d->mtp_enabled) { src = config_ss_mtp; len = sizeof(config_ss_mtp); }
    else if (d->ncm_enabled) { src = config_ss_ncm; len = sizeof(config_ss_ncm); }
    else { src = config_ss; len = sizeof(config_ss); }
    copy(d->ss_config, src, len);
    d->ss_config_len = (uint16_t)len;
    /* Patch bMaxBurst on NCM/MTP Bulk SS Companion descriptors via TLV walk;
     * COM6 (0x02/0x82) and COM7 (0x04/0x84) strictly remain bMaxBurst=0 (FIFOs 0..4 untouched). */
    while (off + 2u <= len) {
        uint8_t blen = d->ss_config[off];
        uint8_t btype = d->ss_config[off + 1u];
        if (blen < 2u || off + blen > len) break;
        if (btype == 5u && blen >= 7u) {
            last_ep = d->ss_config[off + 2u];
        } else if (btype == 0x30u && blen == 6u) {
            if (last_ep == 0x06u || last_ep == 0x86u) {
                d->ss_config[off + 2u] = d->ncm_ss_burst;
            } else if (last_ep == USB_MTP_EP_OUT_ADDR || last_ep == USB_MTP_EP_IN_ADDR) {
                d->ss_config[off + 2u] = d->mtp_ss_burst;
            }
            last_ep = 0u;
        }
        off += blen;
    }
}
static uint32_t current_ncm_speed_bps(const struct dwc3 *d)
{
    if (d->super_speed) return 4294967295u; /* CDC-NCM 1.0 32-bit wire field max (~4.29 Gbps) */
    return d->full_speed ? 12000000u : 480000000u;
}
static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd(struct dwc3 *d, uint32_t r) { return d->io.read32(d->io.cookie, r); }
static void wr(struct dwc3 *d, uint32_t r, uint32_t v) { d->io.write32(d->io.cookie, r, v); }
static void trace(struct dwc3 *d, enum dwc3_trace e, uint32_t a, uint32_t b)
{
    if (d->io.trace) d->io.trace(d->io.cookie, e, a, b);
}
static void sync(struct dwc3 *d, void *p, size_t n, enum dwc3_sync_direction dir)
{
    d->io.dma_sync(d->io.cookie, p, n, dir);
    d->io.barrier(d->io.cookie);
}
static unsigned ncm_comm_if(const struct dwc3 *d)
{
    if (!d->apple_mode) return 4u;
    return d->mtp_enabled ? 2u : 1u;
}
static unsigned ncm_data_if(const struct dwc3 *d)
{
    return ncm_comm_if(d) + 1u;
}
static int ep_unused(const struct dwc3 *d, unsigned ep)
{
    if (ep >= EP_COUNT || ep == 2u || ep == 6u || ep == 10u || ep == 16u) return 1;
    if (d->apple_mode) {
        if (ep < 2u) return 0;
        if ((ep == EP_MUX_OUT || ep == EP_MUX_IN) && d->mux_enabled) return 0;
        if (ep >= EP_NCM_NOTIFY && ep <= EP_NCM_IN && d->ncm_enabled) return 0;
        if (ep >= EP_MTP_OUT && d->mtp_enabled) return 0;
        return 1;
    }
    if (ep >= EP_NCM_NOTIFY && ep <= EP_NCM_IN && !d->ncm_enabled) return 1;
    if (ep >= EP_MTP_OUT && !d->mtp_enabled) return 1;
    return 0;
}
static uint32_t ep_buf_offset(unsigned ep)
{
    if (ep == EP_DATA_OUT) return DATA_OUT_OFFSET;
    if (ep == EP_DATA_IN)  return DATA_IN_OFFSET;
    if (ep == EP_NCM_NOTIFY) return NCM_NOTIFY_OFFSET;
    if (ep == EP_NCM_OUT) return NCM_OUT_OFFSET;
    if (ep == EP_NCM_IN)  return NCM_IN_OFFSET;
    if (ep == EP_MTP_INTR) return MTP_INTR_OFFSET;
    if (ep == EP_MTP_OUT) return MTP_OUT_OFFSET;
    if (ep == EP_MTP_IN)  return MTP_IN_OFFSET;
    return BUFFER_OFFSET + ep * EP_BUFFER_BYTES;
}
static uint32_t ep_buf_bytes(unsigned ep)
{
    if (ep == EP_DATA_OUT || ep == EP_DATA_IN) return DATA_EP_BYTES;
    if (ep == EP_NCM_OUT || ep == EP_NCM_IN) return NCM_EP_BYTES;
    if (ep == EP_MTP_OUT || ep == EP_MTP_IN) return MTP_EP_BYTES;
    return EP_BUFFER_BYTES;
}
static uint8_t *buffer(struct dwc3 *d, unsigned ep)
{
    return d->dma_cpu + ep_buf_offset(ep);
}
static struct dwc3_trb *trb(struct dwc3 *d, unsigned ep)
{
    return (struct dwc3_trb *)(void *)(d->dma_cpu + TRB_OFFSET + ep * 64u);
}
static void rx_reset(struct dwc3 *d)
{
    zero(d->rx, sizeof(d->rx));
    d->rx_head = d->rx_tail = d->rx_used = 0;
    d->rx_generation++;
}
static void data_rings_reset(struct dwc3 *d)
{
    d->data_rx_head = d->data_rx_tail = d->data_rx_used = 0;
    d->data_tx_head = d->data_tx_tail = d->data_tx_used = 0;
    d->data_zlp_pending = 0;
    d->data_rx_err_streak = 0u;
    d->data_tx_err_streak = 0u;
    d->data_rx_generation++;
}
static uint32_t txf_dep(const struct dwc3 *d, uint32_t reg)
{
    return d->usb31 ? (reg & 0x7fffu) : (reg & 0xffffu);
}
static uint32_t txf_ramnum(const struct dwc3 *d, uint32_t reg)
{
    return d->usb31 ? (reg & 0x8000u) : 0u;
}
static uint32_t txf_addr(uint32_t reg)
{
    return (reg >> 16) & 0xffffu;
}
static void ncm_state_reset(struct dwc3 *d)
{
    d->ncm_alt = 0;
    d->ncm_notify_stage = 0;
    d->ncm_zlp_pending = 0;
    d->ncm_rx_pending = 0;
    d->ncm_rx_len = 0;
    d->ncm_in_length = 0;
    d->ncm_ntb_in_size = USB_NCM_NTB_MAX_SIZE;
    d->ncm_ntb_in_max_dgrams = (uint16_t)USB_NCM_MAX_DATAGRAMS;
    d->ncm_max_datagram = (uint16_t)USB_NCM_ETH_MAX_SEGMENT;
    d->ncm_generation++;
}
static void mtp_state_reset(struct dwc3 *d)
{
    d->mtp_rx_pending = 0u;
    d->mtp_rx_len = 0u;
    d->mtp_in_length = 0u;
    d->mtp_zlp_pending = 0u;
    d->mtp_intr_pending = 0u;
    d->mtp_intr_len = 0u;
    d->mtp_status_code = USB_MTP_DEV_STATUS_OK;
    d->mtp_generation++;
}
static void mux_state_reset(struct dwc3 *d)
{
    d->mux_rx_pending = 0u;
    d->mux_rx_len = 0u;
    d->mux_in_length = 0u;
    d->mux_zlp_pending = 0u;
    d->mux_generation++;
}
static void rx_push(struct dwc3 *d, const uint8_t *bytes, size_t count)
{
    size_t i, accepted = count;
    if (accepted > DWC3_RX_BYTES - d->rx_used)
        accepted = DWC3_RX_BYTES - d->rx_used;
    for (i = 0; i < accepted; i++) {
        d->rx[d->rx_head] = bytes[i];
        d->rx_head = (d->rx_head + 1u) % DWC3_RX_BYTES;
    }
    d->rx_used += (uint32_t)accepted;
    d->rx_overflow += count - accepted;
}
static void data_rx_push(struct dwc3 *d, const uint8_t *bytes, size_t count)
{
    size_t avail = DWC3_DATA_RX_BYTES - d->data_rx_used;
    size_t n = count < avail ? count : avail;
    size_t first = DWC3_DATA_RX_BYTES - d->data_rx_head;
    if (first > n) first = n;
    if (first) copy(d->data_rx + d->data_rx_head, bytes, first);
    if (n > first) copy(d->data_rx, bytes + first, n - first);
    d->data_rx_head = (d->data_rx_head + (uint32_t)n) & DATA_RX_MASK;
    d->data_rx_used += (uint32_t)n;
    d->data_rx_overflow += count - n;
}
static int wait_mask_limit(struct dwc3 *d, uint32_t reg, uint32_t mask, uint32_t want,
                           unsigned polls)
{
    unsigned i;
    for (i = 0; i < polls; i++) {
        if ((rd(d, reg) & mask) == want) return 0;
        d->io.delay_us(d->io.cookie, 1);
    }
    trace(d, DWC3_TRACE_TIMEOUT, reg, rd(d, reg));
    return -3;
}
static int wait_mask(struct dwc3 *d, uint32_t reg, uint32_t mask, uint32_t want)
{
    return wait_mask_limit(d, reg, mask, want, COMMAND_POLLS);
}
static int ep_command(struct dwc3 *d, unsigned ep, uint32_t cmd,
                      uint32_t p0, uint32_t p1, uint32_t p2)
{
    uint32_t result;
    uint32_t phy = rd(d, DWC3_GUSB2PHYCFG(0));
    uint32_t suspend = DWC3_GUSB2PHYCFG_SUSPHY | (1u << 8);
    int ret = 0;
    d->commands++;
    if (phy & suspend) wr(d, DWC3_GUSB2PHYCFG(0), phy & ~suspend);
    wr(d, DWC3_DEPCMDPAR0(ep), p0);
    wr(d, DWC3_DEPCMDPAR1(ep), p1);
    wr(d, DWC3_DEPCMDPAR2(ep), p2);
    wr(d, DWC3_DEPCMD(ep), cmd | DWC3_DEPCMD_CMDACT);
    if (d->usb31 && (cmd & 15u) == DWC3_DEPCMD_ENDTRANSFER) {
        d->io.delay_us(d->io.cookie, 1000);
        (void)wait_mask_limit(d, DWC3_DEPCMD(ep), DWC3_DEPCMD_CMDACT, 0, 2000u);
        goto out;
    }
    if (wait_mask(d, DWC3_DEPCMD(ep), DWC3_DEPCMD_CMDACT, 0)) { ret = -3; goto out; }
    result = rd(d, DWC3_DEPCMD(ep));
    if ((result >> 12) & 15u) {
        trace(d, DWC3_TRACE_COMMAND, (ep << 16) | cmd, result);
        ret = -4; goto out;
    }
    if ((cmd & 15u) == DWC3_DEPCMD_STARTTRANSFER)
        d->resource[ep] = DWC3_DEPCMD_GET_RSC_IDX(result);
out:
    if (phy & suspend) wr(d, DWC3_GUSB2PHYCFG(0), phy);
    return ret;
}
static int end_transfer(struct dwc3 *d, unsigned ep)
{
    if (!d->active[ep]) return 0;
    if (ep_command(d, ep, DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
                   DWC3_DEPCMD_PARAM(d->resource[ep]), 0, 0, 0)) return -4;
    d->active[ep] = 0;
    return 0;
}
static int end_noncontrol(struct dwc3 *d)
{
    unsigned ep;
    for (ep = EP_NOTIFY; ep < EP_COUNT; ep++) {
        if (ep_unused(d, ep)) continue;
        if (end_transfer(d, ep)) {
            if (ep >= EP_NCM_NOTIFY || d->apple_mode) {
                d->active[ep] = 0;
                if (ep >= EP_MTP_OUT) d->mtp_drops++;
                else if (ep >= EP_NCM_NOTIFY) d->ncm_rx_errors++;
                else if (d->apple_mode) d->mux_drops++;
                else d->ncm_rx_errors++;
                continue;
            }
            return -4;
        }
    }
    d->zlp_pending = 0;
    d->data_zlp_pending = 0;
    d->ncm_zlp_pending = 0;
    d->mtp_zlp_pending = 0;
    d->mux_zlp_pending = 0;
    return 0;
}
static void mux_abort_transfers(struct dwc3 *d)
{
    if (!d->apple_mode || !d->mux_enabled) return;
    if (d->active[EP_MUX_OUT]) {
        (void)end_transfer(d, EP_MUX_OUT);
        d->active[EP_MUX_OUT] = 0;
    }
    if (d->active[EP_MUX_IN]) {
        (void)end_transfer(d, EP_MUX_IN);
        d->active[EP_MUX_IN] = 0;
    }
    d->mux_rx_pending = 0u;
    d->mux_rx_len = 0u;
    d->mux_in_length = 0u;
    d->mux_zlp_pending = 0u;
}
static void mtp_abort_transfers(struct dwc3 *d)
{
    if (!d->mtp_enabled) return;
    if (d->active[EP_MTP_OUT]) {
        (void)end_transfer(d, EP_MTP_OUT);
        d->active[EP_MTP_OUT] = 0;
    }
    if (d->active[EP_MTP_IN]) {
        (void)end_transfer(d, EP_MTP_IN);
        d->active[EP_MTP_IN] = 0;
    }
    if (d->active[EP_MTP_INTR]) {
        (void)end_transfer(d, EP_MTP_INTR);
        d->active[EP_MTP_INTR] = 0;
    }
    d->mtp_rx_pending = 0u;
    d->mtp_rx_len = 0u;
    d->mtp_in_length = 0u;
    d->mtp_zlp_pending = 0u;
    d->mtp_intr_pending = 0u;
    d->mtp_intr_len = 0u;
}
static int configure_ep_action(struct dwc3 *d, unsigned ep, unsigned type,
                               unsigned packet, uint32_t action, int alloc_resource)
{
    uint32_t burst = 0u;
    if (d->super_speed && type == DWC3_DEPCMD_TYPE_BULK) {
        if (ep == EP_NCM_OUT || ep == EP_NCM_IN) burst = d->ncm_ss_burst;
        else if (ep == EP_MTP_OUT || ep == EP_MTP_IN) burst = d->mtp_ss_burst;
    }
    uint32_t p0 = DWC3_DEPCFG_EP_TYPE(type) | DWC3_DEPCFG_MAX_PACKET_SIZE(packet) |
                  DWC3_DEPCFG_BURST_SIZE(burst) | action;
    /* Only EP0/EP1 control transfers consume XFERNOTREADY (handle_event ep < 2).
     * Leaving XFER_NOT_READY_EN on idle Bulk/Interrupt IN endpoints (EP3/5/7/9/11/13/15/17)
     * floods INTID 165 with ignored XFERNOTREADY events whenever host polls IN. */
    uint32_t p1 = DWC3_DEPCFG_XFER_COMPLETE_EN |
                  (ep < 2u ? DWC3_DEPCFG_XFER_NOT_READY_EN : 0u) |
                  DWC3_DEPCFG_EP_NUMBER(ep);
    if (ep & 1u) p0 |= DWC3_DEPCFG_FIFO_NUMBER(ep >> 1);
    if (type == DWC3_DEPCMD_TYPE_INTR) {
        uint32_t biv = (ep == EP_NCM_NOTIFY) ? (d->full_speed ? 9u : 6u) :
                       (ep == EP_MTP_INTR)   ? (d->full_speed ? 13u : 5u) : 9u;
        p1 |= DWC3_DEPCFG_BINTERVAL_M1(biv);
    }
    if (ep_command(d, ep, DWC3_DEPCMD_SETEPCONFIG, p0, p1, 0)) return -4;
    if (alloc_resource && ep_command(d, ep, DWC3_DEPCMD_SETTRANSFRESOURCE, 1, 0, 0)) return -4;
    return 0;
}
static int configure_ep(struct dwc3 *d, unsigned ep, unsigned type,
                        unsigned packet, int modify)
{
    return configure_ep_action(d, ep, type, packet,
                               modify ? CONFIG_ACTION_MODIFY : CONFIG_ACTION_INIT,
                               modify ? 0 : 1);
}
static void mtp_reset_endpoints(struct dwc3 *d)
{
    if (!d->mtp_enabled) return;
    mtp_abort_transfers(d);
    /* USB 2.0 sec 9.1.1.5 & USB Still Image 1.0 sec 5.2.2: reset EP14/15/17 data
     * toggles to DATA0 (CONFIG_ACTION_INIT, alloc_resource=0) so post-reset host
     * OpenSession/GetDeviceInfo is never silently dropped as a DATA1 duplicate PID. */
    if (configure_ep_action(d, EP_MTP_OUT, DWC3_DEPCMD_TYPE_BULK,
                            d->packet_size, CONFIG_ACTION_INIT, 0)) {
        d->mtp_drops++;
    }
    if (configure_ep_action(d, EP_MTP_IN, DWC3_DEPCMD_TYPE_BULK,
                            d->packet_size, CONFIG_ACTION_INIT, 0)) {
        d->mtp_drops++;
    }
    if (configure_ep_action(d, EP_MTP_INTR, DWC3_DEPCMD_TYPE_INTR,
                            USB_MTP_INTR_MAX_PACKET, CONFIG_ACTION_INIT, 0)) {
        d->mtp_drops++;
    }
}
static void mux_reset_endpoints(struct dwc3 *d)
{
    if (!d->apple_mode || !d->mux_enabled) return;
    mux_abort_transfers(d);
    if (configure_ep_action(d, EP_MUX_OUT, DWC3_DEPCMD_TYPE_BULK,
                            d->packet_size, CONFIG_ACTION_INIT, 0)) {
        d->mux_drops++;
    }
    if (configure_ep_action(d, EP_MUX_IN, DWC3_DEPCMD_TYPE_BULK,
                            d->packet_size, CONFIG_ACTION_INIT, 0)) {
        d->mux_drops++;
    }
}
static int transfer(struct dwc3 *d, unsigned ep, uint32_t type, unsigned bytes)
{
    struct dwc3_trb *t = trb(d, ep);
    uint32_t cap = ep_buf_bytes(ep);
    uint64_t data_dma = d->dma_device + ep_buf_offset(ep);
    uint64_t trb_dma = d->dma_device + TRB_OFFSET + ep * 64u;
    size_t sync_bytes;
    if (d->active[ep] || bytes > cap) return -5;
    t->bpl = (uint32_t)data_dma;
    t->bph = (uint32_t)(data_dma >> 32);
    t->size = bytes;
    t->ctrl = type | DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST |
              DWC3_TRB_CTRL_ISP_IMI | DWC3_TRB_CTRL_IOC;
    sync_bytes = (bytes + 63u) & ~63u;
    if (sync_bytes == 0u) sync_bytes = 64u;
    if (sync_bytes > cap) sync_bytes = cap;
    sync(d, buffer(d, ep), (ep & 1u) ? sync_bytes : cap, DWC3_TO_DEVICE);
    sync(d, t, 64, DWC3_TO_DEVICE);
    if (ep_command(d, ep, DWC3_DEPCMD_STARTTRANSFER,
                   (uint32_t)(trb_dma >> 32), (uint32_t)trb_dma, 0)) return -4;
    d->active[ep] = 1;
    return 0;
}
static int setup_phase(struct dwc3 *d)
{
    if (d->active[0]) {
        (void)end_transfer(d, 0);
        d->active[0] = 0;
    }
    d->control_state = CTRL_SETUP;
    return transfer(d, 0, DWC3_TRBCTL_CONTROL_SETUP, 8);
}
static int stall(struct dwc3 *d)
{
    int ret;
    trace(d, DWC3_TRACE_UNSUPPORTED, buffer(d, 0)[0], buffer(d, 0)[1]);
    if (d->active[1]) {
        (void)end_transfer(d, 1);
        d->active[1] = 0;
    }
    (void)ep_command(d, 0, DWC3_DEPCMD_SETSTALL, 0, 0, 0);
    ret = setup_phase(d);
    if (ret != 0) {
        d->active[0] = 0;
        ret = setup_phase(d);
    }
    return ret;
}

const void *dwc3_descriptor(const struct dwc3 *d, unsigned type, unsigned index, int fs, size_t *length)
{
    const uint8_t *p = 0;
    size_t n = 0;
    if (!d || !d->initialized) { if (length) *length = 0; return 0; }
    if (index == 0) {
        switch (type) {
        case 1: p = d->device_descriptor; n = sizeof(d->device_descriptor); break;
        case 2:
            if (d->apple_mode) {
                if (d->ncm_enabled) {
                    if (d->mtp_enabled) {
                        p = fs ? config_fs_apple_ncm : config_hs_apple_ncm; n = sizeof(config_hs_apple_ncm);
                    } else {
                        p = fs ? config_fs_apple_nomtp_ncm : config_hs_apple_nomtp_ncm; n = sizeof(config_hs_apple_nomtp_ncm);
                    }
                } else if (d->mtp_enabled) {
                    p = fs ? config_fs_apple : config_hs_apple; n = sizeof(config_hs_apple);
                } else {
                    p = fs ? config_fs_apple_nomtp : config_hs_apple_nomtp; n = sizeof(config_hs_apple_nomtp);
                }
            } else if (d->super_speed && d->ss_config_len > 0u) {
                p = d->ss_config; n = d->ss_config_len;
            } else if (d->mtp_enabled) {
                p = fs ? config_fs_mtp : config_hs_mtp; n = sizeof(config_hs_mtp);
            } else if (d->ncm_enabled) {
                p = fs ? config_fs_ncm : config_hs_ncm; n = sizeof(config_hs_ncm);
            } else {
                p = fs ? config_fs : config_hs; n = sizeof(config_hs);
            }
            break;
        case 6:
            /* USB 3.0 sec 9.2.6.6: STALL DEVICE_QUALIFIER when operating at SuperSpeed. */
            if (!d->super_speed) {
                p = d->apple_mode ? (d->ncm_enabled ? qualifier_apple_ncm : qualifier_apple) : qualifier;
                n = sizeof(qualifier);
            }
            break;
        case 7:
            /* USB 3.0 sec 9.2.6.6: STALL OTHER_SPEED_CONFIG when operating at SuperSpeed. */
            if (!d->super_speed) {
                if (d->apple_mode) {
                    if (d->ncm_enabled) {
                        if (d->mtp_enabled) {
                            p = fs ? other_hs_apple_ncm : other_fs_apple_ncm; n = sizeof(other_hs_apple_ncm);
                        } else {
                            p = fs ? other_hs_apple_nomtp_ncm : other_fs_apple_nomtp_ncm; n = sizeof(other_hs_apple_nomtp_ncm);
                        }
                    } else if (d->mtp_enabled) {
                        p = fs ? other_hs_apple : other_fs_apple; n = sizeof(other_hs_apple);
                    } else {
                        p = fs ? other_hs_apple_nomtp : other_fs_apple_nomtp; n = sizeof(other_hs_apple_nomtp);
                    }
                } else if (d->mtp_enabled) { p = fs ? other_hs_mtp : other_fs_mtp; n = sizeof(other_hs_mtp); }
                else if (d->ncm_enabled) { p = fs ? other_hs_ncm : other_fs_ncm; n = sizeof(other_hs_ncm); }
                else { p = fs ? other_hs : other_fs; n = sizeof(other_hs); }
            }
            break;
        case 15:
            /* USB 3.0 BOS Descriptor (0x0F): exposed when SuperSpeed is enabled (bcdUSB >= 0x0210). */
            if (!d->apple_mode && d->ss_capable) { p = bos_descriptor; n = sizeof(bos_descriptor); }
            break;
        }
    }
    if (type == 3) {
        switch (index) {
        case 0: p = language; n = sizeof(language); break;
        case 1: p = d->manufacturer; n = p[0]; break;
        case 2: p = d->product; n = p[0]; break;
        case 3: p = d->serial; n = p[0]; break;
        case 4:
            if (d->apple_mode) {
                if (d->mtp_enabled) { p = d->apple_ptp_string; n = p[0]; }
            } else if (d->ncm_enabled) {
                p = d->ncm_mac_string; n = p[0];
            }
            break;
        case USB_MTP_STR_IDX:
            if (d->apple_mode) {
                if (d->mux_enabled) { p = d->apple_mux_string; n = p[0]; }
            } else if (d->mtp_enabled) {
                p = d->mtp_if_string; n = p[0];
            }
            break;
        case USB_APPLE_NCM_MAC_STR_IDX:
            if (d->apple_mode && d->ncm_enabled) { p = d->ncm_mac_string; n = p[0]; }
            break;
        case USB_MTP_MS_OS_STR_IDX:
            if (!d->apple_mode && d->mtp_enabled) { p = d->mtp_ms_os_string; n = sizeof(d->mtp_ms_os_string); }
            break;
        }
    }
    if (length) *length = n;
    return p;
}

static int set_configuration(struct dwc3 *d, unsigned value)
{
    uint32_t eps;
    if (d->apple_mode) {
        eps = d->mux_enabled ? ((1u << EP_MUX_OUT) | (1u << EP_MUX_IN)) : 0u;
        if (d->ncm_enabled) eps |= (1u << EP_NCM_NOTIFY);
    } else {
        eps = (1u << EP_NOTIFY) | (1u << EP_OUT) | (1u << EP_IN) |
              (1u << EP_DATA_NOTIFY) | (1u << EP_DATA_OUT) | (1u << EP_DATA_IN);
        if (d->ncm_enabled) eps |= (1u << EP_NCM_NOTIFY);
    }
    if (d->mtp_enabled) eps |= (1u << EP_MTP_OUT) | (1u << EP_MTP_IN) | (1u << EP_MTP_INTR);
    if (value > 1) return -1;
    if (d->configured && end_noncontrol(d)) return -4;
    d->configured = (uint8_t)value;
    d->dtr = 0;
    d->data_dtr = 0;
    d->in_length = 0;
    d->data_in_length = 0;
    data_rings_reset(d);
    ncm_state_reset(d);
    if (value && d->ncm_enabled && !d->active[EP_NCM_NOTIFY]) {
        /* USB 2.0 sec 9.1.1.5: SET_CONFIGURATION resets Interrupt IN data toggle to DATA0. */
        if (configure_ep_action(d, EP_NCM_NOTIFY, DWC3_DEPCMD_TYPE_INTR,
                                64u, CONFIG_ACTION_INIT, 0)) {
            d->ncm_tx_errors++;
        }
    }
    mux_state_reset(d);
    if (value && d->apple_mode && d->mux_enabled) {
        if (!d->active[EP_MUX_OUT] &&
            configure_ep_action(d, EP_MUX_OUT, DWC3_DEPCMD_TYPE_BULK,
                                d->packet_size, CONFIG_ACTION_INIT, 0)) {
            d->mux_drops++;
        }
        if (!d->active[EP_MUX_IN] &&
            configure_ep_action(d, EP_MUX_IN, DWC3_DEPCMD_TYPE_BULK,
                                d->packet_size, CONFIG_ACTION_INIT, 0)) {
            d->mux_drops++;
        }
    }
    mtp_state_reset(d);
    if (value && d->mtp_enabled) {
        /* Reset MTP endpoint data toggles to DATA0 (non-fatal, isolated from COM6/COM7/NCM). */
        if (!d->active[EP_MTP_OUT] &&
            configure_ep_action(d, EP_MTP_OUT, DWC3_DEPCMD_TYPE_BULK,
                                d->packet_size, CONFIG_ACTION_INIT, 0)) {
            d->mtp_drops++;
        }
        if (!d->active[EP_MTP_IN] &&
            configure_ep_action(d, EP_MTP_IN, DWC3_DEPCMD_TYPE_BULK,
                                d->packet_size, CONFIG_ACTION_INIT, 0)) {
            d->mtp_drops++;
        }
        if (!d->active[EP_MTP_INTR] &&
            configure_ep_action(d, EP_MTP_INTR, DWC3_DEPCMD_TYPE_INTR,
                                USB_MTP_INTR_MAX_PACKET, CONFIG_ACTION_INIT, 0)) {
            d->mtp_drops++;
        }
    }
    wr(d, DWC3_DALEPENA, 3u | (value ? eps : 0u));
    return 0;
}
static int ncm_set_alt(struct dwc3 *d, uint8_t alt)
{
    uint32_t cur_ena;
    uint8_t prev_alt;
    if (!d->ncm_enabled || alt > 1u) return -1;
    prev_alt = d->ncm_alt;
    d->ncm_rx_pending = 0;
    d->ncm_rx_len = 0;
    d->ncm_in_length = 0;
    d->ncm_zlp_pending = 0;
    cur_ena = rd(d, DWC3_DALEPENA);
    if (alt == 0u) {
        /* CDC-NCM 1.0 sec 7.2: Selecting Alt 0 resets NCM function parameters.
         * Never queue an unsolicited NETWORK_CONNECTION(0) on initial 0->0 transitions
         * (Win11 UsbNcm SelectConfig/SelectSetting both issue SET_INTERFACE(5,0) before
         * StartPipe(Intr)), avoiding in-flight EP11 ENDTRANSFER storms during EP0 setup. */
        d->ncm_ntb_in_size = USB_NCM_NTB_MAX_SIZE;
        d->ncm_ntb_in_max_dgrams = (uint16_t)USB_NCM_MAX_DATAGRAMS;
        d->ncm_max_datagram = (uint16_t)USB_NCM_ETH_MAX_SEGMENT;
        if (d->active[EP_NCM_OUT]) {
            (void)end_transfer(d, EP_NCM_OUT);
            d->active[EP_NCM_OUT] = 0;
        }
        if (d->active[EP_NCM_IN]) {
            (void)end_transfer(d, EP_NCM_IN);
            d->active[EP_NCM_IN] = 0;
        }
        cur_ena &= ~((1u << EP_NCM_OUT) | (1u << EP_NCM_IN));
        wr(d, DWC3_DALEPENA, cur_ena);
        d->ncm_alt = 0u;
        if (prev_alt != 0u) {
            d->ncm_generation++;
            d->ncm_notify_stage = 3u;
        } else {
            d->ncm_notify_stage = 0u;
        }
    } else {
        if (prev_alt != 0u) {
            /* USB 2.0 sec 9.1.1.5: redundant SET_INTERFACE(5, 1) must unwind in-flight
             * bulk TRBs before resetting endpoint data toggles back to DATA0. */
            if (d->active[EP_NCM_OUT]) {
                (void)end_transfer(d, EP_NCM_OUT);
                d->active[EP_NCM_OUT] = 0;
            }
            if (d->active[EP_NCM_IN]) {
                (void)end_transfer(d, EP_NCM_IN);
                d->active[EP_NCM_IN] = 0;
            }
        }
        /* Reset Bulk Data Toggle (PID DATA0) per USB 2.0 sec 9.1.1.5 without
         * reallocating transfer resources. Non-fatal if controller rejects. */
        if (configure_ep_action(d, EP_NCM_OUT, DWC3_DEPCMD_TYPE_BULK,
                                d->packet_size, CONFIG_ACTION_INIT, 0)) {
            d->ncm_rx_errors++;
        }
        if (configure_ep_action(d, EP_NCM_IN, DWC3_DEPCMD_TYPE_BULK,
                                d->packet_size, CONFIG_ACTION_INIT, 0)) {
            d->ncm_tx_errors++;
        }
        cur_ena |= (1u << EP_NCM_NOTIFY) | (1u << EP_NCM_OUT) | (1u << EP_NCM_IN);
        wr(d, DWC3_DALEPENA, cur_ena);
        d->ncm_alt = 1u;
        if (prev_alt == 0u) {
            d->ncm_generation++;
        }
        /* Match upstream Linux f_ncm & TinyUSB: send CONNECTION_SPEED_CHANGE first,
         * then NETWORK_CONNECTION(1) second (deferred in pump until CTRL_SETUP). */
        d->ncm_notify_stage = 1u;
    }
    return 0;
}
static int ep_addr_allowed(const struct dwc3 *d, uint16_t index, int include_ep0)
{
    if (include_ep0 && (index == 0u || index == 0x80u)) return 1;
    if (d->apple_mode) {
        if (d->mux_enabled && (index == USB_MUX_EP_OUT_ADDR || index == USB_MUX_EP_IN_ADDR)) return 1;
        if (d->ncm_enabled && (index == 0x85u || index == 6u || index == 0x86u)) return 1;
        if (d->mtp_enabled && (index == USB_MTP_EP_OUT_ADDR || index == USB_MTP_EP_IN_ADDR ||
                               index == USB_MTP_EP_INTR_ADDR)) return 1;
        return 0;
    }
    if (index == 0x81u || index == 2u || index == 0x82u ||
        index == 0x83u || index == 4u || index == 0x84u) return 1;
    if (d->ncm_enabled && (index == 0x85u || index == 6u || index == 0x86u)) return 1;
    if (d->mtp_enabled && (index == USB_MTP_EP_OUT_ADDR || index == USB_MTP_EP_IN_ADDR ||
                           index == USB_MTP_EP_INTR_ADDR)) return 1;
    return 0;
}
static int setup_request(struct dwc3 *d)
{
    const uint8_t *s = buffer(d, 0), *reply = 0;
    uint16_t value = le16(s + 2), index = le16(s + 4), length = le16(s + 6);
    uint16_t max_if = d->apple_mode ?
                      ((d->mtp_enabled ? 1u : 0u) + (d->mux_enabled ? 1u : 0u) + (d->ncm_enabled ? 2u : 0u)) :
                      (d->mtp_enabled ? 7u : (d->ncm_enabled ? 6u : 4u));
    uint16_t mtp_if = d->apple_mode ? 0u : USB_MTP_IF_NUM;
    uint16_t mux_if = (d->apple_mode && d->mux_enabled) ? (d->mtp_enabled ? 1u : 0u) : 0xffffu;
    uint16_t ncm_c_if = (uint16_t)ncm_comm_if(d);
    uint16_t ncm_d_if = (uint16_t)ncm_data_if(d);
    size_t n = 0;
    int ok = 0;
    int is_ncm_req = d->ncm_enabled &&
                     ((s[0] == 0x21u || s[0] == 0xa1u || s[0] == 0x01u || s[0] == 0x81u) &&
                      (index == ncm_c_if || index == ncm_d_if));
    if (is_ncm_req) {
        d->ncm_setup_reqs++;
        d->ncm_last_setup_req = ((uint32_t)s[0] << 24) | ((uint32_t)s[1] << 16) | value;
    }
    trace(d, DWC3_TRACE_SETUP, ((uint32_t)s[0] << 24) | ((uint32_t)s[1] << 16) | value,
          ((uint32_t)index << 16) | length);
    d->control_three_stage = length != 0;
    d->control_length = 0;
    d->control_out_op = CTRL_OUT_LINE_CODING;
    if (s[0] == 0x80 && s[1] == 6) {
        reply = dwc3_descriptor(d, value >> 8, value & 255, d->full_speed, &n);
        ok = reply != 0;
    } else if ((s[0] == 0x80 || s[0] == 0x81 || s[0] == 0x82) && s[1] == 0 &&
               value == 0 && length == 2 && ((s[0] == 0x80 && index == 0) ||
               (s[0] == 0x81 && index < max_if) ||
               (s[0] == 0x82 && ep_addr_allowed(d, index, 1)))) {
        d->control_reply[0] = 0; d->control_reply[1] = 0;
        reply = d->control_reply; n = 2; ok = 1;
    } else if (s[0] == 0 && s[1] == 5 && value <= 127 && index == 0 && length == 0) {
        wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~DWC3_DCFG_DEVADDR_MASK) |
                         DWC3_DCFG_DEVADDR(value));
        ok = 1;
    } else if (!d->apple_mode && d->ss_capable && s[0] == 0x00 && s[1] == 0x30 && value == 0 && index == 0 && length == 6) {
        /* USB 3.0 SET_SEL (0x30): Win11/macOS xHCI send 6B U1/U2 exit latencies on SS enum. */
        d->control_out_op = CTRL_OUT_SET_SEL;
        d->control_length = 6u; d->control_state = CTRL_OUT_WAIT; return 0;
    } else if (!d->apple_mode && d->ss_capable && s[0] == 0x00 && s[1] == 0x31 && index == 0 && length == 0) {
        /* USB 3.0 SET_ISOCH_DELAY (0x31): accepted cleanly on SS enumeration. */
        ok = 1;
    } else if (!d->apple_mode && d->ss_capable && s[0] == 0x00 && s[1] == 0x01 &&
               (value == 48u || value == 49u) && index == 0 && length == 0) {
        /* USB 3.0 CLEAR_FEATURE(U1_ENABLE/U2_ENABLE): no-op since U1/U2 stay disabled. */
        ok = 1;
    } else if (s[0] == 0 && s[1] == 9 && index == 0 && length == 0 && value <= 1) {
        int ret = set_configuration(d, value);
        if (ret) return ret;
        ok = 1;
    } else if (s[0] == 0x80 && s[1] == 8 && value == 0 && index == 0 && length == 1) {
        d->control_reply[0] = d->configured; reply = d->control_reply; n = 1; ok = 1;
    } else if (s[0] == 0x81 && s[1] == 10 && value == 0 && index < max_if && length == 1) {
        d->control_reply[0] = (d->ncm_enabled && index == ncm_d_if) ? d->ncm_alt : 0u;
        reply = d->control_reply; n = 1; ok = 1;
    } else if (s[0] == 1 && s[1] == 11 && index < max_if && length == 0) {
        if (d->ncm_enabled && index == ncm_d_if && value <= 1u) {
            if (ncm_set_alt(d, (uint8_t)value) == 0) ok = 1;
        } else if (d->ncm_enabled && index == ncm_c_if && value == 0u) {
            if (!d->active[EP_NCM_NOTIFY] &&
                configure_ep_action(d, EP_NCM_NOTIFY, DWC3_DEPCMD_TYPE_INTR,
                                    64u, CONFIG_ACTION_INIT, 0)) {
                d->ncm_tx_errors++;
            }
            ok = 1;
        } else if (d->mtp_enabled && index == mtp_if && value == 0u) {
            /* USB 2.0 sec 9.1.1.5: abort active MTP transfers & reset EP14/15/17 to DATA0.
             * If prior MTP traffic occurred, bump generation so redwood_mtpd resets session. */
            mtp_reset_endpoints(d);
            if (d->mtp_rx_bytes > 0u || d->mtp_tx_bytes > 0u) {
                d->mtp_generation++;
            }
            ok = 1;
        } else if (d->apple_mode && d->mux_enabled && index == mux_if && value == 0u) {
            mux_reset_endpoints(d);
            if (d->mux_rx_bytes > 0u || d->mux_tx_bytes > 0u) {
                d->mux_generation++;
            }
            ok = 1;
        } else if (value == 0u) {
            ok = 1;
        }
    } else if (!d->apple_mode && s[0] == 0x21 && s[1] == 0x22 && (index == 0 || index == 2) && length == 0 && value <= 3) {
        uint8_t new_dtr = (uint8_t)(value & 1);
        if (index == 0) {
            d->dtr = new_dtr;
            trace(d, DWC3_TRACE_READY, d->configured, d->dtr);
        } else {
            if (d->data_dtr && !new_dtr) {
                /* Host closed COM data port: end any in-flight Bulk-IN TRB BEFORE clearing
                 * data_tx_used so a late XFERCOMPLETE cannot underflow data_tx_used to ~4 GiB. */
                if (d->active[EP_DATA_IN]) {
                    (void)end_transfer(d, EP_DATA_IN);
                    d->active[EP_DATA_IN] = 0;
                }
                d->data_in_length = 0;
                data_rings_reset(d);
            } else if (!d->data_dtr && new_dtr) {
                /* Fresh COM7 host open clears any bounded Port 1 error backoff. */
                d->data_rx_err_streak = 0u;
                d->data_tx_err_streak = 0u;
            }
            d->data_dtr = new_dtr;
        }
        ok = 1;
    } else if (!d->apple_mode && s[0] == 0xa1 && s[1] == 0x21 && (index == 0 || index == 2) && value == 0 && length == 7) {
        reply = (index == 2) ? d->data_line_coding : d->line_coding; n = 7; ok = 1;
    } else if (!d->apple_mode && s[0] == 0x21 && s[1] == 0x20 && (index == 0 || index == 2) && value == 0 && length == 7) {
        d->control_line_port = (index == 2) ? 1u : 0u;
        d->control_out_op = CTRL_OUT_LINE_CODING;
        d->control_length = 7; d->control_state = CTRL_OUT_WAIT; return 0;
    } else if (d->ncm_enabled && s[0] == 0xa1 && s[1] == USB_NCM_REQ_GET_NTB_PARAMETERS &&
               value == 0 && index == ncm_c_if && length > 0u) {
        usb_ncm_build_ntb_parameters(d->control_reply);
        reply = d->control_reply; n = USB_NCM_PARAMS_BYTES; ok = 1;
    } else if (d->ncm_enabled && s[0] == 0xa1 && s[1] == USB_NCM_REQ_GET_NET_ADDRESS &&
               value == 0 && index == ncm_c_if && length >= 6u) {
        copy(d->control_reply, d->ncm_host_mac, 6u);
        reply = d->control_reply; n = 6u; ok = 1;
    } else if (d->ncm_enabled && s[0] == 0x21 && s[1] == USB_NCM_REQ_SET_NET_ADDRESS &&
               value == 0 && index == ncm_c_if && length == 6u) {
        d->control_out_op = CTRL_OUT_NCM_NET_ADDR;
        d->control_length = 6u; d->control_state = CTRL_OUT_WAIT; return 0;
    } else if (d->ncm_enabled && s[0] == 0xa1 && s[1] == USB_NCM_REQ_GET_NTB_FORMAT &&
               value == 0 && index == ncm_c_if && length >= 2u) {
        usb_ncm_put_le16(d->control_reply, 0u); /* NTB-16 */
        reply = d->control_reply; n = 2u; ok = 1;
    } else if (d->ncm_enabled && s[0] == 0x21 && s[1] == USB_NCM_REQ_SET_NTB_FORMAT &&
               index == ncm_c_if && length == 0u && value == 0u) {
        ok = 1; /* NTB-16 accepted; NTB-32 stalls per bmNtbFormatsSupported=1 */
    } else if (d->ncm_enabled && s[0] == 0xa1 && s[1] == USB_NCM_REQ_GET_NTB_INPUT_SIZE &&
               value == 0 && index == ncm_c_if && length >= 4u) {
        usb_ncm_put_le32(d->control_reply, d->ncm_ntb_in_size);
        if (length >= 8u) {
            usb_ncm_put_le16(d->control_reply + 4u, d->ncm_ntb_in_max_dgrams);
            usb_ncm_put_le16(d->control_reply + 6u, 0u);
            n = 8u;
        } else {
            n = 4u;
        }
        reply = d->control_reply; ok = 1;
    } else if (d->ncm_enabled && s[0] == 0x21 && s[1] == USB_NCM_REQ_SET_NTB_INPUT_SIZE &&
               value == 0 && index == ncm_c_if && (length == 4u || length == 8u)) {
        d->control_out_op = CTRL_OUT_NCM_NTB_SIZE;
        d->control_length = length; d->control_state = CTRL_OUT_WAIT; return 0;
    } else if (d->ncm_enabled && s[0] == 0xa1 && s[1] == USB_NCM_REQ_GET_MAX_DGRAM_SIZE &&
               value == 0 && index == ncm_c_if && length >= 2u) {
        usb_ncm_put_le16(d->control_reply, d->ncm_max_datagram);
        reply = d->control_reply; n = 2u; ok = 1;
    } else if (d->ncm_enabled && s[0] == 0x21 && s[1] == USB_NCM_REQ_SET_MAX_DGRAM_SIZE &&
               value == 0 && index == ncm_c_if && length == 2u) {
        d->control_out_op = CTRL_OUT_NCM_MAX_DGRAM;
        d->control_length = 2u; d->control_state = CTRL_OUT_WAIT; return 0;
    } else if (d->ncm_enabled && s[0] == 0xa1 && s[1] == USB_NCM_REQ_GET_CRC_MODE &&
               value == 0 && index == ncm_c_if && length >= 2u) {
        usb_ncm_put_le16(d->control_reply, 0u); /* CRC not appended */
        reply = d->control_reply; n = 2u; ok = 1;
    } else if (d->ncm_enabled && s[0] == 0x21 && s[1] == USB_NCM_REQ_SET_CRC_MODE &&
               index == ncm_c_if && length == 0u && value == 0u) {
        ok = 1;
    } else if (d->ncm_enabled && s[0] == 0x21 && s[1] == USB_NCM_REQ_SET_ETH_PKT_FILTER &&
               index == ncm_c_if && length == 0u) {
        d->ncm_pkt_filter = value;
        if (d->ncm_alt == 1u && !d->active[EP_NCM_NOTIFY] && d->ncm_notify_stage == 0u) {
            d->ncm_notify_stage = 1u;
        }
        ok = 1;
    } else if (d->ncm_enabled && s[0] == 0x21 && s[1] == USB_NCM_REQ_SET_ETH_MCAST &&
               index == ncm_c_if) {
        if (length == 0u) {
            ok = 1;
        } else if (length <= 64u) {
            d->control_out_op = CTRL_OUT_NCM_MCAST;
            d->control_length = length; d->control_state = CTRL_OUT_WAIT; return 0;
        }
    } else if (!d->apple_mode && d->mtp_enabled && (s[0] == 0xc0u || s[0] == 0xc1u) &&
               s[1] == USB_MTP_MS_VENDOR_CODE && length > 0u) {
        if (index == USB_MTP_MS_WINDEX_COMPAT_ID && value == 0u) {
            n = usb_mtp_build_ms_compat_id(d->control_reply, USB_MTP_IF_NUM);
            reply = d->control_reply; ok = 1;
        } else if (index == USB_MTP_MS_WINDEX_EXT_PROPS &&
                   (value == 0u || value == USB_MTP_IF_NUM)) {
            n = usb_mtp_build_ms_ext_props_empty(d->control_reply);
            reply = d->control_reply; ok = 1;
        }
    } else if (d->mtp_enabled && s[0] == 0x21u && s[1] == USB_MTP_REQ_CANCEL &&
               value == 0u && index == mtp_if && length == USB_MTP_CANCEL_REQ_BYTES) {
        d->control_out_op = CTRL_OUT_MTP_CANCEL;
        d->control_length = USB_MTP_CANCEL_REQ_BYTES;
        d->control_state = CTRL_OUT_WAIT;
        return 0;
    } else if (d->mtp_enabled && s[0] == 0x21u && s[1] == USB_MTP_REQ_DEVICE_RESET &&
               value == 0u && index == mtp_if && length == 0u) {
        /* USB Still Image 1.0 sec 5.2.2: abort transfers AND reset EP14/15/17 DATA0 toggle. */
        mtp_reset_endpoints(d);
        d->mtp_generation++;
        d->mtp_resets++;
        d->mtp_status_code = USB_MTP_DEV_STATUS_OK;
        ok = 1;
    } else if (d->mtp_enabled && s[0] == 0xa1u && s[1] == USB_MTP_REQ_GET_DEVICE_STATUS &&
               value == 0u && index == mtp_if && length >= USB_MTP_DEV_STATUS_BYTES) {
        n = usb_mtp_build_device_status(d->control_reply, d->mtp_status_code);
        reply = d->control_reply; ok = 1;
    } else if (s[0] == 2 && s[1] == 1 && value == 0 && length == 0 &&
               ep_addr_allowed(d, index, 0)) {
        unsigned ep = ((index & 15u) << 1) | ((index >> 7) & 1u);
        /* End any active TRB before CLEARSTALL so a halted Bulk EP never wedges. */
        if (ep < EP_COUNT && d->active[ep]) {
            (void)end_transfer(d, ep);
            d->active[ep] = 0;
        }
        if (ep == EP_MTP_IN) { d->mtp_in_length = 0u; d->mtp_zlp_pending = 0u; }
        else if (ep == EP_MTP_OUT) { d->mtp_rx_pending = 0u; d->mtp_rx_len = 0u; }
        else if (ep == EP_MTP_INTR) { d->mtp_intr_pending = 0u; d->mtp_intr_len = 0u; }
        else if (ep == EP_DATA_IN) {
            if (d->apple_mode) { d->mux_in_length = 0u; d->mux_zlp_pending = 0u; }
            else { d->data_in_length = 0u; d->data_zlp_pending = 0u; d->data_tx_err_streak = 0u; }
        } else if (ep == EP_DATA_OUT) {
            if (d->apple_mode) { d->mux_rx_pending = 0u; d->mux_rx_len = 0u; }
            else { d->data_rx_err_streak = 0u; }
        }
        else if (ep == EP_IN) { d->in_length = 0u; d->zlp_pending = 0u; }
        if (ep >= EP_MTP_OUT) {
            if (ep_command(d, ep, DWC3_DEPCMD_CLEARSTALL, 0, 0, 0) != 0) {
                d->mtp_drops++;
            }
            ok = 1;
        } else if (d->apple_mode && (ep == EP_MUX_IN || ep == EP_MUX_OUT)) {
            if (ep_command(d, ep, DWC3_DEPCMD_CLEARSTALL, 0, 0, 0) != 0) {
                d->mux_drops++;
            }
            ok = 1;
        } else if (ep >= EP_NCM_NOTIFY) {
            if ((ep == EP_NCM_OUT || ep == EP_NCM_IN) && d->ncm_alt == 0u) {
                ok = 1;
            } else {
                if (ep_command(d, ep, DWC3_DEPCMD_CLEARSTALL, 0, 0, 0) != 0) {
                    d->ncm_rx_errors++;
                }
                ok = 1;
            }
        } else {
            ok = ep_command(d, ep, DWC3_DEPCMD_CLEARSTALL, 0, 0, 0) == 0;
        }
    }
    if (!ok) {
        if (is_ncm_req) d->ncm_stalls++;
        return stall(d);
    }
    if (length) {
        if (!(s[0] & 0x80) || !reply) return stall(d);
        if (n > length) n = length;
        if (n > sizeof(d->control_reply)) return stall(d);
        copy(buffer(d, 1), reply, n);
        d->control_length = (uint16_t)n;
        d->control_state = CTRL_IN_WAIT;
    } else d->control_state = CTRL_STATUS_IN_WAIT;
    return 0;
}

static int control_not_ready(struct dwc3 *d, unsigned ep, unsigned status)
{
    uint32_t status_type = d->control_three_stage ? DWC3_TRBCTL_CONTROL_STATUS3 :
                                                  DWC3_TRBCTL_CONTROL_STATUS2;
    switch (d->control_state) {
    case CTRL_IN_WAIT:
        if (ep == 1 && status == DEPEVT_STATUS_CONTROL_DATA) {
            d->control_state = CTRL_IN_ACTIVE;
            return transfer(d, 1, DWC3_TRBCTL_CONTROL_DATA, d->control_length);
        }
        if (status == DEPEVT_STATUS_CONTROL_DATA || status == DEPEVT_STATUS_CONTROL_STATUS)
            return stall(d);
        return 0;
    case CTRL_OUT_WAIT:
        if (ep == 0 && status == DEPEVT_STATUS_CONTROL_DATA) {
            uint32_t ep0_mps = d->super_speed ? 512u : 64u;
            d->control_state = CTRL_OUT_ACTIVE;
            return transfer(d, 0, DWC3_TRBCTL_CONTROL_DATA, ep0_mps);
        }
        if (status == DEPEVT_STATUS_CONTROL_DATA || status == DEPEVT_STATUS_CONTROL_STATUS)
            return stall(d);
        return 0;
    case CTRL_STATUS_IN_WAIT:
        if (ep != 1 || status != DEPEVT_STATUS_CONTROL_STATUS) return 0;
        d->control_state = CTRL_STATUS_IN_ACTIVE;
        return transfer(d, 1, status_type, 0);
    case CTRL_STATUS_OUT_WAIT:
        if (ep != 0 || status != DEPEVT_STATUS_CONTROL_STATUS) return 0;
        d->control_state = CTRL_STATUS_OUT_ACTIVE;
        return transfer(d, 0, status_type, 0);
    default: return 0;
    }
}
static int control_complete(struct dwc3 *d, unsigned ep, uint32_t residual)
{
    switch (d->control_state) {
    case CTRL_SETUP:
        if (ep != 0 || residual) return stall(d);
        sync(d, buffer(d, 0), 64, DWC3_FROM_DEVICE);
        return setup_request(d);
    case CTRL_IN_ACTIVE:
        if (ep != 1 || residual) return stall(d);
        d->control_state = CTRL_STATUS_OUT_WAIT; return 0;
    case CTRL_OUT_ACTIVE: {
        uint32_t ep0_mps = d->super_speed ? 512u : 64u;
        if (ep != 0 || residual != ep0_mps - d->control_length) return stall(d);
        sync(d, buffer(d, 0), ep0_mps, DWC3_FROM_DEVICE);
        if (d->control_out_op == CTRL_OUT_LINE_CODING) {
            copy(d->control_line_port ? d->data_line_coding : d->line_coding, buffer(d, 0), 7);
        } else if (d->control_out_op == CTRL_OUT_NCM_NTB_SIZE) {
            uint32_t req = usb_ncm_get_le32(buffer(d, 0));
            uint32_t eff = USB_NCM_NTB_MAX_SIZE;
            if (!usb_ncm_validate_ntb_input_size(req, &eff)) {
                d->ncm_stalls++;
                return stall(d);
            }
            d->ncm_ntb_in_size = eff;
            if (d->control_length == 8u) {
                uint16_t dgrams = usb_ncm_get_le16(buffer(d, 0) + 4u);
                if (dgrams == 0u || dgrams > USB_NCM_MAX_DATAGRAMS) {
                    dgrams = (uint16_t)USB_NCM_MAX_DATAGRAMS;
                }
                d->ncm_ntb_in_max_dgrams = dgrams;
            }
        } else if (d->control_out_op == CTRL_OUT_NCM_MAX_DGRAM) {
            uint16_t req = usb_ncm_get_le16(buffer(d, 0));
            if (req < USB_NCM_ETH_MAX_SEGMENT) {
                d->ncm_stalls++;
                return stall(d);
            }
            if (req > USB_NCM_ETH_MAX_FRAME) req = (uint16_t)USB_NCM_ETH_MAX_FRAME;
            d->ncm_max_datagram = req;
        } else if (d->control_out_op == CTRL_OUT_NCM_NET_ADDR) {
            copy(d->ncm_host_mac, buffer(d, 0), 6u);
        } else if (d->control_out_op == CTRL_OUT_MTP_CANCEL) {
            uint32_t txid = 0u;
            if (!usb_mtp_parse_cancel_req(buffer(d, 0), &txid)) return stall(d);
            mtp_abort_transfers(d);
            d->mtp_cancel_txid = txid;
            d->mtp_cancel_seq++;
            d->mtp_resets++;
            d->mtp_status_code = USB_MTP_DEV_STATUS_OK;
        } else if (d->control_out_op == CTRL_OUT_SET_SEL) {
            copy(d->ss_sel, buffer(d, 0), 6u);
        }
        d->control_state = CTRL_STATUS_IN_WAIT; return 0;
    }
    case CTRL_STATUS_IN_ACTIVE:
    case CTRL_STATUS_OUT_ACTIVE: return setup_phase(d);
    default: return stall(d);
    }
}
static int pump(struct dwc3 *d)
{
    uint32_t n;
    if (!d->configured) return 0;
    if (!d->apple_mode) {
        /* Port 0 (Console + SXNU1): unchanged behavior, 8B linear ring copy */
        if (!d->active[EP_OUT] && transfer(d, EP_OUT, DWC3_TRBCTL_NORMAL, EP_BUFFER_BYTES)) return -4;
        if (d->dtr && !d->active[EP_IN]) {
            n = d->tx_used < EP_BUFFER_BYTES ? d->tx_used : EP_BUFFER_BYTES;
            if (n || d->zlp_pending) {
                if (n) {
                    uint8_t *dst = buffer(d, EP_IN);
                    uint32_t first = TX_BYTES - d->tx_tail;
                    if (first > n) first = n;
                    copy(dst, d->tx + d->tx_tail, first);
                    if (n > first) copy(dst + first, d->tx, n - first);
                }
                if (transfer(d, EP_IN, DWC3_TRBCTL_NORMAL, n)) return -4;
                d->in_length = n;
            }
        }
        /* Port 1 (High-Speed Data): arm 32 KiB bulk-OUT only when >= 32 KiB ring space free (HW NAK flow control!).
         * Bound consecutive STARTTRANSFER failures so a faulted EP8 can never burn COMMAND_POLLS or starve COM6. */
        if (!d->active[EP_DATA_OUT] && d->data_rx_err_streak < DWC3_DATA_ERR_STREAK_MAX &&
            (DWC3_DATA_RX_BYTES - d->data_rx_used) >= DATA_EP_BYTES) {
            if (transfer(d, EP_DATA_OUT, DWC3_TRBCTL_NORMAL, DATA_EP_BYTES)) {
                d->data_rx_errors++;
                d->data_rx_err_streak++;
            }
        }
        /* Port 1 bulk-IN: 4 KiB paced chunks in HS (protects Win11 usbser.sys ContinuousReader from
         * silent 1024 B CE_RXOVER drops), full 32 KiB chunks in SuperSpeed, with bounded fault backoff. */
        if (d->data_dtr && !d->active[EP_DATA_IN] && d->data_tx_err_streak < DWC3_DATA_ERR_STREAK_MAX) {
            uint32_t max_trb = d->super_speed ? DATA_EP_BYTES : DATA_IN_HS_BYTES;
            n = d->data_tx_used < max_trb ? d->data_tx_used : max_trb;
            if (n || d->data_zlp_pending) {
                uint8_t *dst = buffer(d, EP_DATA_IN);
                uint32_t first = DWC3_DATA_TX_BYTES - d->data_tx_tail;
                if (first > n) first = n;
                if (first) copy(dst, d->data_tx + d->data_tx_tail, first);
                if (n > first) copy(dst + first, d->data_tx, n - first);
                if (transfer(d, EP_DATA_IN, DWC3_TRBCTL_NORMAL, n)) {
                    d->data_tx_errors++;
                    if (++d->data_tx_err_streak >= DWC3_DATA_ERR_STREAK_MAX) {
                        /* Persistent HW failure after bounded retries: drain stuck TX ring & ZLP
                         * so dwc3_data_tx_can_submit() returns 0 and never livelocks irq_arm(). */
                        d->data_tx_head = d->data_tx_tail = d->data_tx_used = 0u;
                        d->data_zlp_pending = 0u;
                    }
                } else {
                    d->data_in_length = n;
                    d->data_zlp_pending = 0u;
                }
            }
        }
    } else if (d->mux_enabled && d->control_state == CTRL_SETUP) {
        /* Apple USBMux interface (0xFF/0xFE/0x02): 32 KiB Bulk OUT/IN + explicit ZLP on EP8/EP9. */
        if (!d->active[EP_MUX_OUT] && !d->mux_rx_pending) {
            if (transfer(d, EP_MUX_OUT, DWC3_TRBCTL_NORMAL, DATA_EP_BYTES)) {
                d->mux_drops++;
            }
        }
        if (d->mux_zlp_pending && !d->active[EP_MUX_IN]) {
            if (transfer(d, EP_MUX_IN, DWC3_TRBCTL_NORMAL, 0u) == 0) {
                d->mux_in_length = 0u;
                d->mux_zlp_pending = 0u;
            } else {
                d->mux_drops++;
            }
        }
    }
    /* Port 2 (CDC-NCM 1.0 Ethernet): Interrupt IN notifications + Bulk OUT NTB16 + ZLP.
     * Defer NCM EP STARTTRANSFER until EP0 returns to CTRL_SETUP so no NCM command races
     * an in-flight SET_INTERFACE Status stage on DWC_usb32. */
    if (d->ncm_enabled && d->control_state == CTRL_SETUP) {
        if (!d->active[EP_NCM_NOTIFY] && d->ncm_notify_stage != 0u) {
            uint32_t speed = current_ncm_speed_bps(d);
            uint32_t nlen = 0u;
            if (d->ncm_notify_stage == 1u) {
                usb_ncm_build_notif_speed(buffer(d, EP_NCM_NOTIFY), (uint16_t)ncm_comm_if(d), speed, speed);
                nlen = USB_NCM_NOTIF_SPEED_BYTES;
            } else if (d->ncm_notify_stage == 2u) {
                usb_ncm_build_notif_conn(buffer(d, EP_NCM_NOTIFY), (uint16_t)ncm_comm_if(d), 1);
                nlen = USB_NCM_NOTIF_CONN_BYTES;
            } else if (d->ncm_notify_stage == 3u) {
                usb_ncm_build_notif_conn(buffer(d, EP_NCM_NOTIFY), (uint16_t)ncm_comm_if(d), 0);
                nlen = USB_NCM_NOTIF_CONN_BYTES;
            }
            if (nlen && transfer(d, EP_NCM_NOTIFY, DWC3_TRBCTL_NORMAL, nlen)) {
                d->ncm_tx_errors++;
                d->ncm_notify_stage = 0u;
            }
        }
        if (d->ncm_alt == 1u) {
            /* Arm 16 KiB NTB16 Bulk OUT only after previous NTB16 has been consumed (HW NAK flow control). */
            if (!d->active[EP_NCM_OUT] && !d->ncm_rx_pending) {
                if (transfer(d, EP_NCM_OUT, DWC3_TRBCTL_NORMAL, NCM_EP_BYTES)) {
                    d->ncm_rx_errors++;
                }
            }
            if (d->ncm_zlp_pending && !d->active[EP_NCM_IN]) {
                if (transfer(d, EP_NCM_IN, DWC3_TRBCTL_NORMAL, 0u) == 0) {
                    d->ncm_in_length = 0u;
                    d->ncm_zlp_pending = 0u;
                } else {
                    d->ncm_tx_errors++;
                }
            }
        }
    }
    /* Port 3 (USB Still Image / MTP 1.1): 32 KiB Bulk OUT/IN + explicit ZLP + 28B Intr IN.
     * Defer STARTTRANSFER until EP0 returns to CTRL_SETUP so MTP never races EP0 Status stage. */
    if (d->mtp_enabled && d->control_state == CTRL_SETUP) {
        /* Arm 32 KiB Bulk OUT only when previous buffer was drained into SPSC (HW NAK backpressure). */
        if (!d->active[EP_MTP_OUT] && !d->mtp_rx_pending) {
            if (transfer(d, EP_MTP_OUT, DWC3_TRBCTL_NORMAL, MTP_EP_BYTES)) {
                d->mtp_drops++;
            }
        }
        if (d->mtp_zlp_pending && !d->active[EP_MTP_IN]) {
            if (transfer(d, EP_MTP_IN, DWC3_TRBCTL_NORMAL, 0u) == 0) {
                d->mtp_in_length = 0u;
                d->mtp_zlp_pending = 0u;
            } else {
                d->mtp_drops++;
            }
        }
        if (d->mtp_intr_pending && !d->active[EP_MTP_INTR]) {
            if (transfer(d, EP_MTP_INTR, DWC3_TRBCTL_NORMAL, d->mtp_intr_len) == 0) {
                d->mtp_intr_pending = 0u;
            } else {
                d->mtp_drops++;
                d->mtp_intr_pending = 0u;
            }
        }
    }
    return 0;
}
static int device_event(struct dwc3 *d, unsigned event)
{
    unsigned i, speed;
    trace(d, DWC3_TRACE_DEVICE_EVENT, event, rd(d, DWC3_DSTS));
    if (event == DWC3_DEVT_USBRST || event == DWC3_DEVT_DISCONN ||
        event == DWC3_DEVT_ERRTICERR || event == DWC3_DEVT_EVNTOVERFLOW) {
        uint8_t was_configured = d->configured;
        d->configured = d->dtr = d->data_dtr = d->zlp_pending = d->data_zlp_pending = 0;
        d->super_speed = 0u;
        d->in_length = 0;
        d->data_in_length = 0;
        rx_reset(d);
        data_rings_reset(d);
        ncm_state_reset(d);
        if (d->mtp_enabled) {
            mtp_state_reset(d);
            /* Only count bus reset/disconnect/ESD glitch after host configured the device (ignore
             * pre-enumeration USB reset chatter during initial host attach). */
            if (was_configured) {
                d->mtp_resets++;
            }
        }
        if (d->apple_mode) {
            mux_state_reset(d);
            if (was_configured) {
                d->mux_resets++;
            }
        }
        /* End ALL active endpoints (including EP0 CTRL_SETUP / CTRL_STATUS) best-effort without
         * poisoning d->failed so USB hotplug replug, ESD glitches, and Windows xHCI bus resets
         * re-enumerate cleanly (aligned with upstream Linux dwc3 gadget.c). */
        for (i = 0; i < EP_COUNT; i++) {
            if (ep_unused(d, i)) continue;
            if (d->active[i]) {
                (void)end_transfer(d, i);
                d->active[i] = 0;
            }
        }
        wr(d, DWC3_DALEPENA, 3);
        wr(d, DWC3_DCFG, rd(d, DWC3_DCFG) & ~(DWC3_DCFG_LPM_CAP | DWC3_DCFG_DEVADDR_MASK));
        {
            uint32_t g2 = rd(d, DWC3_GUSB2PHYCFG(0));
            uint32_t bad_u2 = DWC3_GUSB2PHYCFG_SUSPHY | (1u << 8);
            if ((g2 & bad_u2) != 0u) {
                wr(d, DWC3_GUSB2PHYCFG(0), g2 & ~bad_u2);
            }
        }
        if (d->ss_capable) {
            /* Keep QMP PIPE3 awake across bus resets/replugs so next attach can train SuperSpeed. */
            wr(d, DWC3_GUSB3PIPECTL(0),
               rd(d, DWC3_GUSB3PIPECTL(0)) & ~DWC3_GUSB3PIPECTL_SUSPHY);
        }
        d->control_state = CTRL_SETUP;
        return 0;
    }
    if (event == DWC3_DEVT_CONNECTDONE) {
        unsigned ep0_mps;
        speed = rd(d, DWC3_DSTS) & DWC3_DSTS_CONNECTSPD;
        if ((speed == DWC3_DSTS_SUPERSPEED || speed == DWC3_DSTS_SUPERSPEED_PLUS) &&
            d->ss_capable) {
            d->super_speed = (speed == DWC3_DSTS_SUPERSPEED_PLUS) ? 2u : 1u;
            d->full_speed = 0u;
            d->packet_size = 1024u;
            ep0_mps = 512u;
            /* USB 3.0 sec 9.6.1: bcdUSB=0x0300, bMaxPacketSize0=9 (2^9=512B). */
            d->device_descriptor[2] = 0x00u;
            d->device_descriptor[3] = 0x03u;
            d->device_descriptor[7] = 9u;
        } else if (speed == DWC3_DSTS_HIGHSPEED || speed == DWC3_DSTS_FULLSPEED1 ||
                   speed == DWC3_DSTS_FULLSPEED2) {
            /* Safe automatic HS/FS fallback (including when SS-capable host/cable negotiates USB 2.0). */
            d->super_speed = 0u;
            d->full_speed = speed != DWC3_DSTS_HIGHSPEED;
            d->packet_size = d->full_speed ? 64u : 512u;
            ep0_mps = 64u;
            d->device_descriptor[2] = d->ss_capable ? 0x10u : 0x00u;
            d->device_descriptor[3] = 0x02u;
            d->device_descriptor[7] = 64u;
        } else {
            return -6;
        }
        if (configure_ep(d, 0, DWC3_DEPCMD_TYPE_CONTROL, ep0_mps, 1) ||
            configure_ep(d, 1, DWC3_DEPCMD_TYPE_CONTROL, ep0_mps, 1)) return -4;
        if (d->apple_mode) {
            if (d->mux_enabled &&
                (configure_ep(d, EP_MUX_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1) ||
                 configure_ep(d, EP_MUX_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1))) {
                return -4;
            }
        } else {
            if (configure_ep(d, EP_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1) ||
                configure_ep(d, EP_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1) ||
                configure_ep(d, EP_DATA_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1) ||
                configure_ep(d, EP_DATA_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1)) return -4;
        }
        if (d->ncm_enabled) {
            if (configure_ep(d, EP_NCM_NOTIFY, DWC3_DEPCMD_TYPE_INTR, 64, 1) ||
                configure_ep(d, EP_NCM_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1) ||
                configure_ep(d, EP_NCM_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1)) {
                d->ncm_tx_errors++;
                d->ncm_enabled = 0u;
                d->ncm_disable_reason = 5u;
                d->init_diag.ncm_enabled = 0u;
                d->init_diag.ncm_disable_reason = 5u;
                if (d->mtp_enabled) {
                    d->mtp_enabled = 0u;
                    d->mtp_disable_reason = 5u;
                    d->init_diag.mtp_enabled = 0u;
                    d->init_diag.mtp_disable_reason = 5u;
                }
                if (d->ss_capable) build_ss_config(d);
            }
        }
        if (d->mtp_enabled) {
            if (configure_ep(d, EP_MTP_INTR, DWC3_DEPCMD_TYPE_INTR, USB_MTP_INTR_MAX_PACKET, 1) ||
                configure_ep(d, EP_MTP_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1) ||
                configure_ep(d, EP_MTP_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1)) {
                d->mtp_drops++;
                d->mtp_enabled = 0u;
                d->mtp_disable_reason = 5u;
                d->init_diag.mtp_enabled = 0u;
                d->init_diag.mtp_disable_reason = 5u;
                if (d->ss_capable) build_ss_config(d);
            }
        }
        if (d->super_speed) {
            /* SuperSpeed active: keep QMP PIPE3 awake (SUSPHY=0). */
            wr(d, DWC3_GUSB3PIPECTL(0),
               rd(d, DWC3_GUSB3PIPECTL(0)) & ~DWC3_GUSB3PIPECTL_SUSPHY);
        } else {
            /* Keep unused QMP SuperSpeed PHY in P3 low-power during HS/FS device operation. */
            wr(d, DWC3_GUSB3PIPECTL(0),
               rd(d, DWC3_GUSB3PIPECTL(0)) | DWC3_GUSB3PIPECTL_SUSPHY);
        }
        return setup_phase(d);
    }
    return 0;
}
static int handle_event(struct dwc3 *d, uint32_t event)
{
    unsigned ep, type, status;
    uint32_t residual;
    if (event & 1u) {
        if (((event >> 1) & 127u) == 0) return device_event(d, (event >> 8) & 15u);
        trace(d, DWC3_TRACE_BAD_EVENT, event, 0); return 0;
    }
    ep = (event >> 1) & 31u;
    type = (event >> 6) & 15u;
    status = (event >> 12) & 15u;
    if (ep_unused(d, ep)) {
        trace(d, DWC3_TRACE_BAD_EVENT, event, 1); return 0;
    }
    if (type == DWC3_DEPEVT_XFERCOMPLETE) {
        if (!d->active[ep]) return 0;
        sync(d, trb(d, ep), 64, DWC3_FROM_DEVICE);
        residual = trb(d, ep)->size & DWC3_TRB_SIZE_MASK;
        d->active[ep] = 0;
        if (status & DEPEVT_STATUS_BUSERR) {
            if (ep == EP_MTP_IN) { d->mtp_in_length = 0u; d->mtp_drops++; return 0; }
            if (ep == EP_MTP_INTR) { d->mtp_intr_len = 0u; d->mtp_drops++; return 0; }
            if (ep >= EP_MTP_OUT) { d->mtp_drops++; return 0; }
            if (ep == EP_NCM_IN) { d->ncm_in_length = 0u; d->ncm_tx_errors++; return 0; }
            if (ep >= EP_NCM_NOTIFY) { d->ncm_rx_errors++; return 0; }
            if (ep == EP_DATA_IN) {
                if (d->apple_mode) {
                    d->mux_in_length = 0u; d->mux_zlp_pending = 0u; d->mux_drops++;
                    return 0;
                }
                d->data_in_length = 0u; d->data_zlp_pending = 0u; d->data_tx_errors++;
                if (d->data_tx_err_streak < DWC3_DATA_ERR_STREAK_MAX &&
                    ++d->data_tx_err_streak >= DWC3_DATA_ERR_STREAK_MAX) {
                    d->data_tx_head = d->data_tx_tail = d->data_tx_used = 0u;
                }
                return 0;
            }
            if (ep == EP_DATA_OUT) {
                if (d->apple_mode) {
                    d->mux_drops++;
                    return 0;
                }
                d->data_rx_errors++;
                if (d->data_rx_err_streak < DWC3_DATA_ERR_STREAK_MAX) d->data_rx_err_streak++;
                return 0;
            }
            return -8;
        }
        if (ep < 2 && DWC3_TRB_SIZE_TRBSTS(trb(d, ep)->size) == DWC3_TRBSTS_SETUP_PENDING)
            return stall(d);
        if (ep < 2) return control_complete(d, ep, residual);
        if (DWC3_TRB_SIZE_TRBSTS(trb(d, ep)->size) != DWC3_TRBSTS_OK) {
            if (ep == EP_MTP_IN) { d->mtp_in_length = 0u; d->mtp_drops++; return 0; }
            if (ep == EP_MTP_INTR) { d->mtp_intr_len = 0u; d->mtp_drops++; return 0; }
            if (ep >= EP_MTP_OUT) { d->mtp_drops++; return 0; }
            if (ep == EP_NCM_IN) { d->ncm_in_length = 0u; d->ncm_tx_errors++; return 0; }
            if (ep >= EP_NCM_NOTIFY) { d->ncm_rx_errors++; return 0; }
            if (ep == EP_DATA_IN) {
                if (d->apple_mode) {
                    d->mux_in_length = 0u; d->mux_zlp_pending = 0u; d->mux_drops++;
                    return 0;
                }
                d->data_in_length = 0u; d->data_zlp_pending = 0u; d->data_tx_errors++;
                if (d->data_tx_err_streak < DWC3_DATA_ERR_STREAK_MAX &&
                    ++d->data_tx_err_streak >= DWC3_DATA_ERR_STREAK_MAX) {
                    d->data_tx_head = d->data_tx_tail = d->data_tx_used = 0u;
                }
                return 0;
            }
            if (ep == EP_DATA_OUT) {
                if (d->apple_mode) {
                    d->mux_drops++;
                    return 0;
                }
                d->data_rx_errors++;
                if (d->data_rx_err_streak < DWC3_DATA_ERR_STREAK_MAX) d->data_rx_err_streak++;
                return 0;
            }
            return -8;
        }
        if (ep == EP_OUT) {
            if (residual > EP_BUFFER_BYTES) return -8;
            uint32_t got = EP_BUFFER_BYTES - residual;
            if (got) {
                sync(d, buffer(d, EP_OUT), (got + 63u) & ~63u, DWC3_FROM_DEVICE);
                rx_push(d, buffer(d, EP_OUT), got);
            }
        } else if (ep == EP_IN) {
            if (residual > d->in_length) return -8;
            uint32_t sent = d->in_length - residual;
            if (sent > d->tx_used) sent = d->tx_used;
            d->tx_tail = (d->tx_tail + sent) % TX_BYTES;
            d->tx_used -= sent;
            d->zlp_pending = d->in_length != 0 && residual == 0 &&
                             (d->in_length % d->packet_size) == 0;
        } else if (ep == EP_DATA_OUT) {
            if (d->apple_mode) {
                if (residual > DATA_EP_BYTES) { d->mux_drops++; return 0; }
                uint32_t got = DATA_EP_BYTES - residual;
                if (got && d->configured) {
                    uint32_t sbytes = (got + 63u) & ~63u;
                    if (sbytes > DATA_EP_BYTES) sbytes = DATA_EP_BYTES;
                    sync(d, buffer(d, EP_MUX_OUT), sbytes, DWC3_FROM_DEVICE);
                    d->mux_rx_len = got;
                    d->mux_rx_pending = 1u;
                    d->mux_rx_bytes += got;
                }
                return 0;
            }
            if (residual > DATA_EP_BYTES) {
                d->data_rx_errors++;
                if (d->data_rx_err_streak < DWC3_DATA_ERR_STREAK_MAX) d->data_rx_err_streak++;
                return 0;
            }
            d->data_rx_err_streak = 0u;
            uint32_t got = DATA_EP_BYTES - residual;
            if (got) {
                uint32_t sbytes = (got + 63u) & ~63u;
                if (sbytes > DATA_EP_BYTES) sbytes = DATA_EP_BYTES;
                sync(d, buffer(d, EP_DATA_OUT), sbytes, DWC3_FROM_DEVICE);
                data_rx_push(d, buffer(d, EP_DATA_OUT), got);
                d->data_rx_bytes += got;
            }
        } else if (ep == EP_DATA_IN) {
            if (d->apple_mode) {
                if (residual > d->mux_in_length) {
                    d->mux_drops++;
                    d->mux_in_length = 0u;
                    return 0;
                }
                d->mux_tx_bytes += (d->mux_in_length - residual);
                d->mux_in_length = 0u;
                return 0;
            }
            if (residual > d->data_in_length) {
                d->data_tx_errors++;
                d->data_in_length = 0u;
                d->data_zlp_pending = 0u;
                if (d->data_tx_err_streak < DWC3_DATA_ERR_STREAK_MAX &&
                    ++d->data_tx_err_streak >= DWC3_DATA_ERR_STREAK_MAX) {
                    d->data_tx_head = d->data_tx_tail = d->data_tx_used = 0u;
                }
                return 0;
            }
            d->data_tx_err_streak = 0u;
            uint32_t sent = d->data_in_length - residual;
            if (sent > d->data_tx_used) sent = d->data_tx_used;
            d->data_tx_tail = (d->data_tx_tail + sent) & DATA_TX_MASK;
            d->data_tx_used -= sent;
            if (d->data_in_length == 0u) {
                d->data_tx_zlp++;
                d->data_zlp_pending = 0u;
            } else {
                d->data_tx_bytes += sent;
                d->data_tx_chunks++;
                /* Emit terminating ZLP only when stream ends on an exact MPS boundary
                 * (data_tx_used == 0); never inject spurious mid-stream ZLPs. */
                d->data_zlp_pending = (residual == 0u &&
                                       (d->data_in_length % d->packet_size) == 0u &&
                                       d->data_tx_used == 0u) ? 1u : 0u;
            }
            d->data_in_length = 0u;
        } else if (ep == EP_NCM_NOTIFY) {
            d->ncm_notif_tx++;
            if (d->ncm_notify_stage == 1u) d->ncm_notify_stage = 2u;
            else d->ncm_notify_stage = 0u;
        } else if (ep == EP_NCM_OUT) {
            if (residual > NCM_EP_BYTES) { d->ncm_rx_errors++; return 0; }
            uint32_t got = NCM_EP_BYTES - residual;
            if (got && d->ncm_alt == 1u) {
                uint32_t sbytes = (got + 63u) & ~63u;
                if (sbytes > NCM_EP_BYTES) sbytes = NCM_EP_BYTES;
                sync(d, buffer(d, EP_NCM_OUT), sbytes, DWC3_FROM_DEVICE);
                d->ncm_rx_len = got;
                d->ncm_rx_pending = 1u;
                d->ncm_rx_ntbs++;
                d->ncm_rx_bytes += got;
            }
        } else if (ep == EP_NCM_IN) {
            if (residual > d->ncm_in_length) { d->ncm_tx_errors++; d->ncm_in_length = 0u; return 0; }
            uint32_t sent = d->ncm_in_length - residual;
            if (d->ncm_in_length != 0u) {
                d->ncm_tx_ntbs++;
                d->ncm_tx_bytes += sent;
                d->ncm_zlp_pending = (residual == 0u &&
                    usb_ncm_needs_zlp(d->ncm_in_length, d->ncm_ntb_in_size, d->packet_size)) ? 1u : 0u;
            } else {
                d->ncm_zlp_pending = 0u;
            }
            d->ncm_in_length = 0u;
        } else if (ep == EP_MTP_OUT) {
            if (residual > MTP_EP_BYTES) { d->mtp_drops++; return 0; }
            uint32_t got = MTP_EP_BYTES - residual;
            if (got && d->configured) {
                uint32_t sbytes = (got + 63u) & ~63u;
                if (sbytes > MTP_EP_BYTES) sbytes = MTP_EP_BYTES;
                sync(d, buffer(d, EP_MTP_OUT), sbytes, DWC3_FROM_DEVICE);
                d->mtp_rx_len = got;
                d->mtp_rx_pending = 1u;
                d->mtp_rx_bytes += got;
            }
        } else if (ep == EP_MTP_IN) {
            if (residual > d->mtp_in_length) {
                d->mtp_drops++;
                d->mtp_in_length = 0u;
                return 0;
            }
            d->mtp_tx_bytes += (d->mtp_in_length - residual);
            d->mtp_in_length = 0u;
        } else if (ep == EP_MTP_INTR) {
            d->mtp_intr_len = 0u;
        }
    } else if (type == DWC3_DEPEVT_XFERNOTREADY && !d->active[ep] && ep < 2) {
        return control_not_ready(d, ep, status);
    }
    return 0;
}

size_t dwc3_context_bytes(void) { return sizeof(struct dwc3); }
int dwc3_init(void *context, size_t context_bytes,
                  const struct dwc3_platform *platform,
                  const struct dwc3_identity *identity,
                  void *dma_cpu, uint64_t dma_device, size_t dma_bytes)
{
    return dwc3_init_flags(context, context_bytes, platform, identity,
                           dma_cpu, dma_device, dma_bytes, 0u);
}
int dwc3_init_flags(void *context, size_t context_bytes,
                    const struct dwc3_platform *platform,
                    const struct dwc3_identity *identity,
                    void *dma_cpu, uint64_t dma_device, size_t dma_bytes,
                    uint32_t init_flags)
{
    struct dwc3 *d = context;
    unsigned ep, interrupts, total_eps, in_eps;
    uint32_t id, params;
    size_t manufacturer_chars, product_chars, serial_chars;
    static const uint8_t default_host_mac[6] = { 0x02u, 0x78u, 0x9Au, 0x00u, 0x00u, 0x01u };
    if (!context || ((uintptr_t)context & 7u) || context_bytes < sizeof(*d) ||
        !platform || !platform->read32 || !platform->write32 || !platform->delay_us ||
        !platform->dma_sync || !platform->barrier || !dma_cpu ||
        ((uintptr_t)dma_cpu & (DWC3_DMA_ALIGNMENT - 1)) ||
        (dma_device & (DWC3_DMA_ALIGNMENT - 1)) ||
        dma_device > UINT64_MAX - DWC3_DMA_BYTES || dma_bytes < DWC3_DMA_BYTES)
        return -1;
    if (!identity || !identity->vid || !identity->pid ||
        !(manufacturer_chars = identity_chars_max(identity->manufacturer, 31u)) ||
        !(product_chars = identity_chars_max(identity->product, 31u)) ||
        !(serial_chars = identity_chars_max(identity->serial, 44u))) return -1;
    zero(d, sizeof(*d)); copy(&d->io, platform, sizeof(*platform));
    if (init_flags & DWC3_INIT_FLAG_APPLE_MODE) {
        d->apple_mode = 1u;
        d->mux_enabled = 1u;
        if (init_flags & DWC3_INIT_FLAG_APPLE_NCM) {
            init_flags &= ~(DWC3_INIT_FLAG_NO_NCM | DWC3_INIT_FLAG_SUPERSPEED);
        } else {
            init_flags = (init_flags | DWC3_INIT_FLAG_NO_NCM) & ~DWC3_INIT_FLAG_SUPERSPEED;
        }
    }
    copy(d->device_descriptor, d->apple_mode ? device_descriptor_apple : device_descriptor,
         sizeof(device_descriptor));
    d->device_descriptor[8] = (uint8_t)identity->vid;
    d->device_descriptor[9] = (uint8_t)(identity->vid >> 8);
    d->device_descriptor[10] = (uint8_t)identity->pid;
    d->device_descriptor[11] = (uint8_t)(identity->pid >> 8);
    string_descriptor(d->manufacturer, identity->manufacturer, manufacturer_chars);
    string_descriptor(d->product, identity->product, product_chars);
    string_descriptor(d->serial, identity->serial, serial_chars);
    string_descriptor(d->ncm_mac_string, USB_NCM_HOST_MAC_HEX, 12u);
    copy(d->ncm_host_mac, default_host_mac, 6u);
    string_descriptor(d->mtp_if_string, "MTP", 3u);
    string_descriptor(d->apple_ptp_string, "PTP", 3u);
    string_descriptor(d->apple_mux_string, "Apple Mobile Device", 19u);
    (void)usb_mtp_build_ms_os_string(d->mtp_ms_os_string);
    d->dma_cpu = dma_cpu; d->dma_device = dma_device;
    d->packet_size = 512;
    d->ncm_ntb_in_size = USB_NCM_NTB_MAX_SIZE;
    d->ncm_ntb_in_max_dgrams = (uint16_t)USB_NCM_MAX_DATAGRAMS;
    d->ncm_max_datagram = (uint16_t)USB_NCM_ETH_MAX_SEGMENT;
    d->mtp_status_code = USB_MTP_DEV_STATUS_OK;
    d->line_coding[0] = 0; d->line_coding[1] = 0xc2; d->line_coding[2] = 1; d->line_coding[6] = 8;
    copy(d->data_line_coding, d->line_coding, 7);
    id = rd(d, DWC3_GSNPSID); trace(d, DWC3_TRACE_ID, id, 0);
    if ((id & 0xffff0000u) != 0x55330000u && (id & 0xffff0000u) != 0x33310000u &&
        (id & 0xffff0000u) != 0x33320000u)
        return -2;
    d->usb31 = (id & 0xffff0000u) == 0x33310000u || (id & 0xffff0000u) == 0x33320000u;
    d->dwc32 = (id & 0xffff0000u) == 0x33320000u;
    params = rd(d, DWC3_GHWPARAMS3);
    total_eps = (params >> 12) & 63u;
    in_eps = (params >> 18) & 31u;
    d->init_diag.snpsid = id;
    d->init_diag.total_eps = total_eps;
    d->init_diag.in_eps = in_eps;
    if (total_eps < 10u || in_eps < 5u || in_eps > total_eps || total_eps - in_eps < 5u) {
        trace(d, DWC3_TRACE_ID, DWC3_GHWPARAMS3, params);
        return -2;
    }
#if DWC3_ENABLE_NCM
    if (!(init_flags & DWC3_INIT_FLAG_NO_NCM)) {
        if (total_eps >= 14u && in_eps >= 7u && total_eps - in_eps >= 7u) {
            d->ncm_enabled = 1u;
        } else {
            d->ncm_disable_reason = 1u;
        }
    } else {
        d->ncm_disable_reason = 6u;
    }
#else
    (void)init_flags;
    d->ncm_disable_reason = 6u;
#endif
    if (d->apple_mode && d->ncm_enabled) {
        d->device_descriptor[4] = 0xefu;
        d->device_descriptor[5] = 0x02u;
        d->device_descriptor[6] = 0x01u;
    }
#if DWC3_ENABLE_MTP
    /* Require NCM active (in debug mode) or Apple Mode so bInterfaceNumber stays contiguous. */
    if (!(init_flags & DWC3_INIT_FLAG_NO_MTP)) {
        if ((d->ncm_enabled || d->apple_mode) && total_eps >= EP_COUNT &&
            in_eps >= 9u && total_eps - in_eps >= 8u) {
            d->mtp_enabled = 1u;
        } else {
            d->mtp_disable_reason = 1u;
        }
    } else {
        d->mtp_disable_reason = 6u;
    }
#else
    d->mtp_disable_reason = 6u;
#endif
    params = rd(d, DWC3_GHWPARAMS1);
    interrupts = (params >> 15) & 63u;
    if (!interrupts || interrupts > 32) {
        trace(d, DWC3_TRACE_ID, DWC3_GHWPARAMS1, params);
        return -2;
    }
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP);
    if (wait_mask(d, DWC3_DSTS, DWC3_DSTS_DEVCTRLHLT, DWC3_DSTS_DEVCTRLHLT)) return -3;
    wr(d, DWC3_GUSB2PHYCFG(0),
       rd(d, DWC3_GUSB2PHYCFG(0)) & ~(DWC3_GUSB2PHYCFG_SUSPHY | (1u << 8)));
    wr(d, DWC3_GUSB3PIPECTL(0),
       rd(d, DWC3_GUSB3PIPECTL(0)) & ~DWC3_GUSB3PIPECTL_SUSPHY);
    d->io.delay_us(d->io.cookie, 1000);
    wr(d, DWC3_DCTL, (rd(d, DWC3_DCTL) & ~(DWC3_DCTL_RUN_STOP | (0xfu << 5))) |
                     DWC3_DCTL_CSFTRST);
    if (wait_mask_limit(d, DWC3_DCTL, DWC3_DCTL_CSFTRST, 0, 200000u)) return -3;
    wr(d, DWC3_GUSB2PHYCFG(0),
       rd(d, DWC3_GUSB2PHYCFG(0)) & ~(DWC3_GUSB2PHYCFG_SUSPHY | (1u << 8)));
    if (d->usb31)
        wr(d, DWC3_GUCTL1, ((rd(d, DWC3_GUCTL1) | 0x81000000u) & ~0xe00000u) | 0x600000u);
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0);
    for (ep = 0; ep < interrupts; ep++) {
        wr(d, DWC3_GEVNTSIZ(ep), 1u << 31);
        params = rd(d, DWC3_GEVNTCOUNT(ep)) & DWC3_GEVNTCOUNT_MASK;
        wr(d, DWC3_GEVNTCOUNT(ep), params);
        wr(d, DWC3_GEVNTADRLO(ep), 0); wr(d, DWC3_GEVNTADRHI(ep), 0);
    }
    zero(dma_cpu, DWC3_DMA_BYTES);
    sync(d, dma_cpu, DWC3_DMA_BYTES, DWC3_TO_DEVICE);
    wr(d, DWC3_GCTL, (rd(d, DWC3_GCTL) & ~(DWC3_GCTL_PRTCAPDIR(3) |
         DWC3_GCTL_GBLHIBERNATIONEN)) | DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_DEVICE));
    d->ss_capable = (init_flags & DWC3_INIT_FLAG_SUPERSPEED) ? 1u : 0u;
    d->super_speed = 0u;
    d->ncm_ss_burst = 0u;
    d->mtp_ss_burst = 0u;
    wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~(DWC3_DCFG_SPEED_MASK | DWC3_DCFG_DEVADDR_MASK |
         DWC3_DCFG_LPM_CAP)) | (d->ss_capable ? DWC3_DCFG_SUPERSPEED : DWC3_DCFG_HIGHSPEED));
    if (!d->ss_capable) {
        /* P1-1: HS-only Device mode does not use QMP SuperSpeed SerDes; suspend PIPE3 PHY
         * into P3 low power (bit 17). Never set USB2 GUSB2PHYCFG.SUSPHY or DCFG.LPM_CAP. */
        wr(d, DWC3_GUSB3PIPECTL(0),
           rd(d, DWC3_GUSB3PIPECTL(0)) | DWC3_GUSB3PIPECTL_SUSPHY);
    } else {
        /* USB 2.10 advertisement while in HS/FS fallback so hosts query BOS (0x0F). */
        d->device_descriptor[2] = 0x10u;
    }
    wr(d, DWC3_GEVNTADRLO(0), (uint32_t)dma_device);
    wr(d, DWC3_GEVNTADRHI(0), (uint32_t)(dma_device >> 32));
    wr(d, DWC3_GEVNTSIZ(0), EVENT_BYTES | (1u << 31));
    wr(d, DWC3_GEVNTCOUNT(0), 0);
    wr(d, DWC3_DEVTEN, DWC3_DEVTEN_DISCONNEVTEN | DWC3_DEVTEN_USBRSTEN |
         DWC3_DEVTEN_CONNECTDONEEN | DWC3_DEVTEN_EVNTOVERFLOWEN | DWC3_DEVTEN_ERRTICERREN);
    /* Verify/allocate NCM TX FIFOs 5 (Intr IN EP11) & 6 (Bulk IN EP13) per DWC_usb31/32
     * register layout (TXFDEP=bits[14:0], TXFRAMNUM=bit[15]) without EVER touching FIFOs 0..4. */
    if (d->ncm_enabled) {
        uint32_t hw0 = rd(d, DWC3_GHWPARAMS0);
        uint32_t hw1 = rd(d, DWC3_GHWPARAMS1);
        uint32_t hw6 = rd(d, DWC3_GHWPARAMS6);
        uint32_t hw7 = rd(d, DWC3_GHWPARAMS7);
        uint32_t mdwidth = ((hw0 >> 8) & 0xffu) + (d->dwc32 ? (hw6 & 0x300u) : 0u);
        uint32_t mdbytes = mdwidth >> 3;
        uint32_t spram = (hw1 >> 23) & 1u;
        uint32_t ram_end = spram ? ((hw6 >> 16) & 0xffffu) : (hw7 & 0xffffu);
        uint32_t txf5 = rd(d, DWC3_GTXFIFOSIZ(5));
        uint32_t txf6 = rd(d, DWC3_GTXFIFOSIZ(6));
        uint32_t dep5 = txf_dep(d, txf5), addr5 = txf_addr(txf5), rn5 = txf_ramnum(d, txf5);
        uint32_t dep6 = txf_dep(d, txf6), addr6 = txf_addr(txf6), rn6 = txf_ramnum(d, txf6);
        uint32_t min_intr, min_bulk, min_bulk_ss, base_end = 0u, end5, end6, fi;
        int resized = 0;

        if (mdbytes < 4u || mdbytes > 64u) mdbytes = 8u;
        min_intr = ((64u + mdbytes) / mdbytes) + 2u;
        if (min_intr < 8u) min_intr = 8u;
        min_bulk = ((512u + mdbytes) / mdbytes) + 2u;
        min_bulk_ss = ((1024u + mdbytes) / mdbytes) + 2u;

        d->init_diag.ram_depth = ram_end;
        d->init_diag.mdbytes = mdbytes;
        d->init_diag.spram = spram;
        d->init_diag.txf5_before = txf5;
        d->init_diag.txf6_before = txf6;
        d->init_diag.txf5_after = txf5;
        d->init_diag.txf6_after = txf6;
        d->ncm_txfifo_depth = dep6;

        if (ram_end > 0u) {
            uint32_t req_bulk = d->ss_capable ? min_bulk_ss : min_bulk;
            for (fi = 0u; fi < 5u; fi++) {
                uint32_t f = rd(d, DWC3_GTXFIFOSIZ(fi));
                uint32_t fdep = txf_dep(d, f);
                uint32_t fend = txf_addr(f) + fdep;
                if (fdep > 0u && fend > base_end) base_end = fend;
            }
            if (!(dep5 >= min_intr && addr5 >= base_end && addr5 + dep5 <= ram_end)) {
                if (base_end + min_intr <= ram_end) {
                    uint32_t v5 = (base_end << 16) | rn5 | min_intr;
                    wr(d, DWC3_GTXFIFOSIZ(5), v5);
                    addr5 = base_end; dep5 = min_intr;
                    d->init_diag.txf5_after = v5;
                    resized = 1;
                } else {
                    d->ncm_enabled = 0u;
                    d->ncm_disable_reason = 2u;
                }
            }
            end5 = addr5 + dep5;
            if (end5 < base_end) end5 = base_end;
            if (d->ncm_enabled && !(dep6 >= req_bulk && addr6 >= end5 && addr6 + dep6 <= ram_end)) {
                if (end5 + req_bulk * 2u <= ram_end) {
                    uint32_t target = req_bulk * 2u;
                    uint32_t v6 = (end5 << 16) | rn6 | target;
                    wr(d, DWC3_GTXFIFOSIZ(6), v6);
                    addr6 = end5; dep6 = target;
                    d->ncm_txfifo_depth = target;
                    d->init_diag.txf6_after = v6;
                    resized = 1;
                } else if (end5 + req_bulk <= ram_end) {
                    uint32_t v6 = (end5 << 16) | rn6 | req_bulk;
                    wr(d, DWC3_GTXFIFOSIZ(6), v6);
                    addr6 = end5; dep6 = req_bulk;
                    d->ncm_txfifo_depth = req_bulk;
                    d->init_diag.txf6_after = v6;
                    resized = 1;
                } else if (d->ss_capable && end5 + min_bulk <= ram_end) {
                    /* Safe HS fallback: RAM1 cannot hold 1024B SS FIFO -> drop SS, keep NCM at HS. */
                    uint32_t target = (end5 + min_bulk * 2u <= ram_end) ? (min_bulk * 2u) : min_bulk;
                    uint32_t v6 = (end5 << 16) | rn6 | target;
                    d->ss_capable = 0u;
                    d->device_descriptor[2] = 0x00u;
                    wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~DWC3_DCFG_SPEED_MASK) | DWC3_DCFG_HIGHSPEED);
                    wr(d, DWC3_GUSB3PIPECTL(0),
                       rd(d, DWC3_GUSB3PIPECTL(0)) | DWC3_GUSB3PIPECTL_SUSPHY);
                    wr(d, DWC3_GTXFIFOSIZ(6), v6);
                    addr6 = end5; dep6 = target;
                    d->ncm_txfifo_depth = target;
                    d->init_diag.txf6_after = v6;
                    resized = 1;
                } else {
                    d->ncm_enabled = 0u;
                    d->ncm_disable_reason = 3u;
                }
            }
            if (d->ncm_enabled && d->ss_capable && dep6 >= min_bulk_ss * 2u) {
                d->ncm_ss_burst = 1u;
            }
            /* If FIFO 5 or 6 was relocated/resized, clear any unused higher TX FIFO (7..15)
             * whose stale range overlaps [base_end, end6), preserving TXFRAMNUM. */
            if (d->ncm_enabled && resized) {
                unsigned max_fifo = in_eps < 16u ? in_eps : 16u;
                end6 = addr6 + dep6;
                for (fi = 7u; fi < max_fifo; fi++) {
                    uint32_t f = rd(d, DWC3_GTXFIFOSIZ(fi));
                    uint32_t fdep = txf_dep(d, f);
                    uint32_t faddr = txf_addr(f);
                    if (fdep > 0u && faddr < end6 && (faddr + fdep) > base_end) {
                        wr(d, DWC3_GTXFIFOSIZ(fi), txf_ramnum(d, f));
                    }
                }
            }
        }
    }
    if (!d->ncm_enabled && !d->apple_mode && d->mtp_enabled) {
        d->mtp_enabled = 0u;
        d->mtp_disable_reason = 1u;
    }
    /* Verify/allocate MTP TX FIFOs 7 (Bulk IN EP15) & 8 (Intr IN EP17) per DWC_usb31/32
     * register layout (TXFDEP=bits[14:0], TXFRAMNUM=bit[15]) without EVER touching FIFOs 0..6. */
    if (d->mtp_enabled) {
        uint32_t hw0 = rd(d, DWC3_GHWPARAMS0);
        uint32_t hw1 = rd(d, DWC3_GHWPARAMS1);
        uint32_t hw6 = rd(d, DWC3_GHWPARAMS6);
        uint32_t hw7 = rd(d, DWC3_GHWPARAMS7);
        uint32_t mdwidth = ((hw0 >> 8) & 0xffu) + (d->dwc32 ? (hw6 & 0x300u) : 0u);
        uint32_t mdbytes = mdwidth >> 3;
        uint32_t spram = (hw1 >> 23) & 1u;
        uint32_t ram_end = spram ? ((hw6 >> 16) & 0xffffu) : (hw7 & 0xffffu);
        uint32_t txf7 = rd(d, DWC3_GTXFIFOSIZ(7));
        uint32_t txf8 = rd(d, DWC3_GTXFIFOSIZ(8));
        uint32_t dep7 = txf_dep(d, txf7), addr7 = txf_addr(txf7), rn7 = txf_ramnum(d, txf7);
        uint32_t dep8 = txf_dep(d, txf8), addr8 = txf_addr(txf8), rn8 = txf_ramnum(d, txf8);
        uint32_t min_bulk, min_bulk_ss, min_intr, base_end = 0u, end7, end8, fi;
        int resized = 0;

        if (mdbytes < 4u || mdbytes > 64u) mdbytes = 8u;
        min_bulk = ((512u + mdbytes) / mdbytes) + 2u;
        min_bulk_ss = ((1024u + mdbytes) / mdbytes) + 2u;
        min_intr = ((USB_MTP_INTR_MAX_PACKET + mdbytes) / mdbytes) + 2u;
        if (min_intr < 8u) min_intr = 8u;

        d->init_diag.txf7_before = txf7;
        d->init_diag.txf8_before = txf8;
        d->init_diag.txf7_after = txf7;
        d->init_diag.txf8_after = txf8;
        d->mtp_txfifo_depth = dep7;

        if (ram_end > 0u) {
            uint32_t req_bulk = d->ss_capable ? min_bulk_ss : min_bulk;
            for (fi = 0u; fi < 7u; fi++) {
                uint32_t f = rd(d, DWC3_GTXFIFOSIZ(fi));
                uint32_t fdep = txf_dep(d, f);
                uint32_t fend = txf_addr(f) + fdep;
                if (fdep > 0u && fend > base_end) base_end = fend;
            }
            if (!(dep7 >= req_bulk && addr7 >= base_end && addr7 + dep7 <= ram_end)) {
                if (base_end + req_bulk * 2u + min_intr <= ram_end) {
                    uint32_t target = req_bulk * 2u;
                    uint32_t v7 = (base_end << 16) | rn7 | target;
                    wr(d, DWC3_GTXFIFOSIZ(7), v7);
                    addr7 = base_end; dep7 = target;
                    d->mtp_txfifo_depth = target;
                    d->init_diag.txf7_after = v7;
                    resized = 1;
                } else if (base_end + req_bulk + min_intr <= ram_end) {
                    uint32_t v7 = (base_end << 16) | rn7 | req_bulk;
                    wr(d, DWC3_GTXFIFOSIZ(7), v7);
                    addr7 = base_end; dep7 = req_bulk;
                    d->mtp_txfifo_depth = req_bulk;
                    d->init_diag.txf7_after = v7;
                    resized = 1;
                } else if (d->ss_capable && base_end + min_bulk + min_intr <= ram_end) {
                    /* Safe HS fallback: drop SS to keep 4-function MTP active at HS. */
                    uint32_t target = (base_end + min_bulk * 2u + min_intr <= ram_end) ?
                                      (min_bulk * 2u) : min_bulk;
                    uint32_t v7 = (base_end << 16) | rn7 | target;
                    d->ss_capable = 0u;
                    d->ncm_ss_burst = 0u;
                    d->device_descriptor[2] = 0x00u;
                    wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~DWC3_DCFG_SPEED_MASK) | DWC3_DCFG_HIGHSPEED);
                    wr(d, DWC3_GUSB3PIPECTL(0),
                       rd(d, DWC3_GUSB3PIPECTL(0)) | DWC3_GUSB3PIPECTL_SUSPHY);
                    wr(d, DWC3_GTXFIFOSIZ(7), v7);
                    addr7 = base_end; dep7 = target;
                    d->mtp_txfifo_depth = target;
                    d->init_diag.txf7_after = v7;
                    resized = 1;
                } else {
                    d->mtp_enabled = 0u;
                    d->mtp_disable_reason = 2u;
                }
            }
            if (d->mtp_enabled && d->ss_capable && dep7 >= min_bulk_ss * 2u) {
                d->mtp_ss_burst = 1u;
            }
            end7 = addr7 + dep7;
            if (end7 < base_end) end7 = base_end;
            if (d->mtp_enabled && !(dep8 >= min_intr && addr8 >= end7 && addr8 + dep8 <= ram_end)) {
                if (end7 + min_intr <= ram_end) {
                    uint32_t v8 = (end7 << 16) | rn8 | min_intr;
                    wr(d, DWC3_GTXFIFOSIZ(8), v8);
                    addr8 = end7; dep8 = min_intr;
                    d->init_diag.txf8_after = v8;
                    resized = 1;
                } else {
                    d->mtp_enabled = 0u;
                    d->mtp_disable_reason = 3u;
                }
            }
            if (d->mtp_enabled && resized) {
                unsigned max_fifo = in_eps < 16u ? in_eps : 16u;
                end8 = addr8 + dep8;
                for (fi = 9u; fi < max_fifo; fi++) {
                    uint32_t f = rd(d, DWC3_GTXFIFOSIZ(fi));
                    uint32_t fdep = txf_dep(d, f);
                    uint32_t faddr = txf_addr(f);
                    if (fdep > 0u && faddr < end8 && (faddr + fdep) > base_end) {
                        wr(d, DWC3_GTXFIFOSIZ(fi), txf_ramnum(d, f));
                    }
                }
            }
        }
    }
    if (ep_command(d, 0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0)) goto fail;
    /* Configure core COM6 + COM7 endpoints (EP0..EP9) first so NCM/MTP can never break them. */
    for (ep = 0; ep < EP_NCM_NOTIFY; ep++) {
        if (ep_unused(d, ep)) continue;
        unsigned type = ep < 2 ? DWC3_DEPCMD_TYPE_CONTROL :
                        (ep == EP_NOTIFY || ep == EP_DATA_NOTIFY) ? DWC3_DEPCMD_TYPE_INTR :
                        DWC3_DEPCMD_TYPE_BULK;
        unsigned mps = ep < 2 ? 64 :
                       (ep == EP_NOTIFY || ep == EP_DATA_NOTIFY) ? 16 : 512;
        if (configure_ep(d, ep, type, mps, 0)) goto fail;
    }
    if (d->ncm_enabled) {
        if (configure_ep(d, EP_NCM_NOTIFY, DWC3_DEPCMD_TYPE_INTR, 64, 0) ||
            configure_ep(d, EP_NCM_OUT, DWC3_DEPCMD_TYPE_BULK, 512, 0) ||
            configure_ep(d, EP_NCM_IN, DWC3_DEPCMD_TYPE_BULK, 512, 0)) {
            d->ncm_enabled = 0u;
            d->ncm_disable_reason = 4u;
            if (d->mtp_enabled) {
                d->mtp_enabled = 0u;
                d->mtp_disable_reason = 1u;
            }
        }
    }
    if (d->mtp_enabled) {
        if (configure_ep(d, EP_MTP_OUT, DWC3_DEPCMD_TYPE_BULK, 512, 0) ||
            configure_ep(d, EP_MTP_IN, DWC3_DEPCMD_TYPE_BULK, 512, 0) ||
            configure_ep(d, EP_MTP_INTR, DWC3_DEPCMD_TYPE_INTR, USB_MTP_INTR_MAX_PACKET, 0)) {
            d->mtp_enabled = 0u;
            d->mtp_disable_reason = 4u;
        }
    }
    d->init_diag.ncm_enabled = d->ncm_enabled;
    d->init_diag.ncm_disable_reason = d->ncm_disable_reason;
    d->init_diag.mtp_enabled = d->mtp_enabled;
    d->init_diag.mtp_disable_reason = d->mtp_disable_reason;
    if (d->ss_capable) build_ss_config(d);
    wr(d, DWC3_DALEPENA, 3);
    d->initialized = 1;
    return 0;
fail:
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0); return -4;
}
void dwc3_get_init_diag(const struct dwc3 *d, struct dwc3_init_diag *out)
{
    if (!out) return;
    zero(out, sizeof(*out));
    if (!d) return;
    copy(out, &d->init_diag, sizeof(*out));
}
int dwc3_start(struct dwc3 *d)
{
    if (!d || !d->initialized || d->failed) return -1;
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) | DWC3_DCTL_RUN_STOP);
    d->running = 1; return 0;
}
int dwc3_poll(struct dwc3 *d, unsigned budget)
{
    uint32_t bytes, event;
    unsigned done = 0;
    int ret = 0;
    if (!d || !d->running || d->failed) return -1;
    if (budget > 256) budget = 256;
    bytes = rd(d, DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK;
    if (bytes > EVENT_BYTES) { d->failed = -7; return -7; }
    while (bytes >= 4 && done < budget) {
        uint8_t *p = d->dma_cpu + d->event_offset;
        sync(d, p, 4, DWC3_FROM_DEVICE);
        event = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                ((uint32_t)p[3] << 24);
        d->event_offset = (d->event_offset + 4) % EVENT_BYTES;
        ret = handle_event(d, event);
        d->events++; d->last_event = event;
        wr(d, DWC3_GEVNTCOUNT(0), 4);
        done++; bytes -= 4;
        if (ret) { d->failed = ret; return ret; }
    }
    ret = pump(d);
    if (ret) { d->failed = ret; return ret; }
    return (int)done;
}
size_t dwc3_queue(struct dwc3 *d, const void *bytes, size_t count)
{
    const uint8_t *p = bytes;
    size_t avail, n, first;
    if (!d || !d->initialized || !bytes) return 0;
    avail = TX_BYTES - d->tx_used;
    n = count < avail ? count : avail;
    if (n) {
        first = TX_BYTES - d->tx_head;
        if (first > n) first = n;
        copy(d->tx + d->tx_head, p, first);
        if (n > first) copy(d->tx, p + first, n - first);
        d->tx_head = (d->tx_head + (uint32_t)n) & TX_MASK;
        d->tx_used += (uint32_t)n;
    }
    d->dropped += count - n;
    return n;
}
size_t dwc3_read(struct dwc3 *d, void *bytes, size_t count)
{
    uint8_t *to = bytes;
    size_t n, i;
    if (!d || !bytes || !count) return 0;
    n = count < d->rx_used ? count : d->rx_used;
    for (i = 0; i < n; i++) {
        to[i] = d->rx[d->rx_tail];
        d->rx_tail = (d->rx_tail + 1u) % DWC3_RX_BYTES;
    }
    d->rx_used -= (uint32_t)n;
    return n;
}
int dwc3_data_ready(const struct dwc3 *d)
{
    return d && d->running && !d->failed && d->configured && d->data_dtr;
}
size_t dwc3_data_write(struct dwc3 *d, const void *bytes, size_t count)
{
    const uint8_t *p = bytes;
    size_t avail, n, first;
    if (!d || !d->initialized || !bytes || !count ||
        d->data_tx_err_streak >= DWC3_DATA_ERR_STREAK_MAX ||
        d->data_tx_used >= DWC3_DATA_TX_BYTES) return 0;
    avail = DWC3_DATA_TX_BYTES - d->data_tx_used;
    n = count < avail ? count : avail;
    first = DWC3_DATA_TX_BYTES - d->data_tx_head;
    if (first > n) first = n;
    if (first) copy(d->data_tx + d->data_tx_head, p, first);
    if (n > first) copy(d->data_tx, p + first, n - first);
    d->data_tx_head = (d->data_tx_head + (uint32_t)n) & DATA_TX_MASK;
    d->data_tx_used += (uint32_t)n;
    return n;
}
size_t dwc3_data_read(struct dwc3 *d, void *bytes, size_t count)
{
    uint8_t *to = bytes;
    size_t n, first;
    if (!d || !bytes || !count) return 0;
    n = count < d->data_rx_used ? count : d->data_rx_used;
    first = DWC3_DATA_RX_BYTES - d->data_rx_tail;
    if (first > n) first = n;
    if (first) copy(to, d->data_rx + d->data_rx_tail, first);
    if (n > first) copy(to + first, d->data_rx, n - first);
    d->data_rx_tail = (d->data_rx_tail + (uint32_t)n) & DATA_RX_MASK;
    d->data_rx_used -= (uint32_t)n;
    return n;
}
size_t dwc3_data_rx_pending(const struct dwc3 *d) { return d ? d->data_rx_used : 0; }
size_t dwc3_data_tx_pending(const struct dwc3 *d) { return d ? d->data_tx_used : 0; }
size_t dwc3_data_tx_free(const struct dwc3 *d)
{
    if (!d || !d->initialized || d->data_tx_err_streak >= DWC3_DATA_ERR_STREAK_MAX) return 0u;
    return DWC3_DATA_TX_BYTES - d->data_tx_used;
}
uint32_t dwc3_data_rx_generation(const struct dwc3 *d) { return d ? d->data_rx_generation : 0; }
int dwc3_data_tx_can_submit(const struct dwc3 *d)
{
    return dwc3_data_ready(d) && !d->active[EP_DATA_IN] &&
           d->data_tx_err_streak < DWC3_DATA_ERR_STREAK_MAX &&
           (d->data_tx_used > 0u || d->data_zlp_pending != 0u);
}
void dwc3_data_get_stats(const struct dwc3 *d, struct dwc3_data_stats *out)
{
    if (!out) return;
    zero(out, sizeof(*out));
    if (!d || !d->initialized) return;
    out->ready = dwc3_data_ready(d) ? 1u : 0u;
    out->generation = d->data_rx_generation;
    out->max_packet = d->packet_size ? d->packet_size : 512u;
    out->tx_trb_max = d->super_speed ? DATA_EP_BYTES : DATA_IN_HS_BYTES;
    out->ep_in_active = d->active[EP_DATA_IN];
    out->ep_out_active = d->active[EP_DATA_OUT];
    out->zlp_pending = d->data_zlp_pending;
    out->rx_pending = d->data_rx_used;
    out->tx_pending = d->data_tx_used;
    out->tx_free = (d->data_tx_err_streak >= DWC3_DATA_ERR_STREAK_MAX) ?
                   0u : (DWC3_DATA_TX_BYTES - d->data_tx_used);
    out->rx_bytes = d->data_rx_bytes;
    out->tx_bytes = d->data_tx_bytes;
    out->tx_chunks = d->data_tx_chunks;
    out->tx_zlp = d->data_tx_zlp;
    out->tx_errors = d->data_tx_errors;
    out->rx_errors = d->data_rx_errors;
    out->rx_overflow = d->data_rx_overflow;
}

int dwc3_ncm_enabled(const struct dwc3 *d) { return d && d->initialized && d->ncm_enabled; }
int dwc3_ncm_configured(const struct dwc3 *d)
{
    return d && d->running && !d->failed && d->configured && d->ncm_enabled;
}
int dwc3_ncm_link_up(const struct dwc3 *d)
{
    return dwc3_ncm_configured(d) && d->ncm_alt == 1u;
}
uint8_t dwc3_ncm_alt(const struct dwc3 *d) { return d ? d->ncm_alt : 0u; }
uint32_t dwc3_ncm_speed_bps(const struct dwc3 *d)
{
    if (!dwc3_ncm_link_up(d)) return 0u;
    return current_ncm_speed_bps(d);
}
uint32_t dwc3_ncm_generation(const struct dwc3 *d) { return d ? d->ncm_generation : 0u; }
uint32_t dwc3_ncm_ntb_in_max(const struct dwc3 *d) { return d ? d->ncm_ntb_in_size : 0u; }
uint32_t dwc3_ncm_ntb_in_max_dgrams(const struct dwc3 *d)
{
    if (!d || d->ncm_ntb_in_max_dgrams == 0u || d->ncm_ntb_in_max_dgrams > USB_NCM_MAX_DATAGRAMS) {
        return USB_NCM_MAX_DATAGRAMS;
    }
    return d->ncm_ntb_in_max_dgrams;
}
void dwc3_ncm_refresh_link(struct dwc3 *d)
{
    if (!dwc3_ncm_link_up(d)) return;
    if (!d->active[EP_NCM_NOTIFY] && d->ncm_notify_stage == 0u) {
        d->ncm_notify_stage = 1u;
    }
}
int dwc3_ncm_rx_ready(const struct dwc3 *d)
{
    return dwc3_ncm_link_up(d) && d->ncm_rx_pending && d->ncm_rx_len > 0u;
}
const uint8_t *dwc3_ncm_rx_peek(const struct dwc3 *d, uint32_t *len_out)
{
    if (len_out) *len_out = 0u;
    if (!dwc3_ncm_rx_ready(d)) return 0;
    if (len_out) *len_out = d->ncm_rx_len;
    return d->dma_cpu + NCM_OUT_OFFSET;
}
void dwc3_ncm_rx_consume(struct dwc3 *d)
{
    if (!d || !d->initialized) return;
    d->ncm_rx_pending = 0u;
    d->ncm_rx_len = 0u;
}
int dwc3_ncm_tx_can_submit(const struct dwc3 *d)
{
    return dwc3_ncm_link_up(d) && d->control_state == CTRL_SETUP &&
           !d->active[EP_NCM_IN] && !d->ncm_zlp_pending;
}
uint8_t *dwc3_ncm_tx_buffer(struct dwc3 *d, uint32_t *cap_out)
{
    uint32_t cap;
    if (cap_out) *cap_out = 0u;
    if (!dwc3_ncm_tx_can_submit(d)) return 0;
    cap = d->ncm_ntb_in_size;
    if (cap > NCM_EP_BYTES) cap = NCM_EP_BYTES;
    if (cap < USB_NCM_NTB_MIN_SIZE) return 0;
    if (cap_out) *cap_out = cap;
    return d->dma_cpu + NCM_IN_OFFSET;
}
int dwc3_ncm_tx_commit(struct dwc3 *d, uint32_t ntb_bytes)
{
    uint32_t cap;
    if (!dwc3_ncm_tx_can_submit(d)) return -1;
    cap = d->ncm_ntb_in_size;
    if (cap > NCM_EP_BYTES) cap = NCM_EP_BYTES;
    if (ntb_bytes == 0u || ntb_bytes > cap) return -2;
    if (transfer(d, EP_NCM_IN, DWC3_TRBCTL_NORMAL, ntb_bytes)) {
        d->ncm_tx_errors++;
        return -4;
    }
    d->ncm_in_length = ntb_bytes;
    return 0;
}
void dwc3_ncm_get_stats(const struct dwc3 *d, struct dwc3_ncm_stats *out)
{
    if (!out) return;
    zero(out, sizeof(*out));
    if (!d || !d->initialized) return;
    out->enabled = d->ncm_enabled;
    out->link_up = dwc3_ncm_link_up(d) ? 1u : 0u;
    out->alt_setting = d->ncm_alt;
    out->speed_bps = dwc3_ncm_speed_bps(d);
    out->ntb_in_max = d->ncm_ntb_in_size;
    out->pkt_filter = d->ncm_pkt_filter;
    out->generation = d->ncm_generation;
    out->txfifo_depth_words = d->ncm_txfifo_depth;
    out->disable_reason = d->ncm_disable_reason;
    out->setup_reqs = d->ncm_setup_reqs;
    out->stalls = d->ncm_stalls;
    out->last_setup_req = d->ncm_last_setup_req;
    out->notif_stage = d->ncm_notify_stage;
    out->ep11_active = d->active[EP_NCM_NOTIFY];
    out->notif_tx = d->ncm_notif_tx;
    out->rx_ntbs = d->ncm_rx_ntbs;
    out->rx_bytes = d->ncm_rx_bytes;
    out->tx_ntbs = d->ncm_tx_ntbs;
    out->tx_bytes = d->ncm_tx_bytes;
    out->tx_errors = d->ncm_tx_errors;
    out->rx_errors = d->ncm_rx_errors;
}

int dwc3_mtp_enabled(const struct dwc3 *d) { return d && d->initialized && d->mtp_enabled; }
int dwc3_mtp_active(const struct dwc3 *d)
{
    return d && d->running && !d->failed && d->configured && d->mtp_enabled;
}
uint32_t dwc3_mtp_max_packet(const struct dwc3 *d)
{
    if (!d || !d->initialized) return 512u;
    return d->packet_size ? d->packet_size : 512u;
}
uint32_t dwc3_mtp_generation(const struct dwc3 *d) { return d ? d->mtp_generation : 0u; }
uint32_t dwc3_mtp_cancel_seq(const struct dwc3 *d) { return d ? d->mtp_cancel_seq : 0u; }
uint32_t dwc3_mtp_cancel_txid(const struct dwc3 *d) { return d ? d->mtp_cancel_txid : 0u; }
int dwc3_mtp_rx_ready(const struct dwc3 *d)
{
    return dwc3_mtp_active(d) && d->mtp_rx_pending && d->mtp_rx_len > 0u;
}
const uint8_t *dwc3_mtp_rx_peek(const struct dwc3 *d, uint32_t *len_out)
{
    if (len_out) *len_out = 0u;
    if (!dwc3_mtp_rx_ready(d)) return 0;
    if (len_out) *len_out = d->mtp_rx_len;
    return d->dma_cpu + MTP_OUT_OFFSET;
}
void dwc3_mtp_rx_consume(struct dwc3 *d)
{
    if (!d || !d->initialized) return;
    d->mtp_rx_pending = 0u;
    d->mtp_rx_len = 0u;
}
int dwc3_mtp_tx_can_submit(const struct dwc3 *d)
{
    return dwc3_mtp_active(d) && d->control_state == CTRL_SETUP &&
           !d->active[EP_MTP_IN] && !d->mtp_zlp_pending;
}
int dwc3_mtp_tx_idle(const struct dwc3 *d)
{
    if (!d || !d->initialized) return 1;
    return !d->active[EP_MTP_IN] && !d->mtp_zlp_pending;
}
uint8_t *dwc3_mtp_tx_buffer(struct dwc3 *d, uint32_t *cap_out)
{
    if (cap_out) *cap_out = 0u;
    if (!dwc3_mtp_tx_can_submit(d)) return 0;
    if (cap_out) *cap_out = MTP_EP_BYTES;
    return d->dma_cpu + MTP_IN_OFFSET;
}
int dwc3_mtp_tx_commit(struct dwc3 *d, uint32_t bytes)
{
    if (!dwc3_mtp_tx_can_submit(d)) return -1;
    if (bytes == 0u || bytes > MTP_EP_BYTES) return -2;
    if (transfer(d, EP_MTP_IN, DWC3_TRBCTL_NORMAL, bytes)) {
        d->mtp_drops++;
        return -4;
    }
    d->mtp_in_length = bytes;
    return 0;
}
int dwc3_mtp_tx_queue_zlp(struct dwc3 *d)
{
    if (!dwc3_mtp_active(d)) return -1;
    if (!d->active[EP_MTP_IN] && d->control_state == CTRL_SETUP) {
        if (transfer(d, EP_MTP_IN, DWC3_TRBCTL_NORMAL, 0u)) {
            d->mtp_drops++;
            return -4;
        }
        d->mtp_in_length = 0u;
        d->mtp_zlp_pending = 0u;
        return 0;
    }
    d->mtp_zlp_pending = 1u;
    return 0;
}
int dwc3_mtp_intr_send(struct dwc3 *d, const void *bytes, uint32_t len)
{
    if (!dwc3_mtp_active(d) || !bytes || len == 0u || len > USB_MTP_INTR_MAX_PACKET) return -1;
    if (d->active[EP_MTP_INTR] || d->mtp_intr_pending) return -2;
    copy(buffer(d, EP_MTP_INTR), bytes, len);
    d->mtp_intr_len = (uint16_t)len;
    if (d->control_state != CTRL_SETUP) {
        /* Defer STARTTRANSFER to pump() once EP0 returns to CTRL_SETUP (zero race). */
        d->mtp_intr_pending = 1u;
        return 0;
    }
    if (transfer(d, EP_MTP_INTR, DWC3_TRBCTL_NORMAL, len)) {
        d->mtp_drops++;
        d->mtp_intr_len = 0u;
        return -4;
    }
    return 0;
}
void dwc3_mtp_set_status_code(struct dwc3 *d, uint16_t status_code)
{
    if (!d || !d->initialized) return;
    d->mtp_status_code = status_code ? status_code : USB_MTP_DEV_STATUS_OK;
}
void dwc3_mtp_get_stats(const struct dwc3 *d, struct dwc3_mtp_stats *out)
{
    if (!out) return;
    zero(out, sizeof(*out));
    if (!d || !d->initialized) return;
    out->enabled = d->mtp_enabled;
    out->active = dwc3_mtp_active(d) ? 1u : 0u;
    out->max_packet = dwc3_mtp_max_packet(d);
    out->generation = d->mtp_generation;
    out->cancel_seq = d->mtp_cancel_seq;
    out->cancel_txid = d->mtp_cancel_txid;
    out->txfifo_depth_words = d->mtp_txfifo_depth;
    out->rx_bytes = d->mtp_rx_bytes;
    out->tx_bytes = d->mtp_tx_bytes;
    out->resets = d->mtp_resets;
    out->drops = d->mtp_drops;
}

int dwc3_apple_mode(const struct dwc3 *d) { return d && d->initialized && d->apple_mode; }
int dwc3_mux_enabled(const struct dwc3 *d) { return d && d->initialized && d->apple_mode && d->mux_enabled; }
int dwc3_mux_active(const struct dwc3 *d)
{
    return d && d->running && !d->failed && d->configured && d->apple_mode && d->mux_enabled;
}
uint32_t dwc3_mux_max_packet(const struct dwc3 *d)
{
    if (!d || !d->initialized) return 512u;
    return d->packet_size ? d->packet_size : 512u;
}
uint32_t dwc3_mux_generation(const struct dwc3 *d) { return d ? d->mux_generation : 0u; }
int dwc3_mux_rx_ready(const struct dwc3 *d)
{
    return dwc3_mux_active(d) && d->mux_rx_pending && d->mux_rx_len > 0u;
}
const uint8_t *dwc3_mux_rx_peek(const struct dwc3 *d, uint32_t *len_out)
{
    if (len_out) *len_out = 0u;
    if (!dwc3_mux_rx_ready(d)) return 0;
    if (len_out) *len_out = d->mux_rx_len;
    return d->dma_cpu + DATA_OUT_OFFSET;
}
void dwc3_mux_rx_consume(struct dwc3 *d)
{
    if (!d || !d->initialized) return;
    d->mux_rx_pending = 0u;
    d->mux_rx_len = 0u;
}
int dwc3_mux_tx_can_submit(const struct dwc3 *d)
{
    return dwc3_mux_active(d) && d->control_state == CTRL_SETUP &&
           !d->active[EP_MUX_IN] && !d->mux_zlp_pending;
}
int dwc3_mux_tx_idle(const struct dwc3 *d)
{
    if (!d || !d->initialized) return 1;
    return !d->active[EP_MUX_IN] && !d->mux_zlp_pending;
}
uint8_t *dwc3_mux_tx_buffer(struct dwc3 *d, uint32_t *cap_out)
{
    if (cap_out) *cap_out = 0u;
    if (!dwc3_mux_tx_can_submit(d)) return 0;
    if (cap_out) *cap_out = DATA_EP_BYTES;
    return d->dma_cpu + DATA_IN_OFFSET;
}
int dwc3_mux_tx_commit(struct dwc3 *d, uint32_t bytes)
{
    if (!dwc3_mux_tx_can_submit(d)) return -1;
    if (bytes == 0u || bytes > DATA_EP_BYTES) return -2;
    if (transfer(d, EP_MUX_IN, DWC3_TRBCTL_NORMAL, bytes)) {
        d->mux_drops++;
        return -4;
    }
    d->mux_in_length = bytes;
    return 0;
}
int dwc3_mux_tx_queue_zlp(struct dwc3 *d)
{
    if (!dwc3_mux_active(d)) return -1;
    if (!d->active[EP_MUX_IN] && d->control_state == CTRL_SETUP) {
        if (transfer(d, EP_MUX_IN, DWC3_TRBCTL_NORMAL, 0u)) {
            d->mux_drops++;
            return -4;
        }
        d->mux_in_length = 0u;
        d->mux_zlp_pending = 0u;
        return 0;
    }
    d->mux_zlp_pending = 1u;
    return 0;
}
void dwc3_mux_get_stats(const struct dwc3 *d, struct dwc3_mux_stats *out)
{
    if (!out) return;
    zero(out, sizeof(*out));
    if (!d || !d->initialized) return;
    out->apple_mode = d->apple_mode;
    out->enabled = (d->apple_mode && d->mux_enabled) ? 1u : 0u;
    out->active = dwc3_mux_active(d) ? 1u : 0u;
    out->max_packet = dwc3_mux_max_packet(d);
    out->generation = d->mux_generation;
    out->rx_bytes = d->mux_rx_bytes;
    out->tx_bytes = d->mux_tx_bytes;
    out->resets = d->mux_resets;
    out->drops = d->mux_drops;
}

int dwc3_ready(const struct dwc3 *d) { return d && d->running && !d->failed && d->configured && d->dtr; }
size_t dwc3_queued(const struct dwc3 *d) { return d ? d->tx_used : 0; }
uint64_t dwc3_dropped(const struct dwc3 *d) { return d ? d->dropped : 0; }
size_t dwc3_rx_pending(const struct dwc3 *d) { return d ? d->rx_used : 0; }
uint64_t dwc3_rx_overflow(const struct dwc3 *d) { return d ? d->rx_overflow : 0; }
uint32_t dwc3_rx_generation(const struct dwc3 *d) { return d ? d->rx_generation : 0; }
void dwc3_snapshot(struct dwc3 *d, struct dwc3_snapshot *s)
{
    unsigned ep;
    if (!d || !s) return;
    zero(s, sizeof(*s));
    s->events = d->events; s->commands = d->commands; s->last_event = d->last_event;
    s->event_offset = d->event_offset; s->failed = d->failed;
    s->snpsid = rd(d, DWC3_GSNPSID); s->gctl = rd(d, DWC3_GCTL);
    s->dcfg = rd(d, DWC3_DCFG); s->dctl = rd(d, DWC3_DCTL); s->dsts = rd(d, DWC3_DSTS);
    s->event_count = rd(d, DWC3_GEVNTCOUNT(0)); s->enabled_endpoints = rd(d, DWC3_DALEPENA);
    s->configured = d->configured; s->dtr = d->dtr; s->queued = d->tx_used;
    s->rx_pending = d->rx_used; s->rx_generation = d->rx_generation;
    s->rx_overflow = d->rx_overflow;
    for (ep = 0; ep < EP_COUNT; ep++) if (d->active[ep]) s->active_endpoints |= 1u << ep;
}
void dwc3_irq_set_mask(struct dwc3 *d, int mask)
{
    if (!d || !d->initialized) return;
    wr(d, DWC3_GEVNTSIZ(0), EVENT_BYTES | (mask ? (1u << 31) : 0u));
}
uint32_t dwc3_event_pending_bytes(struct dwc3 *d)
{
    if (!d || !d->running || d->failed) return 0u;
    return rd(d, DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK;
}
int dwc3_stop(struct dwc3 *d)
{
    unsigned ep;
    if (!d || !d->initialized) return -1;
    d->dtr = d->data_dtr = d->configured = 0;
    rx_reset(d);
    data_rings_reset(d);
    ncm_state_reset(d);
    mtp_state_reset(d);
    mux_state_reset(d);
    wr(d, DWC3_GEVNTSIZ(0), EVENT_BYTES | (1u << 31));
    for (ep = 0; ep < EP_COUNT; ep++) {
        if (ep_unused(d, ep)) continue;
        if (ep < 2 && d->control_state != CTRL_IN_ACTIVE && d->control_state != CTRL_OUT_ACTIVE)
            continue;
        if (end_transfer(d, ep)) {
            if (ep >= EP_NCM_NOTIFY || d->apple_mode) {
                d->active[ep] = 0;
                continue;
            }
            return -4;
        }
    }
    wr(d, DWC3_GUSB3PIPECTL(0),
       rd(d, DWC3_GUSB3PIPECTL(0)) & ~DWC3_GUSB3PIPECTL_SUSPHY);
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0);
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP);
    if (wait_mask(d, DWC3_DSTS, DWC3_DSTS_DEVCTRLHLT, DWC3_DSTS_DEVCTRLHLT)) return -3;
    d->super_speed = 0u;
    d->running = 0; return 0;
}

int dwc3_superspeed_capable(const struct dwc3 *d)
{
    return d && d->initialized && d->ss_capable;
}

int dwc3_superspeed_active(const struct dwc3 *d)
{
    return d && d->initialized && d->running && !d->failed && d->super_speed != 0u;
}

uint32_t dwc3_link_speed_mbps(const struct dwc3 *d)
{
    if (!d || !d->initialized || !d->running || d->failed) return 0u;
    if (d->super_speed >= 2u) return 10000u;
    if (d->super_speed == 1u) return 5000u;
    return d->full_speed ? 12u : 480u;
}

int dwc3_set_superspeed_mode(struct dwc3 *d, int enable)
{
    uint8_t want = enable ? 1u : 0u;
    uint8_t was_running;
    uint32_t mdbytes, min_bulk_ss;
    if (!d || !d->initialized || d->failed) return -1;
    if (d->apple_mode && want) return -2;
    if (d->ss_capable == want) return 0;
    mdbytes = d->init_diag.mdbytes;
    if (mdbytes < 4u || mdbytes > 64u) mdbytes = 8u;
    min_bulk_ss = ((1024u + mdbytes) / mdbytes) + 2u;
    if (want && d->init_diag.ram_depth > 0u) {
        if ((d->ncm_enabled && d->ncm_txfifo_depth < min_bulk_ss) ||
            (d->mtp_enabled && d->mtp_txfifo_depth < min_bulk_ss)) {
            return -2; /* Fail-closed: TX FIFO too small for 1024B SS; keep running HS intact. */
        }
    }
    was_running = d->running;
    if (was_running) {
        int rc = dwc3_stop(d);
        if (rc != 0) return rc;
    }
    if (d->active[0]) { (void)end_transfer(d, 0); d->active[0] = 0; }
    if (d->active[1]) { (void)end_transfer(d, 1); d->active[1] = 0; }
    d->control_state = CTRL_SETUP;
    d->ss_capable = want;
    d->super_speed = 0u;
    d->ncm_ss_burst = (want && d->ncm_enabled && d->init_diag.ram_depth > 0u &&
                       d->ncm_txfifo_depth >= min_bulk_ss * 2u) ? 1u : 0u;
    d->mtp_ss_burst = (want && d->mtp_enabled && d->init_diag.ram_depth > 0u &&
                       d->mtp_txfifo_depth >= min_bulk_ss * 2u) ? 1u : 0u;
    d->device_descriptor[2] = want ? 0x10u : 0x00u;
    d->device_descriptor[3] = 0x02u;
    d->device_descriptor[7] = 64u;
    if (want) build_ss_config(d);
    /* Always keep USB2 LPM_CAP cleared; toggle only DCFG speed & QMP PIPE3 SUSPHY. */
    wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~(DWC3_DCFG_SPEED_MASK | DWC3_DCFG_DEVADDR_MASK |
         DWC3_DCFG_LPM_CAP)) | (want ? DWC3_DCFG_SUPERSPEED : DWC3_DCFG_HIGHSPEED));
    if (want) {
        wr(d, DWC3_GUSB3PIPECTL(0),
           rd(d, DWC3_GUSB3PIPECTL(0)) & ~DWC3_GUSB3PIPECTL_SUSPHY);
    } else {
        wr(d, DWC3_GUSB3PIPECTL(0),
           rd(d, DWC3_GUSB3PIPECTL(0)) | DWC3_GUSB3PIPECTL_SUSPHY);
    }
    wr(d, DWC3_DALEPENA, 3u);
    wr(d, DWC3_DEVTEN, DWC3_DEVTEN_DISCONNEVTEN | DWC3_DEVTEN_USBRSTEN |
         DWC3_DEVTEN_CONNECTDONEEN | DWC3_DEVTEN_EVNTOVERFLOWEN | DWC3_DEVTEN_ERRTICERREN);
    if (was_running) {
        return dwc3_start(d);
    }
    return 0;
}
