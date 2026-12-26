/* SPDX-License-Identifier: MIT */
#ifndef DWC3_H
#define DWC3_H
#include <stddef.h>
#include <stdint.h>

/* One caller-owned, contiguous device-DMA mapping. Never assume DMA == PA. */
#define DWC3_DMA_BYTES 262144u
#define DWC3_DMA_ALIGNMENT 4096u
#define DWC3_CONTEXT_ALIGNMENT 8u
#define DWC3_CONTEXT_BYTES 557056u
#define DWC3_TX_BYTES 16384u
#define DWC3_RX_BYTES 512u
#define DWC3_DATA_RX_BYTES 262144u
#define DWC3_DATA_TX_BYTES 262144u

struct dwc3_identity {
    uint16_t vid, pid;
    const char *manufacturer, *product, *serial;
};

enum dwc3_sync_direction {
    DWC3_TO_DEVICE,
    DWC3_FROM_DEVICE
};

enum dwc3_trace {
    DWC3_TRACE_ID = 1,
    DWC3_TRACE_TIMEOUT,
    DWC3_TRACE_COMMAND,
    DWC3_TRACE_DEVICE_EVENT,
    DWC3_TRACE_SETUP,
    DWC3_TRACE_UNSUPPORTED,
    DWC3_TRACE_BAD_EVENT,
    DWC3_TRACE_READY
};

struct dwc3_platform {
    void *cookie;
    uint32_t (*read32)(void *cookie, uint32_t offset);
    void (*write32)(void *cookie, uint32_t offset, uint32_t value);
    void (*delay_us)(void *cookie, uint32_t usec);
    void (*dma_sync)(void *cookie, void *cpu, size_t bytes,
                     enum dwc3_sync_direction direction);
    void (*barrier)(void *cookie);
    void (*trace)(void *cookie, enum dwc3_trace event, uint32_t a, uint32_t b);
};

struct dwc3;
#define DWC3_INIT_FLAG_NO_NCM     (1u << 0)
#define DWC3_INIT_FLAG_NO_MTP     (1u << 1)
#define DWC3_INIT_FLAG_SUPERSPEED (1u << 2)
#define DWC3_INIT_FLAG_APPLE_MODE (1u << 3)
#define DWC3_INIT_FLAG_APPLE_NCM  (1u << 4)

struct dwc3_init_diag {
    uint32_t snpsid;
    uint32_t total_eps;
    uint32_t in_eps;
    uint32_t ram_depth;
    uint32_t mdbytes;
    uint32_t spram;
    uint32_t txf5_before;
    uint32_t txf5_after;
    uint32_t txf6_before;
    uint32_t txf6_after;
    uint32_t ncm_enabled;
    uint32_t ncm_disable_reason;
    uint32_t txf7_before;
    uint32_t txf7_after;
    uint32_t txf8_before;
    uint32_t txf8_after;
    uint32_t mtp_enabled;
    uint32_t mtp_disable_reason;
};

size_t dwc3_context_bytes(void);
int dwc3_init(void *context, size_t context_bytes,
                  const struct dwc3_platform *platform,
                  const struct dwc3_identity *identity,
                  void *dma_cpu, uint64_t dma_device, size_t dma_bytes);
int dwc3_init_flags(void *context, size_t context_bytes,
                    const struct dwc3_platform *platform,
                    const struct dwc3_identity *identity,
                    void *dma_cpu, uint64_t dma_device, size_t dma_bytes,
                    uint32_t flags);
void dwc3_get_init_diag(const struct dwc3 *dev, struct dwc3_init_diag *out);
int dwc3_start(struct dwc3 *dev);
int dwc3_poll(struct dwc3 *dev, unsigned int budget);
size_t dwc3_queue(struct dwc3 *dev, const void *bytes, size_t count);
size_t dwc3_read(struct dwc3 *dev, void *bytes, size_t count);
int dwc3_ready(const struct dwc3 *dev);
size_t dwc3_queued(const struct dwc3 *dev);
uint64_t dwc3_dropped(const struct dwc3 *dev);
size_t dwc3_rx_pending(const struct dwc3 *dev);
uint64_t dwc3_rx_overflow(const struct dwc3 *dev);
uint32_t dwc3_rx_generation(const struct dwc3 *dev);

/* Second CDC ACM port (Port 1): high-speed 32 KiB bulk binary data pipe with
 * hardware NAK backpressure on OUT and 256 KiB TX/RX staging rings. */
struct dwc3_data_stats {
    uint32_t ready;
    uint32_t generation;
    uint32_t max_packet;
    uint32_t tx_trb_max;
    uint32_t ep_in_active;
    uint32_t ep_out_active;
    uint32_t zlp_pending;
    uint32_t rx_pending;
    uint32_t tx_pending;
    uint32_t tx_free;
    uint64_t rx_bytes;
    uint64_t tx_bytes;
    uint64_t tx_chunks;
    uint64_t tx_zlp;
    uint64_t tx_errors;
    uint64_t rx_errors;
    uint64_t rx_overflow;
};
int dwc3_data_ready(const struct dwc3 *dev);
size_t dwc3_data_write(struct dwc3 *dev, const void *bytes, size_t count);
size_t dwc3_data_read(struct dwc3 *dev, void *bytes, size_t count);
size_t dwc3_data_rx_pending(const struct dwc3 *dev);
size_t dwc3_data_tx_pending(const struct dwc3 *dev);
size_t dwc3_data_tx_free(const struct dwc3 *dev);
uint32_t dwc3_data_rx_generation(const struct dwc3 *dev);
int dwc3_data_tx_can_submit(const struct dwc3 *dev);
void dwc3_data_get_stats(const struct dwc3 *dev, struct dwc3_data_stats *out);

/* Third IAD function: USB-IF CDC-NCM 1.0 high-speed Ethernet (16 KiB NTB16). */
struct dwc3_ncm_stats {
    uint32_t enabled;
    uint32_t link_up;
    uint32_t alt_setting;
    uint32_t speed_bps;
    uint32_t ntb_in_max;
    uint32_t pkt_filter;
    uint32_t generation;
    uint32_t txfifo_depth_words;
    uint32_t disable_reason;
    uint32_t setup_reqs;
    uint32_t stalls;
    uint32_t last_setup_req;
    uint32_t notif_stage;
    uint32_t ep11_active;
    uint64_t notif_tx;
    uint64_t rx_ntbs;
    uint64_t rx_bytes;
    uint64_t tx_ntbs;
    uint64_t tx_bytes;
    uint64_t tx_errors;
    uint64_t rx_errors;
};
int dwc3_ncm_enabled(const struct dwc3 *dev);
int dwc3_ncm_configured(const struct dwc3 *dev);
int dwc3_ncm_link_up(const struct dwc3 *dev);
uint8_t dwc3_ncm_alt(const struct dwc3 *dev);
uint32_t dwc3_ncm_speed_bps(const struct dwc3 *dev);
uint32_t dwc3_ncm_generation(const struct dwc3 *dev);
uint32_t dwc3_ncm_ntb_in_max(const struct dwc3 *dev);
uint32_t dwc3_ncm_ntb_in_max_dgrams(const struct dwc3 *dev);
void dwc3_ncm_refresh_link(struct dwc3 *dev);
int dwc3_ncm_rx_ready(const struct dwc3 *dev);
const uint8_t *dwc3_ncm_rx_peek(const struct dwc3 *dev, uint32_t *len_out);
void dwc3_ncm_rx_consume(struct dwc3 *dev);
int dwc3_ncm_tx_can_submit(const struct dwc3 *dev);
uint8_t *dwc3_ncm_tx_buffer(struct dwc3 *dev, uint32_t *cap_out);
int dwc3_ncm_tx_commit(struct dwc3 *dev, uint32_t ntb_bytes);
void dwc3_ncm_get_stats(const struct dwc3 *dev, struct dwc3_ncm_stats *out);

/* Fourth composite function: USB Still Image / MTP 1.1 (IF 6, EPs 14/15/17, MS OS 1.0). */
struct dwc3_mtp_stats {
    uint32_t enabled;
    uint32_t active;
    uint32_t max_packet;
    uint32_t generation;
    uint32_t cancel_seq;
    uint32_t cancel_txid;
    uint32_t txfifo_depth_words;
    uint64_t rx_bytes;
    uint64_t tx_bytes;
    uint64_t resets;
    uint64_t drops;
};
int dwc3_mtp_enabled(const struct dwc3 *dev);
int dwc3_mtp_active(const struct dwc3 *dev);
uint32_t dwc3_mtp_max_packet(const struct dwc3 *dev);
uint32_t dwc3_mtp_generation(const struct dwc3 *dev);
uint32_t dwc3_mtp_cancel_seq(const struct dwc3 *dev);
uint32_t dwc3_mtp_cancel_txid(const struct dwc3 *dev);
int dwc3_mtp_rx_ready(const struct dwc3 *dev);
const uint8_t *dwc3_mtp_rx_peek(const struct dwc3 *dev, uint32_t *len_out);
void dwc3_mtp_rx_consume(struct dwc3 *dev);
int dwc3_mtp_tx_can_submit(const struct dwc3 *dev);
int dwc3_mtp_tx_idle(const struct dwc3 *dev);
uint8_t *dwc3_mtp_tx_buffer(struct dwc3 *dev, uint32_t *cap_out);
int dwc3_mtp_tx_commit(struct dwc3 *dev, uint32_t bytes);
int dwc3_mtp_tx_queue_zlp(struct dwc3 *dev);
int dwc3_mtp_intr_send(struct dwc3 *dev, const void *bytes, uint32_t len);
void dwc3_mtp_set_status_code(struct dwc3 *dev, uint16_t status_code);
void dwc3_mtp_get_stats(const struct dwc3 *dev, struct dwc3_mtp_stats *out);

struct dwc3_snapshot {
    uint32_t events, commands, last_event, event_offset;
    uint32_t snpsid, gctl, dcfg, dctl, dsts, event_count, enabled_endpoints;
    uint32_t configured, dtr, queued, active_endpoints;
    uint32_t rx_pending, rx_generation;
    uint64_t rx_overflow;
    int32_t failed;
};
void dwc3_snapshot(struct dwc3 *dev, struct dwc3_snapshot *snapshot);
void dwc3_irq_set_mask(struct dwc3 *dev, int mask);
uint32_t dwc3_event_pending_bytes(struct dwc3 *dev);
int dwc3_stop(struct dwc3 *dev);
const void *dwc3_descriptor(const struct dwc3 *dev, unsigned int type, unsigned int index,
                               int full_speed, size_t *length);

/* Opt-in USB 3.x SuperSpeed (5 Gbps) status & safe runtime toggle (default HS preserved). */
int dwc3_superspeed_capable(const struct dwc3 *dev);
int dwc3_superspeed_active(const struct dwc3 *dev);
uint32_t dwc3_link_speed_mbps(const struct dwc3 *dev);
int dwc3_set_superspeed_mode(struct dwc3 *dev, int enable);

/* Apple USB Device Mode (0x05AC:0x12A8): IF 0 PTP (06/01/01) + IF 1 USBMux (FF/FE/02). */
struct dwc3_mux_stats {
    uint32_t apple_mode;
    uint32_t enabled;
    uint32_t active;
    uint32_t max_packet;
    uint32_t generation;
    uint64_t rx_bytes;
    uint64_t tx_bytes;
    uint64_t resets;
    uint64_t drops;
};
int dwc3_apple_mode(const struct dwc3 *dev);
int dwc3_mux_enabled(const struct dwc3 *dev);
int dwc3_mux_active(const struct dwc3 *dev);
uint32_t dwc3_mux_max_packet(const struct dwc3 *dev);
uint32_t dwc3_mux_generation(const struct dwc3 *dev);
int dwc3_mux_rx_ready(const struct dwc3 *dev);
const uint8_t *dwc3_mux_rx_peek(const struct dwc3 *dev, uint32_t *len_out);
void dwc3_mux_rx_consume(struct dwc3 *dev);
int dwc3_mux_tx_can_submit(const struct dwc3 *dev);
int dwc3_mux_tx_idle(const struct dwc3 *dev);
uint8_t *dwc3_mux_tx_buffer(struct dwc3 *dev, uint32_t *cap_out);
int dwc3_mux_tx_commit(struct dwc3 *dev, uint32_t bytes);
int dwc3_mux_tx_queue_zlp(struct dwc3 *dev);
void dwc3_mux_get_stats(const struct dwc3 *dev, struct dwc3_mux_stats *out);
#endif
