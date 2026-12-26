/* SPDX-License-Identifier: MIT */
/*
 * UsbHostClass.h -- Freestanding USB Host Class Driver Framework for libNx789jUsbCdc.a.
 *
 * Implements clean-room, zero-FP, zero-heap class drivers for SM8750 OTG Host mode:
 *   1. UAC2 (USB Audio Class 2.0): descriptor graph parser, Clock Source CUR/RANGE
 *      sample-rate control, Feature Unit Mute & Q8.8 fixed-point dB volume, and
 *      exact integer microframe sample pacing + 16.16 Async Feedback parser.
 *   2. USB HID (Gamepad / Keyboard / Mouse): Boot Kbd/Mouse decoders, compact HID
 *      Report Descriptor parser, and normalized Gamepad (Generic/Xbox/DualSense/Switch)
 *      input state with integer deadzone.
 *   3. USB Mass Storage (BOT + SCSI): GET_MAX_LUN, BOMSR, CBW/CSW with residue and
 *      Phase Error recovery, INQUIRY, TUR, REQUEST SENSE (Unit Attention retry),
 *      READ CAPACITY(10/16) (>2TiB SSDs), READ(10/16), gated WRITE(10) (default RO),
 *      plus MBR & GPT partition table parsing.
 *
 * Safety redline: strictly gated behind usb_role != 0 so default DEVICE mode
 * (COM6/COM7 hotd debug channel) is 100% zero-regression.
 */
#ifndef _QUSB_HOST_CLASS_H_
#define _QUSB_HOST_CLASS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* USB Standard Descriptor Types */
#define QUSB_DESC_DEVICE                0x01u
#define QUSB_DESC_CONFIG                0x02u
#define QUSB_DESC_INTERFACE             0x04u
#define QUSB_DESC_ENDPOINT              0x05u
#define QUSB_DESC_IAD                   0x0bu
#define QUSB_DESC_HID                   0x21u
#define QUSB_DESC_HID_REPORT            0x22u
#define QUSB_DESC_CS_INTERFACE          0x24u
#define QUSB_DESC_CS_ENDPOINT           0x25u

/* USB Class Codes */
#define QUSB_CLASS_AUDIO                0x01u
#define  QUSB_AUD_SUBCLASS_AC           0x01u
#define  QUSB_AUD_SUBCLASS_AS           0x02u
#define  QUSB_AUD_PROTO_UAC2            0x20u
#define QUSB_CLASS_HID                  0x03u
#define  QUSB_HID_SUBCLASS_BOOT         0x01u
#define  QUSB_HID_PROTO_KEYBOARD        0x01u
#define  QUSB_HID_PROTO_MOUSE           0x02u
#define QUSB_CLASS_MSC                  0x08u
#define  QUSB_MSC_SUBCLASS_SCSI         0x06u
#define  QUSB_MSC_PROTO_BOT             0x50u

/* UAC2 AC Class-Specific Descriptor Subtypes */
#define QUSB_UAC2_AC_HEADER             0x01u
#define QUSB_UAC2_AC_INPUT_TERMINAL     0x02u
#define QUSB_UAC2_AC_OUTPUT_TERMINAL    0x03u
#define QUSB_UAC2_AC_FEATURE_UNIT       0x06u
#define QUSB_UAC2_AC_CLOCK_SOURCE       0x0au
#define QUSB_UAC2_AC_CLOCK_SELECTOR     0x0bu

/* UAC2 AS Class-Specific Descriptor Subtypes */
#define QUSB_UAC2_AS_GENERAL            0x01u
#define QUSB_UAC2_AS_FORMAT_TYPE        0x02u

/* UAC2 Control Requests & Selectors */
#define QUSB_UAC2_REQ_CUR               0x01u
#define QUSB_UAC2_REQ_RANGE             0x02u
#define QUSB_UAC2_CS_SAM_FREQ_CTRL      0x01u
#define QUSB_UAC2_FU_MUTE_CTRL          0x01u
#define QUSB_UAC2_FU_VOLUME_CTRL        0x02u

/* USB Audio Terminal Types */
#define QUSB_UAC_TERM_USB_STREAMING     0x0101u
#define QUSB_UAC_TERM_MICROPHONE        0x0201u
#define QUSB_UAC_TERM_SPEAKER           0x0301u
#define QUSB_UAC_TERM_HEADPHONES        0x0302u
#define QUSB_UAC_TERM_HEADSET           0x0402u

/* USB HID Class Requests */
#define QUSB_HID_REQ_GET_REPORT         0x01u
#define QUSB_HID_REQ_SET_REPORT         0x09u
#define QUSB_HID_REQ_SET_IDLE           0x0au
#define QUSB_HID_REQ_SET_PROTOCOL       0x0bu

/* USB MSC BOT Class Requests & Signatures */
#define QUSB_MSC_REQ_BOMSR              0xffu
#define QUSB_MSC_REQ_GET_MAX_LUN        0xfeu
#define QUSB_MSC_CBW_SIG                0x43425355u /* 'USBC' */
#define QUSB_MSC_CSW_SIG                0x53425355u /* 'USBS' */
#define QUSB_MSC_CSW_PASS               0x00u
#define QUSB_MSC_CSW_FAIL               0x01u
#define QUSB_MSC_CSW_PHASE_ERR          0x02u

/* SCSI Opcodes */
#define QUSB_SCSI_TEST_UNIT_READY       0x00u
#define QUSB_SCSI_REQUEST_SENSE         0x03u
#define QUSB_SCSI_INQUIRY               0x12u
#define QUSB_SCSI_READ_CAPACITY_10      0x25u
#define QUSB_SCSI_READ_10               0x28u
#define QUSB_SCSI_WRITE_10              0x2au
#define QUSB_SCSI_READ_16               0x88u
#define QUSB_SCSI_SERVICE_ACTION_IN_16  0x9eu
#define  QUSB_SCSI_SAI_READ_CAPACITY_16 0x10u

/* Limits (zero dynamic allocation) */
#define QUSB_UAC2_MAX_ALTS              6u
#define QUSB_UAC2_MAX_RATES             12u
#define QUSB_HID_MAX_FIELDS             24u
#define QUSB_MSC_MAX_PARTS              8u

/* ========================================================================== */
/* Transport Ops (binds to redwood_xhci on SM8750 or mock bus in host tests)  */
/* ========================================================================== */

struct qusb_hc_transport {
	void *cookie;
	int (*control_xfer)(void *cookie, uint8_t slot, uint8_t bmReqType, uint8_t bReq,
	                    uint16_t wValue, uint16_t wIndex, uint16_t wLength,
	                    void *data, uint32_t *actual_out);
	int (*bulk_xfer)(void *cookie, uint8_t slot, uint8_t ep_addr, bool dir_in,
	                 void *data, uint32_t len, uint32_t *actual_out);
	int (*intr_xfer)(void *cookie, uint8_t slot, uint8_t ep_addr,
	                 void *data, uint32_t len, uint32_t *actual_out);
	int (*isoc_xfer)(void *cookie, uint8_t slot, uint8_t ep_addr, bool dir_in,
	                 void *data, uint32_t len, uint32_t *actual_out);
	int (*clear_halt)(void *cookie, uint8_t slot, uint8_t ep_addr);
};

/* ========================================================================== */
/* 1. UAC2 USB Audio Class 2.0 Structures                                     */
/* ========================================================================== */

struct qusb_uac2_alt {
	uint8_t  iface_num;
	uint8_t  alt_setting;
	uint8_t  terminal_link;
	uint8_t  channels;
	uint8_t  subslot_bytes;     /* 2 (16-bit), 3 (24-bit), 4 (32-bit) */
	uint8_t  bit_resolution;    /* 16, 24, 32 */
	uint8_t  isoc_ep;           /* Bit 7: 0=OUT playback, 1=IN capture */
	uint8_t  fb_ep;             /* Optional async feedback IN endpoint */
	uint16_t isoc_mps;
	uint8_t  isoc_interval;
	uint8_t  sync_type;         /* 1=Async, 2=Adaptive, 3=Sync */
};

struct qusb_uac2_pacer {
	uint32_t sample_rate_hz;
	uint32_t uframes_per_sec;   /* 8000 for HS/SS, 1000 for FS */
	uint32_t frac_acc;          /* Exact Bresenham remainder */
	uint32_t feedback_q16_16;   /* Optional 16.16 samples/uframe override (0=off) */
	uint32_t feedback_acc;
};

struct qusb_uac2_dev {
	bool     bound;
	uint8_t  slot;
	uint8_t  ac_iface;
	uint8_t  clock_source_id;
	uint8_t  clock_selector_id;
	uint8_t  feature_unit_id;
	uint8_t  fu_controls;       /* bit0-1: mute, bit2-3: volume */
	uint16_t out_terminal_type; /* e.g. 0x0302 Headphones */
	uint16_t in_terminal_type;  /* e.g. 0x0201 Microphone */
	uint8_t  alt_count;
	struct qusb_uac2_alt alts[QUSB_UAC2_MAX_ALTS];
	uint8_t  active_play_alt;
	uint32_t active_rate_hz;
	uint32_t supported_rates[QUSB_UAC2_MAX_RATES];
	uint8_t  supported_rate_count;
	bool     muted;
	int16_t  volume_q8_8;       /* Signed Q8.8 dB (e.g. -2560 = -10.0 dB), ZERO FP */
	struct qusb_uac2_pacer pacer;
};

/* ========================================================================== */
/* 2. USB HID Class Structures (Gamepad / Keyboard / Mouse)                   */
/* ========================================================================== */

enum qusb_hid_kind {
	QUSB_HID_KIND_NONE     = 0,
	QUSB_HID_KIND_KEYBOARD = 1,
	QUSB_HID_KIND_MOUSE    = 2,
	QUSB_HID_KIND_GAMEPAD  = 3,
};

enum qusb_gamepad_profile {
	QUSB_GP_PROFILE_GENERIC   = 0,
	QUSB_GP_PROFILE_XBOX      = 1,
	QUSB_GP_PROFILE_DUALSENSE = 2,
	QUSB_GP_PROFILE_SWITCHPRO = 3,
};

/* Standard normalized gamepad digital button bits */
#define QUSB_GP_BTN_A           (1u << 0)
#define QUSB_GP_BTN_B           (1u << 1)
#define QUSB_GP_BTN_X           (1u << 2)
#define QUSB_GP_BTN_Y           (1u << 3)
#define QUSB_GP_BTN_L1          (1u << 4)
#define QUSB_GP_BTN_R1          (1u << 5)
#define QUSB_GP_BTN_SELECT      (1u << 6)
#define QUSB_GP_BTN_START       (1u << 7)
#define QUSB_GP_BTN_L3          (1u << 8)
#define QUSB_GP_BTN_R3          (1u << 9)
#define QUSB_GP_BTN_HOME        (1u << 10)
#define QUSB_GP_BTN_DPAD_UP     (1u << 12)
#define QUSB_GP_BTN_DPAD_DOWN   (1u << 13)
#define QUSB_GP_BTN_DPAD_LEFT   (1u << 14)
#define QUSB_GP_BTN_DPAD_RIGHT  (1u << 15)

struct qusb_hid_field {
	uint16_t usage_page;
	uint16_t usage;
	uint16_t bit_offset;
	uint8_t  bit_size;
	uint8_t  report_id;
	int32_t  logical_min;
	int32_t  logical_max;
	bool     is_relative;
};

struct qusb_hid_kbd_event {
	uint8_t modifiers;
	uint8_t keycode;
	bool    pressed;
};

struct qusb_hid_mouse_state {
	uint8_t buttons;
	int16_t dx;
	int16_t dy;
	int8_t  wheel;
};

struct qusb_gamepad_state {
	uint16_t buttons;
	uint8_t  hat;               /* 0..7 compass, 8=center */
	int16_t  lx;                /* -32768..32767 */
	int16_t  ly;
	int16_t  rx;
	int16_t  ry;
	uint16_t l2;                /* 0..65535 */
	uint16_t r2;
};

struct qusb_hid_dev {
	bool     bound;
	uint8_t  slot;
	uint8_t  iface_num;
	uint8_t  subclass;
	uint8_t  protocol;
	uint8_t  intr_in_ep;
	uint8_t  intr_out_ep;
	uint16_t intr_in_mps;
	uint8_t  intr_interval;
	uint16_t vid;
	uint16_t pid;
	uint16_t report_desc_len;
	enum qusb_hid_kind        kind;
	enum qusb_gamepad_profile gp_profile;
	int16_t                   gp_deadzone;
	uint8_t                   field_count;
	struct qusb_hid_field     fields[QUSB_HID_MAX_FIELDS];
	uint8_t                   prev_kbd_mods;
	uint8_t                   prev_kbd_keys[6];
	struct qusb_hid_mouse_state last_mouse;
	struct qusb_gamepad_state   last_gamepad;
	uint32_t                    reports_rx;
};

/* ========================================================================== */
/* 3. USB Mass Storage (BOT + SCSI + MBR/GPT) Structures                      */
/* ========================================================================== */

struct qusb_msc_partition {
	uint8_t  index;
	uint8_t  type_code;         /* MBR partition type (0x0b/0x0c FAT32, 0x07 exFAT/NTFS) */
	bool     is_gpt;
	uint64_t first_lba;
	uint64_t num_lbas;
};

struct qusb_msc_sense {
	uint8_t sense_key;
	uint8_t asc;
	uint8_t ascq;
};

struct qusb_msc_dev {
	bool     bound;
	uint8_t  slot;
	uint8_t  iface_num;
	uint8_t  bulk_in_ep;
	uint8_t  bulk_out_ep;
	uint16_t bulk_mps;
	uint8_t  max_lun;
	uint8_t  active_lun;
	bool     allow_write;       /* Strictly false (read-only safe) by default! */
	bool     use_16byte_cmds;   /* True for > 2 TiB LBA devices */
	uint32_t cbw_tag;
	uint64_t total_blocks;
	uint32_t block_size;
	char     vendor[9];
	char     product[17];
	char     revision[5];
	struct qusb_msc_sense last_sense;
	uint8_t  part_count;
	struct qusb_msc_partition parts[QUSB_MSC_MAX_PARTS];
	uint32_t io_reads;
	uint32_t io_writes;
	uint32_t bot_resets;
};

/* ========================================================================== */
/* Unified USB Host Class Framework Context                                   */
/* ========================================================================== */

struct qusb_hc_ctx {
	struct qusb_hc_transport xport;
	uint32_t                 usb_role;      /* 0=DEVICE (COM6/COM7 safe!), 1=HOST */
	struct qusb_uac2_dev     uac2;
	struct qusb_hid_dev      hid;
	struct qusb_msc_dev      msc;
	uint32_t                 bound_mask;    /* bit0=UAC2, bit1=HID, bit2=MSC */
	uint32_t                 rejected_in_dev_mode;
};

#define QUSB_HC_BOUND_UAC2      (1u << 0)
#define QUSB_HC_BOUND_HID       (1u << 1)
#define QUSB_HC_BOUND_MSC       (1u << 2)

/* Unified Lifecycle & Role Gate */
void qusb_hc_init(struct qusb_hc_ctx *ctx, const struct qusb_hc_transport *xport);
void qusb_hc_set_role(struct qusb_hc_ctx *ctx, uint32_t usb_role);
int  qusb_hc_bind_config(struct qusb_hc_ctx *ctx, uint8_t slot, uint16_t vid, uint16_t pid,
                         const uint8_t *cfg_desc, uint16_t cfg_len);
void qusb_hc_unbind_all(struct qusb_hc_ctx *ctx);

/* UAC2 API */
int  qusb_uac2_parse_config(struct qusb_uac2_dev *dev, uint8_t slot,
                            const uint8_t *cfg, uint16_t cfg_len);
int  qusb_uac2_set_sample_rate(struct qusb_hc_ctx *ctx, uint32_t rate_hz);
int  qusb_uac2_query_rate_ranges(struct qusb_hc_ctx *ctx);
int  qusb_uac2_set_mute(struct qusb_hc_ctx *ctx, bool mute);
int  qusb_uac2_set_volume_q8_8(struct qusb_hc_ctx *ctx, int16_t vol_q8_8);
void qusb_uac2_pacer_init(struct qusb_uac2_pacer *p, uint32_t rate_hz, bool high_speed);
void qusb_uac2_pacer_update_feedback(struct qusb_uac2_pacer *p, const uint8_t *fb_bytes, uint32_t len);
uint32_t qusb_uac2_pacer_next_samples(struct qusb_uac2_pacer *p);

/* HID API */
int  qusb_hid_parse_config(struct qusb_hid_dev *dev, uint8_t slot, uint16_t vid, uint16_t pid,
                           const uint8_t *cfg, uint16_t cfg_len);
int  qusb_hid_setup_device(struct qusb_hc_ctx *ctx, bool boot_protocol);
int  qusb_hid_parse_report_desc(struct qusb_hid_dev *dev, const uint8_t *rdesc, uint16_t rlen);
uint32_t qusb_hid_decode_kbd(struct qusb_hid_dev *dev, const uint8_t *rep, uint32_t len,
                             struct qusb_hid_kbd_event *ev_out, uint32_t ev_cap);
bool qusb_hid_decode_mouse(struct qusb_hid_dev *dev, const uint8_t *rep, uint32_t len,
                           struct qusb_hid_mouse_state *out);
bool qusb_hid_decode_gamepad(struct qusb_hid_dev *dev, const uint8_t *rep, uint32_t len,
                             struct qusb_gamepad_state *out);

/* MSC BOT + SCSI + Partition API */
int  qusb_msc_parse_config(struct qusb_msc_dev *dev, uint8_t slot,
                           const uint8_t *cfg, uint16_t cfg_len);
int  qusb_msc_bot_reset_recovery(struct qusb_hc_ctx *ctx);
int  qusb_msc_probe(struct qusb_hc_ctx *ctx);
int  qusb_msc_read_blocks(struct qusb_hc_ctx *ctx, uint64_t lba, uint16_t count,
                          void *buf, uint32_t buf_len);
int  qusb_msc_write_blocks(struct qusb_hc_ctx *ctx, uint64_t lba, uint16_t count,
                           const void *buf, uint32_t buf_len);
int  qusb_msc_parse_mbr(const uint8_t *sec0, uint32_t sec_len,
                        struct qusb_msc_partition *out, uint8_t cap, uint8_t *count_out);
int  qusb_msc_parse_gpt(const uint8_t *hdr_lba1, uint32_t hdr_len,
                        const uint8_t *entries_buf, uint32_t entries_len,
                        struct qusb_msc_partition *out, uint8_t cap, uint8_t *count_out);

#endif /* _QUSB_HOST_CLASS_H_ */
