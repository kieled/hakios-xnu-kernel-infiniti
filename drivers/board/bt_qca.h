/*
 * Bluetooth: the firmware a Qualcomm controller is given before it is used -- its patch to the ROM ("rampatch") and
 * its configuration (NVM) -- as the files the phone's Android has (vendor/firmware: msbtfw*.mbn or .tlv, msnv*.bin)
 * and as the commands that carry them. Pure: no hardware, no locks; board/bt_uart.c sends what is made here and
 * hands back what the controller answers, and a test runs these on a host (workbench/bt_qca_test.c).
 *
 * What the files are and how they are sent is Qualcomm's protocol as Linux's drivers/bluetooth/btqca.c speaks it
 * (written here from what that driver does, not from its code):
 *   - a TLV file: one header word, its type in the low byte (1 the patch, 2 the NVM) and the length of what follows in
 *     the three above; a patch's own header then says, among the rest, its "download mode": which answers the
 *     controller leaves out while the segments come;
 *   - an ELF file (.mbn, the newer chips' patch): sent as it is, every segment answered;
 *   - either goes in segments of at most 243 bytes, each the vendor command 0xfc00 with the sub-command 0x1e (TLV
 *     request), the segment's length, and the segment; the controller answers each with a vendor event (0xff) whose
 *     response type is that sub-command and whose status is 0 -- or with a Command Complete of 0xfc00, status 0 --
 *     unless the download mode says it leaves that answer out; the last segment is answered whatever the mode says.
 *
 * The NVM is sent as it is: Linux changes two of its tags to turn on the controller's in-band sleep and a faster UART,
 * which board/bt_uart.c, at 115200 baud without that sleep protocol, does not want.
 */
#ifndef BOARD_BT_QCA_H
#define BOARD_BT_QCA_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#ifdef KERNEL
#include <libkern/libkern.h>    /* snprintf */
#else
#include <stdio.h>
#endif

#define BT_QCA_SEGMENT          243u    /* the most a segment carries */
#define BT_QCA_TLV_REQUEST      0x1eu   /* the sub-command of 0xfc00 that carries a segment */
#define BT_QCA_VERSION_REQUEST  0x19u   /* the sub-command of 0xfc00 that asks for the version */
#define BT_QCA_OPCODE           0xfc00u /* EDL: Qualcomm's vendor command */
#define BT_QCA_LOGGING_OPCODE   0xfc17u /* SoC debug logging control (sub-command 0x14, 0 = off) */
#define BT_QCA_COMMAND_MOST     (4 + 2 + BT_QCA_SEGMENT)        /* a segment's H4 command, whole */

/* UART baud rate codes (Linux btqca.h enum qca_baudrate / QTI HAL) */
#define BT_QCA_BAUD_115200      0x00u
#define BT_QCA_BAUD_3000000     0x0eu
#define BT_QCA_BAUD_4000000     0x0fu
#define BT_QCA_BAUD_3200000     0x11u
#define BT_QCA_BAUD_8000000     0x15u

/*
 * WCN786x ("Ganges"/"Brahma") Peri ROM protocol framing:
 *   Commands: [0x31, 0x00, opcode_lo, opcode_hi, plen, payload...]
 *   Events:   [0x34, 0x00, 0xff, plen, hdr, evt_type, ...]
 *     evt_type 0x00 (Command Status):   [6]=status, [7]=ncmd, [8..9]=opcode
 *     evt_type 0x01 (Command Complete): [6]=ncmd, [7..8]=opcode, [9]=status, [10]=subop, [11..]=data
 *     hdr 0xf0 (Async Notification):    [5]=kind (0x02 Activate Complete, 0x03 Patch Notification), [6..7]=args
 */
#define BT_QCA_PERI_CMD_PKT     0x31u
#define BT_QCA_PERI_EVT_PKT     0x34u
#define BT_QCA_PERI_EVT_CODE    0xffu
#define BT_QCA_PERI_EVT_CS      0x00u
#define BT_QCA_PERI_EVT_CC      0x01u
#define BT_QCA_PERI_EVT_ACT     0x02u
#define BT_QCA_PERI_EVT_PATCH   0x03u
#define BT_QCA_PERI_OP_PATCH    0xfff0u
#define BT_QCA_PERI_OP_CTRL     0xfff1u
#define BT_QCA_PERI_SUB_ACT     0x00u
#define BT_QCA_PERI_SUB_BAUD    0x02u
#define BT_QCA_PERI_SUB_RESET   0x03u
#define BT_QCA_PERI_SUB_GETVER  0x05u
#define BT_QCA_PERI_SUB_TLV     0x06u
#define BT_QCA_PERI_SUB_ARB     0x08u
#define BT_QCA_PERI_STATUS_OK      0x00u
#define BT_QCA_PERI_STATUS_BAUD_OK 0x01u
#define BT_QCA_PERI_STATUS_BUSY    0x0bu
#define BT_QCA_PERI_STATUS_DONE    0x17u
#define BT_QCA_PERI_COMMAND_MOST   (5u + 3u + BT_QCA_SEGMENT)   /* 251 bytes */

enum bt_qca_kind {
	BT_QCA_NOT_ONE = 0,             /* a file that is none of these, or one that says it is longer than it is */
	BT_QCA_PATCH,                   /* a TLV patch (type 1) */
	BT_QCA_NVM,                     /* a TLV configuration (type 2, or 4 around a 2) */
	BT_QCA_ELF,                     /* an ELF patch (.mbn) */
};

/* Which answers the controller leaves out while a patch's segments come (a TLV patch's download mode) */
#define BT_QCA_ANSWERS_ALL      0       /* none: each segment is answered */
#define BT_QCA_NO_VENDOR_EVENT  1       /* no vendor event */
#define BT_QCA_NO_COMPLETE      2       /* no Command Complete */
#define BT_QCA_NO_EITHER        3       /* neither */

struct bt_qca_file {
	enum bt_qca_kind kind;
	uint8_t mode;                   /* BT_QCA_ANSWERS_ALL ... BT_QCA_NO_EITHER (a TLV patch's; ANSWERS_ALL otherwise) */
	uint16_t product, rom_build, patch_version;     /* a TLV patch's header says them; 0 otherwise */
};

struct bt_qca_version {
	uint32_t product, soc_id;
	uint16_t patch, rom;
};

static inline uint32_t
bt_qca_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static inline bool
bt_qca_baud_code(uint32_t rate, uint8_t *code)
{
	uint8_t c;

	switch (rate) {
	case 115200u:
		c = BT_QCA_BAUD_115200;
		break;
	case 3000000u:
		c = BT_QCA_BAUD_3000000;
		break;
	case 3200000u:
		c = BT_QCA_BAUD_3200000;
		break;
	case 4000000u:
		c = BT_QCA_BAUD_4000000;
		break;
	case 8000000u:
		c = BT_QCA_BAUD_8000000;
		break;
	default:
		return false;
	}
	if (code != NULL) {
		*code = c;
	}
	return true;
}

/*
 * What DATA, SIZE bytes long, is: a TLV patch or configuration whose header's length is what follows it, or an ELF file
 * of at least its identification. A TLV patch's header (after the word: total size, data length, format version,
 * signature, download mode, reserved, product, ROM build, patch version) is read for the download mode and the
 * versions, which are said in the log.
 */
static inline struct bt_qca_file
bt_qca_identify(const uint8_t *data, uint32_t size)
{
	struct bt_qca_file f = { BT_QCA_NOT_ONE, BT_QCA_ANSWERS_ALL, 0, 0, 0 };
	uint32_t word, length;

	if (data == NULL) {
		return f;
	}
	if (size >= 16 && data[0] == 0x7f && data[1] == 'E' && data[2] == 'L' && data[3] == 'F') {
		f.kind = BT_QCA_ELF;
		return f;
	}
	if (size < 4) {
		return f;
	}
	word = bt_qca_le32(data);
	length = word >> 8;
	if (length == 0 || length > size - 4) {
		return f;
	}
	switch (word & 0xff) {
	case 1:
		if (length < 22) {
			return f;       /* (no room for the patch's own header) */
		}
		f.kind = BT_QCA_PATCH;
		f.mode = data[4 + 10] <= BT_QCA_NO_EITHER ? data[4 + 10] : BT_QCA_ANSWERS_ALL;
		f.product = (uint16_t)(data[4 + 12] | data[4 + 13] << 8);
		f.rom_build = (uint16_t)(data[4 + 14] | data[4 + 15] << 8);
		f.patch_version = (uint16_t)(data[4 + 16] | data[4 + 17] << 8);
		return f;
	case 2:
	case 4:
		f.kind = BT_QCA_NVM;
		return f;
	default:
		return f;
	}
}

/* How many segments a file of SIZE bytes goes in */
static inline uint32_t
bt_qca_segments(uint32_t size)
{
	return (size + BT_QCA_SEGMENT - 1) / BT_QCA_SEGMENT;
}

/*
 * The H4 command that carries segment NUMBER of DATA (SIZE bytes), into COMMAND (ROOM bytes): its length, 0 when there
 * is no such segment or no room for it.
 */
static inline unsigned
bt_qca_segment(uint8_t *command, unsigned room, const uint8_t *data, uint32_t size, uint32_t number)
{
	uint32_t at = number * BT_QCA_SEGMENT, length;

	if (data == NULL || number >= bt_qca_segments(size)) {
		return 0;
	}
	length = size - at < BT_QCA_SEGMENT ? size - at : BT_QCA_SEGMENT;
	if (room < 6 + length) {
		return 0;
	}
	command[0] = 1;                                 /* H4: a command */
	command[1] = (uint8_t)BT_QCA_OPCODE;
	command[2] = (uint8_t)(BT_QCA_OPCODE >> 8);
	command[3] = (uint8_t)(2 + length);
	command[4] = BT_QCA_TLV_REQUEST;
	command[5] = (uint8_t)length;
	memcpy(command + 6, data + at, length);
	return 6 + length;
}

/* Frame a WCN786x Peri HCI command: [0x31, 0x00, opcode_lo, opcode_hi, len, params...]. */
static inline unsigned
bt_qca_peri_command(uint8_t *command, unsigned room, uint16_t opcode, const uint8_t *params, unsigned length)
{
	if (command == NULL || length > 255u || room < 5u + length || (length != 0 && params == NULL)) {
		return 0;
	}
	command[0] = BT_QCA_PERI_CMD_PKT;
	command[1] = 0x00;
	command[2] = (uint8_t)opcode;
	command[3] = (uint8_t)(opcode >> 8);
	command[4] = (uint8_t)length;
	if (length != 0) {
		memcpy(command + 5, params, length);
	}
	return 5u + length;
}

/* Frame segment NUMBER of a Peri TLV file into [0x31, 0x00, 0xf0, 0xff, len+3, 0x06, 0x00, len, data...]. */
static inline unsigned
bt_qca_peri_segment(uint8_t *command, unsigned room, const uint8_t *data, uint32_t size, uint32_t number)
{
	uint32_t at = number * BT_QCA_SEGMENT, length;

	if (command == NULL || data == NULL || number >= bt_qca_segments(size)) {
		return 0;
	}
	length = size - at < BT_QCA_SEGMENT ? size - at : BT_QCA_SEGMENT;
	if (room < 8u + length) {
		return 0;
	}
	command[0] = BT_QCA_PERI_CMD_PKT;
	command[1] = 0x00;
	command[2] = (uint8_t)BT_QCA_PERI_OP_PATCH;
	command[3] = (uint8_t)(BT_QCA_PERI_OP_PATCH >> 8);
	command[4] = (uint8_t)(3u + length);
	command[5] = BT_QCA_PERI_SUB_TLV;
	command[6] = 0x00;
	command[7] = (uint8_t)length;
	memcpy(command + 8, data + at, length);
	return 8u + length;
}

/* Is segment NUMBER of a file of SIZE bytes answered, in MODE? (the last always is) */
static inline bool
bt_qca_answered(uint8_t mode, uint32_t size, uint32_t number)
{
	return mode == BT_QCA_ANSWERS_ALL || mode == BT_QCA_NO_COMPLETE || number + 1 >= bt_qca_segments(size);
}

/*
 * What the controller's EVENT (an H4 packet of N bytes) says of a segment: 1 taken, -1 refused (its status), 0 not an
 * answer to a segment at all (another event, which the caller passes over).
 */
static inline int
bt_qca_segment_answer(const uint8_t *event, unsigned n)
{
	if (n >= 6 && event[0] == 4 && event[1] == 0xff && event[2] >= 3 && event[3] == 0x00 && event[4] == BT_QCA_TLV_REQUEST) {
		return event[5] == 0 ? 1 : -1;          /* a vendor event: response to a request, of the TLV request */
	}
	if (n >= 7 && event[0] == 4 && event[1] == 0x0e && event[2] >= 4 && event[4] == (uint8_t)BT_QCA_OPCODE &&
	    event[5] == (uint8_t)(BT_QCA_OPCODE >> 8)) {
		/* a Command Complete of 0xfc00: its status, then (as Linux's btqca reads it) the request it answers -- one of
		 * another request (the version's, 0x19) is not a segment's, nor taken for one */
		if (event[2] >= 5 && n >= 8 && event[7] != BT_QCA_TLV_REQUEST) {
			return 0;
		}
		return event[6] == 0 ? 1 : -1;
	}
	return 0;
}

/*
 * Parse a Peri Command Complete (evt[5]==0x01) or Command Status (evt[5]==0x00, subop 0, e.g. ActivateSS).
 * On WCN786x silicon, Peri vendor events carry hdr evt[4]==0xf0 for both CC/CS and async notifications;
 * evt[5] discriminates CS (0x00), CC (0x01), Activate async (0x02), and Patch async (0x03).
 * Returns true and writes *status when EVT answers (OPCODE, SUBOP).
 */
static inline bool
bt_qca_peri_cc(const uint8_t *evt, unsigned n, uint16_t opcode, uint8_t subop, uint8_t *status)
{
	if (evt == NULL || n < 10u || evt[0] != BT_QCA_PERI_EVT_PKT || evt[1] != 0x00 ||
	    evt[2] != BT_QCA_PERI_EVT_CODE || 4u + evt[3] > n) {
		return false;
	}
	if (evt[5] == BT_QCA_PERI_EVT_CC) {
		if (n < 11u || evt[3] < 7u || evt[7] != (uint8_t)opcode ||
		    evt[8] != (uint8_t)(opcode >> 8) || evt[10] != subop) {
			return false;
		}
		if (status != NULL) {
			*status = evt[9];
		}
		return true;
	}
	if (evt[5] == BT_QCA_PERI_EVT_CS && subop == 0) {
		if (evt[3] < 6u || evt[8] != (uint8_t)opcode || evt[9] != (uint8_t)(opcode >> 8)) {
			return false;
		}
		if (status != NULL) {
			*status = evt[6];
		}
		return true;
	}
	return false;
}

/*
 * Parse a Peri async notification: [0x34, 0x00, 0xff, plen(>=4), 0xf0, kind, b6, b7, ...].
 *   kind == 0x02 (Activate Complete): b6 = subsystem (1 = BT), b7 = state (1 = activated)
 *   kind == 0x03 (Patch Notification): b6 = status (0 = ok), b7 = subsystem (0 = Peri)
 */
static inline bool
bt_qca_peri_async(const uint8_t *evt, unsigned n, uint8_t kind, uint8_t *b6, uint8_t *b7)
{
	if (evt == NULL || n < 8u || evt[0] != BT_QCA_PERI_EVT_PKT || evt[1] != 0x00 ||
	    evt[2] != BT_QCA_PERI_EVT_CODE || evt[3] < 4u || 4u + evt[3] > n ||
	    evt[4] != 0xf0u || evt[5] != kind) {
		return false;
	}
	if (b6 != NULL) {
		*b6 = evt[6];
	}
	if (b7 != NULL) {
		*b7 = evt[7];
	}
	return true;
}

/* Parse a Peri GETVER response (opcode 0xfff0, subop 0x05, status 0x00, 12-byte version at offset 12). */
static inline bool
bt_qca_peri_getver_answer(const uint8_t *evt, unsigned n, struct bt_qca_version *v)
{
	uint8_t status = 0xff;

	if (n < 24u || !bt_qca_peri_cc(evt, n, BT_QCA_PERI_OP_PATCH, BT_QCA_PERI_SUB_GETVER, &status) ||
	    status != BT_QCA_PERI_STATUS_OK || evt[3] < 20u) {
		return false;
	}
	if (v != NULL) {
		v->product = bt_qca_le32(evt + 12);
		v->patch = (uint16_t)(evt[16] | (evt[17] << 8));
		v->rom = (uint16_t)(evt[18] | (evt[19] << 8));
		v->soc_id = bt_qca_le32(evt + 20);
	}
	return true;
}

/*
 * Patch a Qualcomm NVM TLV (type 2, or type 4 enclosing type 2) in place for host UART operation:
 *   - Tag 17 (HCI transport): clear bit 7 of data[0] (IBS/SIBS off) and set data[1] = BAUD.
 *   - Tag 27 (deep sleep): clear bit 0 of data[0] (and bit 0 of data[1] when n >= 2).
 *   - Tag 161 (coex): clear bit 17 (data[2] &= ~0x02) when set.
 *   - Tag 2 (BD_ADDR): write ADDRESS (MSB-first) as 6 bytes LSB-first when ADDRESS != NULL.
 * Returns count of modified tags, or -1 if NVM is malformed (leaving NVM untouched when header invalid).
 */
static inline int
bt_qca_nvm_fit(uint8_t *nvm, uint32_t size, uint8_t baud, const uint8_t *address, char *said, unsigned room)
{
	uint32_t word, length, at = 4, i = 0;
	int changed = 0;
	unsigned used = 0;

	if (said != NULL && room != 0) {
		said[0] = 0;
	}
	if (nvm == NULL || size < 4u) {
		return -1;
	}
	word = bt_qca_le32(nvm);
	length = word >> 8;
	if ((word & 0xffu) == 4u) {
		uint32_t outer = length;

		if (size < 8u || outer < 4u || outer > size - 4u) {
			return -1;
		}
		word = bt_qca_le32(nvm + 4);
		length = word >> 8;
		if (length > outer - 4u) {
			return -1;
		}
		at = 8;
	}
	if ((word & 0xffu) != 2u || length == 0 || length > size - at) {
		return -1;
	}
	/* Validate every tag boundary before mutating any byte so malformed NVMs stay untouched. */
	while (i < length) {
		if (length - i < 12u) {
			return -1;
		}
		const uint8_t *tag = nvm + at + i;
		uint16_t n = (uint16_t)(tag[2] | (tag[3] << 8));

		if (n > length - i - 12u) {
			return -1;
		}
		i += 12u + n;
	}
	i = 0;
	while (i + 12u <= length) {
		uint8_t *tag = nvm + at + i;
		uint16_t id = (uint16_t)(tag[0] | (tag[1] << 8));
		uint16_t n = (uint16_t)(tag[2] | (tag[3] << 8));
		uint8_t *data = tag + 12;

		if (id == 17u && n >= 2u) {
			uint8_t before0 = data[0], before1 = data[1];

			data[0] &= (uint8_t)~0x80u;
			data[1] = baud;
			if (data[0] != before0 || data[1] != before1) {
				changed++;
			}
			if (said != NULL && used < room) {
				used += (unsigned)snprintf(said + used, room - used, "tag 17 %02x %02x -> %02x %02x; ",
				    before0, before1, data[0], data[1]);
			}
		} else if (id == 27u && n >= 1u) {
			uint8_t before0 = data[0], before1 = n >= 2u ? data[1] : 0;

			data[0] &= (uint8_t)~0x01u;
			if (n >= 2u) {
				data[1] &= (uint8_t)~0x01u;
			}
			if (data[0] != before0 || (n >= 2u && data[1] != before1)) {
				changed++;
			}
			if (said != NULL && used < room) {
				used += (unsigned)snprintf(said + used, room - used, "tag 27 %02x %02x -> %02x %02x; ",
				    before0, before1, data[0], n >= 2u ? data[1] : 0);
			}
		} else if (id == 161u && n >= 4u) {
			uint32_t before = bt_qca_le32(data), after = before & ~(1u << 17);

			data[2] = (uint8_t)(after >> 16);
			if (after != before) {
				changed++;
			}
			if (said != NULL && used < room) {
				used += (unsigned)snprintf(said + used, room - used, "tag 161 %#x -> %#x; ", before, after);
			}
		} else if (id == 2u && n == 6u && address != NULL) {
			uint8_t before[6];

			memcpy(before, data, 6);
			for (unsigned k = 0; k < 6; k++) {
				data[k] = address[5 - k];
			}
			if (memcmp(before, data, 6) != 0) {
				changed++;
			}
			if (said != NULL && used < room) {
				used += (unsigned)snprintf(said + used, room - used,
				    "tag 2 %02x:%02x:%02x:%02x:%02x:%02x -> %02x:%02x:%02x:%02x:%02x:%02x; ",
				    before[5], before[4], before[3], before[2], before[1], before[0],
				    address[0], address[1], address[2], address[3], address[4], address[5]);
			}
		}
		i += 12u + n;
	}
	return changed;
}

#endif /* BOARD_BT_QCA_H */
