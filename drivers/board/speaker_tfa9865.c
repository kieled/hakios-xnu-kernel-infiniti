/*
 * The speakers: two NXP TFA9865 smart amplifiers on I2C. Their bus, addresses, optional active-low
 * reset pins and the sound's pins are the board's speaker { }; nothing here is touched unless a
 * boot-arg asks for it.
 *
 * Two uses:
 *
 *   speaker_probe=1    reads registers and nothing else: the pins, the power names
 *   speaker_probe=2    ... and asks the amplifiers who they are (I2C, read-only; resets are not pulsed)
 *
 *   hakios_speaker_tfa9865_prepare() and the rest (sys/board/audio.h), for boot-arg sound=3/4 of
 *   board/sound.c: configured from Android's NXP container file (/fw/tfa98xx.cnt, not in this
 *   repository), following the TFA9865 bring-up sequence:
 *
 *     prepare  validates tfa98xx.cnt (header + IEEE 802.3 CRC-32 + bounds), pulses active-low
 *              reset pins if present, verifies chip ID/revision (0x03/0x06, rev low byte 0x65),
 *              runs tfa986x_specific (unlock via 0x0f/0xfb/0xa0/0xa1, 18 default registers,
 *              standby), applies the container's device and speaker-profile bitfields, and leaves
 *              both amplifiers muted (0x51[15:8]=0xff), AMPE=0 and PWDN=1
 *     start    only while the I2S/MI2S bit clock runs: mute on, SBSL=1 (0x01[2]), PWDN=0 (0x00[0]),
 *              polls clock-stable status (0x11[0]==1), enables AMPE=1 (0x00[3]), checks health
 *     volume   stepwise at most 6 dB (12 steps of 0.5 dB on 0x51[15:8]) per hop to `below' eighths
 *              of a dB under 0 dB (0x00 = 0 dB, 0xff = mute)
 *     healthy  reads 0x10 and 0x11: over-temperature, under/over-voltage, high-current, OCP or
 *              clock-unstable triggers an immediate power-down of both amplifiers
 *     stop     fades volume to mute, disables AMPE, applies the TFA9865 power-down quirk when
 *              0x5b[15] and 0x11[3] are set (temporarily setting 0x7c[15:14]=3 around PWDN=1),
 *              verifies AMPE=0/PWDN=1 in 0x00, and applies the container's exit-profile bitfields
 *     quiesce  non-sleeping emergency power-down on exit/panic; restores any interrupted I2C
 *              transaction's pins and either restores saved reset pins or holds reset low on any
 *              amplifier whose I2C power-down could not be confirmed
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/board/audio.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

static vm_offset_t tlmm, cmd_db;
static uint32_t probe_level;
static bool leaving;                    /* on a panic's way out: nothing sleeps, nothing is said but to the loader */

HAKIOS_DEFINE_SAY(!leaving)

#include "mmio.h"
#include "time.h"

#define wait_ms(ms)             hakios_wait_ms((ms), leaving)

/* ---- pins ------------------------------------------------------------------------------------------ */

#define TLMM_PHYS               (hakios_board()->pins.tlmm)
#define HAKIOS_TLMM             tlmm
#include "tlmm.h"

#include "i2c_gpio.h"

static struct i2c_gpio i2c_bus;
#define PIN_SDA                 (i2c_bus.sda)
#define PIN_SCL                 (i2c_bus.scl)

static void
show_pin(unsigned pin, const char *what)
{
	uint32_t cfg = rd(GPIO_CFG(pin)), io = rd(GPIO_IO(pin));

	say("speaker: gpio%u (%s): function %u, pull %u, %u mA, %s, reads %u\n", pin, what, (cfg >> 2) & 15, cfg & 3,
	    (((cfg >> 6) & 7) + 1) * 2, (cfg & CFG_OUTPUT) ? (io & 2 ? "drives high" : "drives low") : "input", io & 1);
}

static void
show_pins(void)
{
	static const char *const sound[4] = { "the sound's bit clock", "the sound's frame sync", "the sound's data in",
		                              "the sound's data out" };

	show_pin(PIN_SDA, "I2C data");
	show_pin(PIN_SCL, "I2C clock");
	for (unsigned i = 0; i < 4; i++) {
		show_pin(hakios_board()->speaker.sound_pin[i], sound[i]);
	}
	for (unsigned i = 0; i < 2; i++) {
		char what[40];

		if (hakios_board()->speaker.reset[i] >= 0) {
			snprintf(what, sizeof(what), "the amplifier %#x's reset", hakios_board()->speaker.address[i]);
			show_pin((unsigned)hakios_board()->speaker.reset[i], what);
		}
		if (hakios_board()->speaker.interrupt[i] >= 0) {
			snprintf(what, sizeof(what), "the amplifier %#x's interrupt", hakios_board()->speaker.address[i]);
			show_pin((unsigned)hakios_board()->speaker.interrupt[i], what);
		}
	}
}

/* ---- I2C by hand ----------------------------------------------------------------------------------- */

static bool powering_down;
static bool hushed;
static volatile bool in_transaction;

static bool
bus_take(void)
{
	unsigned clocks;

	if (i2c_gpio_take(&i2c_bus)) {
		in_transaction = true;
		return true;
	}
	if (powering_down && i2c_gpio_unwedge(&i2c_bus, &clocks)) {
		say("speaker: the I2C bus was held low: an amplifier let go of the data line after %u clocks\n", clocks);
		in_transaction = true;
		return true;
	}
	if (!hushed) {
		say("speaker: the I2C bus is not at rest (gpio%u reads %u, gpio%u reads %u): %s\n", PIN_SDA,
		    i2c_gpio_level(PIN_SDA), PIN_SCL, i2c_gpio_level(PIN_SCL),
		    powering_down ? "nine clocks did not free it" : "not touched");
	}
	return false;
}

static void
bus_give_back(void)
{
	i2c_gpio_give_back(&i2c_bus);
	in_transaction = false;
}

/* A 16-bit big-endian register of an NXP TFA9865 amplifier. Returns false if nobody answers. */
static bool
register_read(uint8_t address, uint8_t reg, uint16_t *value)
{
	bool answered;

	if (!bus_take()) {
		return false;
	}
	i2c_gpio_start(&i2c_bus);
	answered = i2c_gpio_write(&i2c_bus, (uint8_t)(address << 1)) && i2c_gpio_write(&i2c_bus, reg);
	if (answered) {
		i2c_gpio_start(&i2c_bus);
		answered = i2c_gpio_write(&i2c_bus, (uint8_t)(address << 1 | 1));
	}
	if (answered) {
		*value = (uint16_t)(i2c_gpio_read(&i2c_bus, true) << 8);
		*value |= i2c_gpio_read(&i2c_bus, false);
	}
	i2c_gpio_stop(&i2c_bus);
	bus_give_back();
	return answered;
}

static bool
register_write(uint8_t address, uint8_t reg, uint16_t value)
{
	bool answered;

	if (!bus_take()) {
		return false;
	}
	i2c_gpio_start(&i2c_bus);
	answered = i2c_gpio_write(&i2c_bus, (uint8_t)(address << 1)) && i2c_gpio_write(&i2c_bus, reg) &&
	    i2c_gpio_write(&i2c_bus, (uint8_t)(value >> 8)) && i2c_gpio_write(&i2c_bus, (uint8_t)value);
	i2c_gpio_stop(&i2c_bus);
	bus_give_back();
	return answered;
}

/* ---- TFA9865 registers, bitfields and container ---------------------------------------------------- */

#define TFA_SYS_CONTROL0        0x00u
#define TFA_SYS_CONTROL1        0x01u
#define TFA_REV                 0x03u
#define TFA_REV_EXTRA           0x06u
#define TFA_KEY2_PROTECT        0x0fu
#define TFA_STATUS0             0x10u   /* W1C volatile status */
#define TFA_STATUS1             0x11u
#define TFA_STATUS2             0x12u
#define TFA_STATUS3             0x13u   /* W1C volatile status */
#define TFA_VOL_REG             0x51u
#define TFA_BST_CTRL            0x5bu
#define TFA_KEY_PROTECT_A0      0xa0u
#define TFA_KEY_PROTECT_A1      0xa1u
#define TFA_KEY_SEED            0xfbu

/* Bitfield descriptors: (reg << 8) | (pos << 4) | (len - 1) */
#define TFA_BF_PWDN             0x0000u /* 0x00[0] */
#define TFA_BF_AMPE             0x0030u /* 0x00[3] */
#define TFA_BF_SBSL             0x0120u /* 0x01[2] */
#define TFA_BF_CLKS_EN          0x0460u /* 0x04[6] */
#define TFA_BF_CLKS             0x1100u /* 0x11[0] clock stable */
#define TFA_BF_MANSTATE         0x1203u /* 0x12[3:0] */
#define TFA_BF_VOL              0x5187u /* 0x51[15:8] 0.5 dB attenuation steps, 0=0 dB, 0xff=mute */
#define TFA_BF_PDN_QUIRK        0x7ce1u /* 0x7c[15:14] */

#define TFA_STATUS0_OT          (1u << 1)       /* 0 = over-temperature */
#define TFA_STATUS0_UV          (1u << 2)       /* 0 = battery under-voltage */
#define TFA_STATUS0_OV          (1u << 3)       /* 0 = battery over-voltage */
#define TFA_STATUS0_CURR_HIGH   (1u << 4)       /* 1 = current high */
#define TFA_STATUS0_OCP         (1u << 5)       /* 1 = over-current protection */
#define TFA_STATUS1_CLKS        (1u << 0)       /* 1 = clock stable */
#define TFA_STATUS1_PDN_STATE   (1u << 3)

#define TFA_VOL_MUTE            0xffu
#define TFA_VOL_STEP            12u             /* 6 dB (12 x 0.5 dB) per volume hop */
#define TFA_POLL_TRIES          50u             /* 50 x 1 ms */

/* NXP container ("PM", version "3_", subver "01") */
#define CNT_HEADER_SIZE         46u
#define CNT_MAX_SIZE            (256u * 1024u)
#define CNT_DSC_DEVICE          0x00u
#define CNT_DSC_PROFILE         0x01u
#define CNT_DSC_STRING          0x03u
#define CNT_DSC_BITFIELD        0x10u
#define CNT_DSC_MARKER          0x11u

#define MAX_DEV_BFS             96u
#define MAX_PROF_BFS            32u

struct tfa_bf {
	uint16_t field;
	uint16_t value;
};

struct tfa_amp {
	uint8_t address;
	int16_t reset_pin;
	bool reset_saved;
	uint32_t reset_cfg, reset_io;
	char where[20];
	struct tfa_bf dev_bfs[MAX_DEV_BFS];
	unsigned dev_bf_count;
	struct tfa_bf enter_bfs[MAX_PROF_BFS];
	unsigned enter_bf_count;
	struct tfa_bf exit_bfs[MAX_PROF_BFS];
	unsigned exit_bf_count;
	uint16_t volume;                /* current 0.5 dB attenuation (0..255) */
	bool prepared, started;
	bool down_pending;
	unsigned down_tries;
};

static struct tfa_amp amps[2] = {
	{ .reset_pin = -1, .volume = TFA_VOL_MUTE },
	{ .reset_pin = -1, .volume = TFA_VOL_MUTE },
};
static bool broken;

static bool
wired(void)
{
	const struct hakios_board *b = hakios_board();

	if (b->speaker.sda == b->speaker.scl) {
		return false;
	}
	i2c_bus.sda = b->speaker.sda;
	i2c_bus.scl = b->speaker.scl;
	for (unsigned i = 0; i < 2; i++) {
		amps[i].address = b->speaker.address[i];
		amps[i].reset_pin = b->speaker.reset[i];
		snprintf(amps[i].where, sizeof(amps[i].where), "%#x, slot %u", amps[i].address, i);
	}
	return true;
}

static uint16_t
le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | (uint16_t)p[1] << 8);
}

static uint32_t
le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint32_t
crc32_ieee(const uint8_t *data, size_t len)
{
	uint32_t crc = 0xffffffffu;

	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (unsigned b = 0; b < 8; b++) {
			crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
		}
	}
	return ~crc;
}

static bool
cnt_read_string(const uint8_t *cnt, uint32_t size, uint32_t dsc, char *out, size_t out_len)
{
	uint32_t off = dsc & 0xffffffu;
	size_t n = 0;

	if ((dsc >> 24) != CNT_DSC_STRING || off >= size || out_len == 0) {
		return false;
	}
	while (off + n < size && cnt[off + n] != '\0') {
		if (n + 1 >= out_len) {
			return false;
		}
		out[n] = (char)cnt[off + n];
		n++;
	}
	if (off + n >= size) {
		return false;
	}
	out[n] = '\0';
	return true;
}

static bool
cnt_parse_profile(const uint8_t *cnt, uint32_t size, uint32_t poff, struct tfa_amp *a, const char *wanted, bool *matched)
{
	uint16_t plen;
	uint32_t e0;
	char pname[32];
	bool after_marker = false;

	*matched = false;
	if (poff + 4u > size) {
		return false;
	}
	plen = le16(cnt + poff);
	if (plen == 0 || (uint64_t)poff + 4u + (uint64_t)plen * 4u > size) {
		return false;
	}
	e0 = le32(cnt + poff + 4u);
	if (!cnt_read_string(cnt, size, e0, pname, sizeof(pname))) {
		return false;
	}
	if (strcmp(pname, wanted) != 0) {
		return true;
	}
	*matched = true;
	a->enter_bf_count = 0;
	a->exit_bf_count = 0;
	for (uint32_t k = 1; k < plen; k++) {
		uint32_t pe = le32(cnt + poff + 4u + k * 4u);
		uint32_t pt = pe >> 24;
		uint32_t boff = pe & 0xffffffu;

		if (pt == CNT_DSC_MARKER) {
			after_marker = true;
			continue;
		}
		if (pt != CNT_DSC_BITFIELD) {
			continue;
		}
		if (boff + 4u > size) {
			return false;
		}
		if (!after_marker) {
			if (a->enter_bf_count >= MAX_PROF_BFS) {
				say("speaker: profile \"%s\" has too many enter bitfields\n", pname);
				return false;
			}
			a->enter_bfs[a->enter_bf_count].value = le16(cnt + boff);
			a->enter_bfs[a->enter_bf_count].field = le16(cnt + boff + 2u);
			a->enter_bf_count++;
		} else {
			if (a->exit_bf_count >= MAX_PROF_BFS) {
				say("speaker: profile \"%s\" has too many exit bitfields\n", pname);
				return false;
			}
			a->exit_bfs[a->exit_bf_count].value = le16(cnt + boff);
			a->exit_bfs[a->exit_bf_count].field = le16(cnt + boff + 2u);
			a->exit_bf_count++;
		}
	}
	return true;
}

static bool
cnt_parse(const uint8_t *cnt, uint64_t raw_size)
{
	uint32_t hdr_size, expected_crc, actual_crc;
	uint16_t ndev;
	bool found_dev[2] = { false, false };

	if (cnt == NULL || raw_size < CNT_HEADER_SIZE || raw_size > CNT_MAX_SIZE) {
		say("speaker: the configuration file is %llu bytes: not a TFA98xx container\n", raw_size);
		return false;
	}
	if (cnt[0] != 'P' || cnt[1] != 'M' || cnt[2] != '3' || cnt[3] != '_') {
		say("speaker: the configuration file has an unexpected header (%.4s)\n", (const char *)cnt);
		return false;
	}
	hdr_size = le32(cnt + 6u);
	expected_crc = le32(cnt + 10u);
	ndev = le16(cnt + 40u);
	if (hdr_size < CNT_HEADER_SIZE || hdr_size > raw_size) {
		say("speaker: the configuration file size (%u) does not fit in %llu bytes\n", hdr_size, raw_size);
		return false;
	}
	actual_crc = crc32_ieee(cnt + 14u, hdr_size - 14u);
	if (actual_crc != expected_crc) {
		say("speaker: the configuration file CRC mismatch (%#x, header says %#x)\n", actual_crc, expected_crc);
		return false;
	}
	if (ndev == 0 || ndev > 16 || (uint64_t)CNT_HEADER_SIZE + (uint64_t)ndev * 4u > hdr_size) {
		say("speaker: the configuration file device count (%u) is not valid\n", ndev);
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		amps[i].dev_bf_count = 0;
		amps[i].enter_bf_count = 0;
		amps[i].exit_bf_count = 0;
	}
	for (uint16_t d = 0; d < ndev; d++) {
		uint32_t e = le32(cnt + CNT_HEADER_SIZE + (uint32_t)d * 4u);
		uint32_t doff = e & 0xffffffu;
		uint8_t dlen, dev_addr;
		int slot = -1;
		bool matched_primary = false, matched_fallback = false;
		const char *primary_prof;

		if ((e >> 24) != CNT_DSC_DEVICE || doff + 12u > hdr_size) {
			say("speaker: device descriptor %u does not fit\n", d);
			return false;
		}
		dlen = cnt[doff];
		dev_addr = cnt[doff + 2u];
		if ((uint64_t)doff + 12u + (uint64_t)dlen * 4u > hdr_size) {
			say("speaker: device %u entry list overflows container\n", d);
			return false;
		}
		for (unsigned i = 0; i < 2; i++) {
			if (amps[i].address == dev_addr && !found_dev[i]) {
				slot = (int)i;
				break;
			}
		}
		if (slot < 0) {
			continue;
		}
		found_dev[slot] = true;
		primary_prof = (slot == 1) ? "speakerR" : "speaker";
		for (uint8_t j = 0; j < dlen; j++) {
			uint32_t de = le32(cnt + doff + 12u + (uint32_t)j * 4u);
			uint32_t dt = de >> 24;
			uint32_t off = de & 0xffffffu;

			if (dt == CNT_DSC_BITFIELD) {
				if (off + 4u > hdr_size) {
					return false;
				}
				if (amps[slot].dev_bf_count >= MAX_DEV_BFS) {
					say("speaker: device %#x has too many device bitfields\n", dev_addr);
					return false;
				}
				amps[slot].dev_bfs[amps[slot].dev_bf_count].value = le16(cnt + off);
				amps[slot].dev_bfs[amps[slot].dev_bf_count].field = le16(cnt + off + 2u);
				amps[slot].dev_bf_count++;
			} else if (dt == CNT_DSC_PROFILE) {
				bool hit = false;

				if (!matched_primary) {
					if (!cnt_parse_profile(cnt, hdr_size, off, &amps[slot], primary_prof, &hit)) {
						return false;
					}
					if (hit) {
						matched_primary = true;
						continue;
					}
					if (slot == 1 && !matched_fallback) {
						if (!cnt_parse_profile(cnt, hdr_size, off, &amps[slot], "speaker", &hit)) {
							return false;
						}
						if (hit) {
							matched_fallback = true;
						}
					}
				}
			}
		}
		if (!matched_primary && !matched_fallback) {
			say("speaker: no \"%s\" profile for amplifier %s in tfa98xx.cnt\n", primary_prof, amps[slot].where);
			return false;
		}
		say("speaker: the amplifier %s: container has %u device, %u enter and %u exit bitfields\n",
		    amps[slot].where, amps[slot].dev_bf_count, amps[slot].enter_bf_count, amps[slot].exit_bf_count);
	}
	if (!found_dev[0] || !found_dev[1]) {
		say("speaker: tfa98xx.cnt does not cover both amplifiers (%#x, %#x)\n", amps[0].address, amps[1].address);
		return false;
	}
	return true;
}

/* ---- TFA9865 register & bitfield I/O --------------------------------------------------------------- */

static void power_down_now(const char *why);

static bool
is_volatile_w1c(uint8_t reg)
{
	return reg == TFA_STATUS0 || reg == TFA_STATUS3;
}

static bool
is_key_writeonly(uint8_t reg)
{
	return reg == TFA_KEY2_PROTECT || reg == TFA_KEY_PROTECT_A0 || reg == TFA_KEY_PROTECT_A1;
}

static bool
get(struct tfa_amp *a, uint8_t reg, uint16_t *value)
{
	if (!register_read(a->address, reg, value)) {
		say("speaker: the amplifier %s: 0x%02x NOT READ\n", a->where, reg);
		return false;
	}
	return true;
}

static bool
put_raw(struct tfa_amp *a, uint8_t reg, uint16_t value, bool verify)
{
	uint16_t after = 0;

	if (broken) {
		return false;
	}
	if (!register_write(a->address, reg, value)) {
		say("speaker: the amplifier %s: 0x%02x <- 0x%04x NOT ACKNOWLEDGED\n", a->where, reg, value);
		power_down_now("a write was not acknowledged");
		return false;
	}
	if (!verify || is_key_writeonly(reg) || is_volatile_w1c(reg)) {
		return true;
	}
	if (!register_read(a->address, reg, &after)) {
		say("speaker: the amplifier %s: 0x%02x <- 0x%04x, NOT READ BACK\n", a->where, reg, value);
		power_down_now("a register could not be read back");
		return false;
	}
	if (after != value) {
		say("speaker: the amplifier %s: 0x%02x <- 0x%04x, reads 0x%04x: NOT AS WRITTEN\n",
		    a->where, reg, value, after);
		power_down_now("a register did not read back as written");
		return false;
	}
	return true;
}

static uint16_t
bf_mask(uint16_t bf)
{
	unsigned pos = (bf >> 4) & 0xfu;
	unsigned len = (bf & 0xfu) + 1u;
	uint32_t m;

	if (pos >= 16u) {
		return 0;
	}
	if (pos + len > 16u) {
		len = 16u - pos;
	}
	m = ((1u << len) - 1u) << pos;
	return (uint16_t)m;
}

static bool
get_bf(struct tfa_amp *a, uint16_t bf, uint16_t *out)
{
	uint8_t reg = (uint8_t)(bf >> 8);
	unsigned pos = (bf >> 4) & 0xfu;
	uint16_t mask = bf_mask(bf), val = 0;

	if (!get(a, reg, &val)) {
		return false;
	}
	*out = (uint16_t)((val & mask) >> pos);
	return true;
}

static bool
set_bf(struct tfa_amp *a, uint16_t bf, uint16_t value)
{
	uint8_t reg = (uint8_t)(bf >> 8);
	unsigned pos = (bf >> 4) & 0xfu;
	uint16_t mask = bf_mask(bf);
	uint16_t shifted = (uint16_t)(((uint32_t)value << pos) & mask);
	uint16_t cur = 0, next, after = 0;

	if (broken) {
		return false;
	}
	if (is_volatile_w1c(reg)) {
		next = shifted;
	} else {
		if (!get(a, reg, &cur)) {
			power_down_now("a register could not be read for bitfield update");
			return false;
		}
		next = (uint16_t)((cur & ~mask) | shifted);
	}
	if (!register_write(a->address, reg, next)) {
		say("speaker: the amplifier %s: bf 0x%04x (0x%02x <- 0x%04x) NOT ACKNOWLEDGED\n",
		    a->where, bf, reg, next);
		power_down_now("a bitfield write was not acknowledged");
		return false;
	}
	if (is_volatile_w1c(reg) || is_key_writeonly(reg)) {
		return true;
	}
	if (!register_read(a->address, reg, &after)) {
		say("speaker: the amplifier %s: bf 0x%04x (0x%02x <- 0x%04x) NOT READ BACK\n",
		    a->where, bf, reg, next);
		power_down_now("a bitfield write could not be read back");
		return false;
	}
	if ((after & mask) != shifted) {
		say("speaker: the amplifier %s: bf 0x%04x <- %#x (0x%02x <- 0x%04x, reads 0x%04x): DID NOT STICK\n",
		    a->where, bf, value, reg, next, after);
		power_down_now("a bitfield write did not stick");
		return false;
	}
	return true;
}

/* ---- power-down & reset pins ----------------------------------------------------------------------- */

static bool
power_down_one(struct tfa_amp *a)
{
	uint16_t ctrl = 0, after = 0;
	bool down;

	a->down_pending = true;
	a->down_tries++;
	/* best-effort mute first; continue straight to AMPE=0, PWDN=1 even if mute fails */
	(void)register_write(a->address, TFA_VOL_REG, (uint16_t)(TFA_VOL_MUTE << 8));
	if (!register_read(a->address, TFA_SYS_CONTROL0, &ctrl)) {
		ctrl = 0x0001u;
	}
	ctrl = (uint16_t)((ctrl & ~(1u << 3)) | 1u);    /* AMPE=0, PWDN=1 */
	if (!register_write(a->address, TFA_SYS_CONTROL0, ctrl) ||
	    !register_read(a->address, TFA_SYS_CONTROL0, &after)) {
		if (!hushed) {
			say("speaker: the amplifier %s: 0x00 <- 0x%04x NOT ACKNOWLEDGED: NOT KNOWN TO BE POWERED DOWN, to be tried again\n",
			    a->where, ctrl);
		}
		return false;
	}
	down = (after & 0x0009u) == 0x0001u;
	say("speaker: the amplifier %s: 0x00 <- 0x%04x, reads 0x%04x%s\n", a->where, ctrl, after,
	    down ? "" : ": NOT POWERED DOWN, to be tried again");
	if (!down) {
		return false;
	}
	if (a->down_tries > 1) {
		say("speaker: THE AMPLIFIER %s IS POWERED DOWN, at try %u\n", a->where, a->down_tries);
	}
	a->volume = TFA_VOL_MUTE;
	a->down_pending = false;
	a->down_tries = 0;
	a->started = false;
	return true;
}

static void
power_down_now(const char *why)
{
	broken = true;
	say("speaker: %s: BOTH TFA9865 AMPLIFIERS ARE POWERED DOWN AT ONCE (AMPE=0, PWDN=1)\n", why);
	powering_down = true;
	for (unsigned i = 0; i < 2; i++) {
		struct tfa_amp *a = &amps[i];

		if (!a->prepared && !a->started && !a->down_pending) {
			continue;
		}
		(void)power_down_one(a);
	}
	powering_down = false;
}

static void
power_down_again(void)
{
	powering_down = true;
	for (unsigned i = 0; i < 2; i++) {
		struct tfa_amp *a = &amps[i];

		if (!a->down_pending) {
			continue;
		}
		hushed = a->down_tries >= 3;
		(void)power_down_one(a);
	}
	hushed = false;
	powering_down = false;
}

static void
reset_pins_pulse(void)
{
	bool any = false;

	for (unsigned i = 0; i < 2; i++) {
		if (amps[i].reset_pin < 0) {
			continue;
		}
		if (!amps[i].reset_saved) {
			amps[i].reset_cfg = rd(GPIO_CFG((unsigned)amps[i].reset_pin));
			amps[i].reset_io = rd(GPIO_IO((unsigned)amps[i].reset_pin));
			amps[i].reset_saved = true;
		}
		gpio_output((unsigned)amps[i].reset_pin, false, PULL_DOWN, 2);
		any = true;
	}
	if (!any) {
		return;
	}
	wait_ms(5);
	for (unsigned i = 0; i < 2; i++) {
		if (amps[i].reset_pin >= 0) {
			gpio_output((unsigned)amps[i].reset_pin, true, PULL_DOWN, 2);
		}
	}
	wait_ms(5);
}

static void
reset_pins_restore(bool force_low_on_pending)
{
	for (unsigned i = 0; i < 2; i++) {
		if (!amps[i].reset_saved || amps[i].reset_pin < 0) {
			continue;
		}
		if (force_low_on_pending && amps[i].down_pending) {
			say("speaker: holding gpio%d LOW to force hardware silence on amplifier %s\n",
			    amps[i].reset_pin, amps[i].where);
			gpio_output((unsigned)amps[i].reset_pin, false, PULL_DOWN, 2);
			continue;
		}
		wr(GPIO_IO((unsigned)amps[i].reset_pin), amps[i].reset_io & 2u);
		wr(GPIO_CFG((unsigned)amps[i].reset_pin), amps[i].reset_cfg);
		amps[i].reset_saved = false;
	}
}

/* ---- TFA9865 initialization & lifecycle ------------------------------------------------------------ */

static const struct {
	uint8_t reg;
	uint16_t val;
} tfa986x_defaults[] = {
	{ 0x00, 0xf241 }, { 0x02, 0x0628 }, { 0x50, 0xc000 }, { 0x5a, 0x5f4c },
	{ 0x5b, 0x74e2 }, { 0x5c, 0x302b }, { 0x5f, 0x00a0 }, { 0x62, 0x05c4 },
	{ 0x63, 0x80d4 }, { 0x67, 0x0066 }, { 0x68, 0x0820 }, { 0x74, 0x60f0 },
	{ 0x75, 0x0e00 }, { 0x78, 0x0001 }, { 0x7c, 0x10f2 }, { 0xcf, 0x2cd7 },
	{ 0xd7, 0x1000 }, { 0xdd, 0x0036 },
};

static bool
tfa986x_specific(struct tfa_amp *a)
{
	uint16_t state = 0, seed = 0;
	unsigned tries;

	if (!set_bf(a, TFA_BF_PWDN, 0) || !set_bf(a, TFA_BF_CLKS_EN, 0)) {
		return false;
	}
	for (tries = 0; tries < TFA_POLL_TRIES; tries++) {
		if (!get_bf(a, TFA_BF_MANSTATE, &state)) {
			power_down_now("MANSTATE could not be read");
			return false;
		}
		if (state == 1u) {
			break;
		}
		wait_ms(1);
	}
	if (tries == TFA_POLL_TRIES) {
		say("speaker: the amplifier %s: MANSTATE stayed %#x waiting for init\n", a->where, state);
		power_down_now("TFA9865 did not enter init state");
		return false;
	}
	/* Unlock protected register space (0x0f / 0xfb / 0xa0 / 0xa1). */
	if (!put_raw(a, TFA_KEY2_PROTECT, 0x5a6bu, false) ||
	    !get(a, TFA_KEY_SEED, &seed)) {
		if (!broken) {
			power_down_now("key seed register 0xfb could not be read");
		}
		return false;
	}
	if (!put_raw(a, TFA_KEY_PROTECT_A0, (uint16_t)(seed ^ 0x005au), false) ||
	    !put_raw(a, TFA_KEY2_PROTECT, 0x5a6bu, false) ||
	    !put_raw(a, TFA_KEY_PROTECT_A1, 0x005au, false) ||
	    !put_raw(a, TFA_KEY2_PROTECT, 0x0000u, false)) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(tfa986x_defaults) / sizeof(tfa986x_defaults[0]); i++) {
		if (!put_raw(a, tfa986x_defaults[i].reg, tfa986x_defaults[i].val, true)) {
			return false;
		}
	}
	if (!set_bf(a, TFA_BF_PWDN, 1)) {
		return false;
	}
	for (tries = 0; tries < TFA_POLL_TRIES; tries++) {
		if (!get_bf(a, TFA_BF_MANSTATE, &state)) {
			power_down_now("MANSTATE could not be read");
			return false;
		}
		if (state == 0u) {
			break;
		}
		wait_ms(1);
	}
	if (tries == TFA_POLL_TRIES) {
		say("speaker: the amplifier %s: MANSTATE stayed %#x waiting for standby\n", a->where, state);
		power_down_now("TFA9865 did not enter standby");
		return false;
	}
	return set_bf(a, TFA_BF_CLKS_EN, 1);
}

static bool
faulty(struct tfa_amp *a, uint16_t *r10, uint16_t *r11)
{
	if (!get(a, TFA_STATUS0, r10) || !get(a, TFA_STATUS1, r11)) {
		*r10 = 0x0000u;
		*r11 = 0x0000u;
		return true;
	}
	if (!(*r10 & TFA_STATUS0_OT) || !(*r10 & TFA_STATUS0_UV) || !(*r10 & TFA_STATUS0_OV) ||
	    (*r10 & TFA_STATUS0_CURR_HIGH) || (*r10 & TFA_STATUS0_OCP) || !(*r11 & TFA_STATUS1_CLKS)) {
		return true;
	}
	return false;
}

static uint16_t
tfa_rev_decode(uint16_t r3, uint16_t r6)
{
	return (uint16_t)((r6 & 0xf000u) | (r3 & 0x00ffu) | ((((r6 >> 2) & 0x0300u) + 0x0a00u) & 0x0f00u));
}

static bool
set_volume_one(struct tfa_amp *a, uint16_t vol)
{
	if (vol > TFA_VOL_MUTE) {
		vol = TFA_VOL_MUTE;
	}
	if (broken || !set_bf(a, TFA_BF_VOL, vol)) {
		return false;
	}
	a->volume = vol;
	return true;
}

bool
hakios_speaker_tfa9865_prepare(const uint8_t *cnt, uint64_t size)
{
	if (!hakios_board_has(HAKIOS_HAS_SPEAKER_TFA9865) || hakios_board()->pins.tlmm == 0) {
		say("speaker: not on this board: its board.dts lists no \"speaker-tfa9865\", or its SoC file has no pins { }\n");
		return false;
	}
	if (!wired()) {
		say("speaker: the board file does not say which pins the amplifiers are on (speaker { })\n");
		return false;
	}
	if (tlmm == 0) {
		tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	}
	broken = false;
	for (unsigned i = 0; i < 2; i++) {
		amps[i].prepared = false;
		amps[i].started = false;
		amps[i].down_pending = false;
		amps[i].down_tries = 0;
		amps[i].volume = TFA_VOL_MUTE;
	}
	say("speaker: preparing TFA9865 amplifiers from tfa98xx.cnt; pins as found:\n");
	show_pins();
	if (!cnt_parse(cnt, size)) {
		return false;
	}
	reset_pins_pulse();
	for (unsigned i = 0; i < 2; i++) {
		struct tfa_amp *a = &amps[i];
		uint16_t r3 = 0, r6 = 0, rev;

		if (!get(a, TFA_REV, &r3) || !get(a, TFA_REV_EXTRA, &r6)) {
			say("speaker: nobody at I2C address %#x: not powered, or not there\n", a->address);
			power_down_now("a TFA9865 amplifier does not answer");
			reset_pins_restore(true);
			return false;
		}
		rev = tfa_rev_decode(r3, r6);
		say("speaker: the amplifier %s: reg03=0x%04x reg06=0x%04x -> rev 0x%04x\n", a->where, r3, r6, rev);
		if ((r3 & 0xff00u) != 0x9800u || (rev & 0x00ffu) != 0x0065u) {
			say("speaker: the amplifier %s is not a TFA9865 (rev 0x%04x)\n", a->where, rev);
			power_down_now("unexpected TFA chip ID");
			reset_pins_restore(true);
			return false;
		}
		a->prepared = true;
		if (!tfa986x_specific(a)) {
			reset_pins_restore(true);
			return false;
		}
		for (unsigned b = 0; b < a->dev_bf_count; b++) {
			if (!set_bf(a, a->dev_bfs[b].field, a->dev_bfs[b].value)) {
				reset_pins_restore(true);
				return false;
			}
		}
		for (unsigned b = 0; b < a->enter_bf_count; b++) {
			if (!set_bf(a, a->enter_bfs[b].field, a->enter_bfs[b].value)) {
				reset_pins_restore(true);
				return false;
			}
		}
		if (!set_volume_one(a, TFA_VOL_MUTE) || !set_bf(a, TFA_BF_AMPE, 0) || !set_bf(a, TFA_BF_PWDN, 1)) {
			reset_pins_restore(true);
			return false;
		}
	}
	say("speaker: BOTH TFA9865 AMPLIFIERS ARE CONFIGURED from tfa98xx.cnt: powered down, muted\n");
	return true;
}

bool
hakios_speaker_tfa9865_start(void)
{
	if (broken || !amps[0].prepared || !amps[1].prepared) {
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		struct tfa_amp *a = &amps[i];
		uint16_t clks = 0, r10 = 0, r11 = 0;
		unsigned tries;

		say("speaker: the amplifier %s: starting (SBSL=1, PWDN=0)\n", a->where);
		a->started = true;
		if (!set_volume_one(a, TFA_VOL_MUTE) || !set_bf(a, TFA_BF_SBSL, 1) || !set_bf(a, TFA_BF_PWDN, 0)) {
			return false;
		}
		for (tries = 0; tries < TFA_POLL_TRIES; tries++) {
			if (!get_bf(a, TFA_BF_CLKS, &clks)) {
				power_down_now("clock-stable status could not be read");
				return false;
			}
			if (clks == 1u) {
				break;
			}
			wait_ms(1);
		}
		if (tries == TFA_POLL_TRIES) {
			say("speaker: the amplifier %s: clock did not become stable (0x11[0] == 0)\n", a->where);
			power_down_now("TFA9865 clock not stable");
			return false;
		}
		if (!set_bf(a, TFA_BF_AMPE, 1)) {
			return false;
		}
		if (faulty(a, &r10, &r11)) {
			say("speaker: the amplifier %s: fault after start (0x10=0x%04x, 0x11=0x%04x)\n", a->where, r10, r11);
			power_down_now("a TFA9865 reports a fault");
			return false;
		}
		say("speaker: THE AMPLIFIER %s RUNS, muted (0x10=0x%04x, 0x11=0x%04x)\n", a->where, r10, r11);
	}
	return true;
}

bool
hakios_speaker_tfa9865_volume(uint32_t below, uint32_t step_ms)
{
	uint32_t target = (below + 2u) / 4u;    /* eighths of a dB -> half-dB steps (rounded) */
	uint16_t r10, r11;

	if (target > TFA_VOL_MUTE) {
		target = TFA_VOL_MUTE;
	}
	for (unsigned i = 0; i < 2; i++) {
		if (broken || !amps[i].started) {
			return false;
		}
		say("speaker: the amplifier %s: volume to -%u.%u dB (reg 0x51[15:8]=0x%02x), up to 6 dB per %u ms\n",
		    amps[i].where, target / 2u, (target & 1u) * 5u, target, step_ms);
	}
	for (;;) {
		bool moved = false;

		for (unsigned i = 0; i < 2; i++) {
			struct tfa_amp *a = &amps[i];
			uint32_t next;

			if (a->volume == target) {
				continue;
			}
			if (a->volume > target) {
				next = (a->volume - target > TFA_VOL_STEP) ? (uint32_t)a->volume - TFA_VOL_STEP : target;
			} else {
				next = (target - a->volume > TFA_VOL_STEP) ? (uint32_t)a->volume + TFA_VOL_STEP : target;
			}
			if (!set_volume_one(a, (uint16_t)next)) {
				return false;
			}
			if (step_ms >= 10 && faulty(a, &r10, &r11)) {
				say("speaker: the amplifier %s: fault during fade (0x10=0x%04x, 0x11=0x%04x)\n",
				    a->where, r10, r11);
				power_down_now("a TFA9865 reports a fault");
				return false;
			}
			moved = true;
		}
		if (!moved) {
			break;
		}
		if (step_ms) {
			wait_ms(step_ms);
		}
	}
	return hakios_speaker_tfa9865_healthy();
}

bool
hakios_speaker_tfa9865_healthy(void)
{
	for (unsigned i = 0; i < 2; i++) {
		struct tfa_amp *a = &amps[i];
		uint16_t r10, r11;

		if (broken) {
			return false;
		}
		if (!a->started) {
			continue;
		}
		if (faulty(a, &r10, &r11)) {
			say("speaker: the amplifier %s: fault (0x10=0x%04x, 0x11=0x%04x)\n", a->where, r10, r11);
			power_down_now("a TFA9865 reports a fault");
			return false;
		}
	}
	return true;
}

/*
 * TFA9865 relies on DSP speaker protection (tfa_container / TFADSP) rather than a host register
 * temperature/vbat attenuation table; verify status health here and return 0 extra attenuation.
 */
uint32_t
hakios_speaker_tfa9865_monitor(bool tell)
{
	for (unsigned i = 0; i < 2; i++) {
		struct tfa_amp *a = &amps[i];
		uint16_t r10, r11;

		if (broken || !a->started) {
			continue;
		}
		if (faulty(a, &r10, &r11)) {
			say("speaker: the amplifier %s: monitor fault (0x10=0x%04x, 0x11=0x%04x)\n", a->where, r10, r11);
			power_down_now("a TFA9865 reports a fault");
			return 0;
		}
		if (tell) {
			say("speaker: the amplifier %s: healthy (0x10=0x%04x, 0x11=0x%04x, vol 0x%02x)\n",
			    a->where, r10, r11, a->volume);
		}
	}
	return 0;
}

void
hakios_speaker_tfa9865_stop(void)
{
	if (broken) {
		power_down_again();
		reset_pins_restore(true);
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		struct tfa_amp *a = &amps[i];
		uint16_t r5b = 0, r11 = 0, r00 = 0;

		if (!a->started) {
			continue;
		}
		say("speaker: stopping TFA9865 amplifier %s\n", a->where);
		while (a->volume < TFA_VOL_MUTE) {
			uint16_t next = (uint16_t)(a->volume + TFA_VOL_STEP > TFA_VOL_MUTE ?
			    TFA_VOL_MUTE : a->volume + TFA_VOL_STEP);

			if (!set_volume_one(a, next)) {
				reset_pins_restore(true);
				return;
			}
			wait_ms(1);
		}
		if (!set_bf(a, TFA_BF_AMPE, 0)) {
			reset_pins_restore(true);
			return;
		}
		if (!get(a, TFA_BST_CTRL, &r5b) || !get(a, TFA_STATUS1, &r11)) {
			power_down_now("stop status registers could not be read");
			reset_pins_restore(true);
			return;
		}
		if ((r5b & 0x8000u) != 0 && (r11 & TFA_STATUS1_PDN_STATE) != 0) {
			uint16_t saved_q = 0;

			if (!get_bf(a, TFA_BF_PDN_QUIRK, &saved_q) ||
			    !set_bf(a, TFA_BF_PDN_QUIRK, 3u) ||
			    !set_bf(a, TFA_BF_PWDN, 1u) ||
			    !set_bf(a, TFA_BF_PDN_QUIRK, saved_q)) {
				reset_pins_restore(true);
				return;
			}
		} else {
			if (!set_bf(a, TFA_BF_PWDN, 1u)) {
				reset_pins_restore(true);
				return;
			}
		}
		if (!get(a, TFA_SYS_CONTROL0, &r00) || (r00 & 0x0009u) != 0x0001u) {
			say("speaker: the amplifier %s: 0x00=0x%04x after power-down\n", a->where, r00);
			power_down_now("TFA9865 did not confirm power-down");
			reset_pins_restore(true);
			return;
		}
		for (unsigned b = 0; b < a->exit_bf_count; b++) {
			if (!set_bf(a, a->exit_bfs[b].field, a->exit_bfs[b].value)) {
				reset_pins_restore(true);
				return;
			}
		}
		a->started = false;
		say("speaker: THE AMPLIFIER %s IS POWERED DOWN\n", a->where);
	}
	reset_pins_restore(false);
}

void
hakios_speaker_tfa9865_quiesce(void)
{
	bool any = false, any_reset = false, interrupted;
	struct i2c_gpio as_found;

	for (unsigned i = 0; i < 2; i++) {
		any |= amps[i].started || amps[i].down_pending;
		any_reset |= amps[i].reset_saved;
	}
	if ((!any && !any_reset) || tlmm == 0) {
		return;
	}
	leaving = true;
	hushed = false;
	interrupted = in_transaction;
	as_found = i2c_bus;
	if (any) {
		power_down_now("the kernel is on its way out");
	}
	if (interrupted) {
		i2c_gpio_give_back(&as_found);
		in_transaction = false;
	}
	reset_pins_restore(true);
}

/* ---- speaker_probe=N: read-only inspection --------------------------------------------------------- */

static void
show_amplifiers(void)
{
	static const struct {
		uint8_t reg;
		const char *name;
	} regs[] = {
		{ TFA_SYS_CONTROL0, "sys_control0" },
		{ TFA_STATUS0, "status0" },
		{ TFA_STATUS1, "status1" },
		{ TFA_VOL_REG, "volume" },
	};

	for (unsigned i = 0; i < 2; i++) {
		uint16_t r3 = 0, r6 = 0, val = 0;

		if (!register_read(amps[i].address, TFA_REV, &r3)) {
			say("speaker: nobody at I2C address %#x: not powered, or not there\n", amps[i].address);
			continue;
		}
		(void)register_read(amps[i].address, TFA_REV_EXTRA, &r6);
		say("speaker: the amplifier %s is there: reg03=0x%04x reg06=0x%04x (rev 0x%04x%s)\n",
		    amps[i].where, r3, r6, tfa_rev_decode(r3, r6),
		    ((r3 & 0xff00u) == 0x9800u && (tfa_rev_decode(r3, r6) & 0xffu) == 0x65u) ? ", TFA9865" : "");
		for (unsigned r = 0; r < sizeof(regs) / sizeof(regs[0]); r++) {
			if (register_read(amps[i].address, regs[r].reg, &val)) {
				say("speaker:   register 0x%02x (%s) = 0x%04x\n", regs[r].reg, regs[r].name, val);
			}
		}
	}
}

#define CMD_DB_PHYS             (hakios_board()->rpmh.cmd_db)
#define CMD_DB_SIZE             (hakios_board()->rpmh.cmd_db_size)
#include "cmd_db.h"

static void
show_power(void)
{
	static const char *const supplies[] = { "lcx.lvl", "lmx.lvl", "cx.lvl", "mx.lvl", "xo.lvl" };
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;

	for (unsigned i = 0; i < sizeof(supplies) / sizeof(supplies[0]); i++) {
		uint32_t address = hakios_cmd_db_address(db, CMD_DB_SIZE, supplies[i]);

		if (address) {
			say("speaker: supply \"%s\" can be asked for at RPMh address %#x\n", supplies[i], address);
		} else {
			say("speaker: no supply \"%s\" in the command database\n", supplies[i]);
		}
	}
}

static void
probe_thread(__unused void *parameter, __unused wait_result_t result)
{
	if (tlmm == 0) {
		tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	}
	cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	say("speaker: a look at the phone's TFA9865 sound hardware (level %u; nothing is switched on)\n", probe_level);
	show_pins();
	show_power();
	if (probe_level >= 2) {
		show_amplifiers();
	}
	say("speaker: done\n");
	thread_terminate(current_thread());
}

void
hakios_speaker_tfa9865_init(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("speaker_probe", &probe_level, sizeof(probe_level)) || probe_level == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_SPEAKER_TFA9865)) {
		say("speaker: disabled: this board's board.dts lists no \"speaker-tfa9865\"\n");
		probe_level = 0;
		return;
	}
	if (hakios_board()->pins.tlmm == 0 || hakios_board()->rpmh.cmd_db == 0) {
		say("speaker: disabled: the SoC file does not say where the pins and RPMh are (pins { }, rpmh { })\n");
		probe_level = 0;
		return;
	}
	if (!wired()) {
		say("speaker: disabled: the board file does not say which pins the amplifiers are on (speaker { })\n");
		probe_level = 0;
		return;
	}
	if (kernel_thread_start(probe_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
