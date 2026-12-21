/*
 * The NXP TFA9865 speaker amplifiers' driver itself (drivers/board/speaker_tfa9865.c), run as a
 * host program against the model of the SoC's pins with two amplifiers on them
 * (i2c_device_model.h: two addresses, 16-bit big-endian registers) and a command database
 * (cmd_db_image.h). What is tested: speaker_probe=1/2 (read-only, resets untouched); container
 * header, CRC-32, truncation and missing-device checks; prepare (reset pulse, rev decode, key2
 * unlock, 18 defaults, container dev+profile bitfields, muted standby); start (delayed CLKS
 * polling, AMPE=1); stepwise volume (<= 6 dB per hop); fault detection powering down both
 * amplifiers at once; stop (0x5b[15] & 0x11[3] power-down quirk, exit bitfields, reset restore);
 * and quiesce holding reset low if I2C power-down cannot be confirmed.
 *
 *   speaker_tfa9865_test SCENARIO     one scenario a process
 */
#include <unistd.h>

#include "fakekernel.h"

static unsigned sda_pin = 80, scl_pin = 83, first_address = 0x34;
#define I2C_DEVICE_SDA          sda_pin
#define I2C_DEVICE_SCL          scl_pin
#define I2C_DEVICE_ADDRESS      first_address
#include "i2c_device_model.h"
#include "cmd_db_image.h"

extern char log_text[];

#define AS_FOUND                (1u << 2 | 3u)
#define RESET_PIN_0             2u
#define RESET_PIN_1             160u
#define RESET_AS_FOUND_CFG      (0x200u | 0x40u)        /* output, 4 mA, no pull */
#define RESET_AS_FOUND_IO       2u                      /* driving high */

uint32_t
hakios_test_rd(vm_offset_t address)
{
	i2c_device_looked_at(address);
	return tlmm_model_rd(address);
}

static unsigned reset_low_seen[2], reset_high_after_low[2];

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	tlmm_model_wr(address, value);
	if (address == model.base + 0x1000u * RESET_PIN_0 + 4) {
		if (!(value & 2u)) {
			reset_low_seen[0]++;
		} else if (reset_low_seen[0] > 0) {
			reset_high_after_low[0]++;
		}
	}
	if (address == model.base + 0x1000u * RESET_PIN_1 + 4) {
		if (!(value & 2u)) {
			reset_low_seen[1]++;
		} else if (reset_low_seen[1] > 0) {
			reset_high_after_low[1]++;
		}
	}
}

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }
vm_offset_t ml_io_map_wcomb(vm_offset_t phys __unused, vm_size_t size __unused) { return (vm_offset_t)&image; }

/* ---- TFA9865 register model (two amplifiers: 0x34 and 0x35) ---------------------------------------- */

static unsigned writes_into[2];
static bool reg_written[2][256];
static uint16_t unlock_a0[2], unlock_a1[2];
static unsigned unlock_key2_writes[2];
static bool simulate_pdn_quirk;
static unsigned pdn_quirk_set[2], pdn_quirk_cleared[2];
static bool force_deaf[2];
static int last_vol[2] = { -1, -1 }, min_vol[2] = { 255, 255 };
static int max_vol_step;
static uint8_t reg_high[2][256];

static uint16_t
tfa_rd16(uint8_t *bank, uint8_t reg)
{
	return (uint16_t)((uint16_t)bank[reg * 2] << 8 | bank[reg * 2 + 1]);
}

static void
tfa_wr16(uint8_t *bank, uint8_t reg, uint16_t val)
{
	bank[reg * 2] = (uint8_t)(val >> 8);
	bank[reg * 2 + 1] = (uint8_t)val;
}

static void
tfa_written(uint16_t index, uint8_t value)
{
	unsigned which = device.bank == device.reg_b;
	uint8_t reg = (uint8_t)(index / 2u);

	writes_into[which]++;
	if ((index & 1) == 0) {
		reg_high[which][reg] = value;
		if (!force_deaf[which]) {
			device.bank[index] = value;
		}
		return;
	}
	uint16_t word = (uint16_t)((uint16_t)reg_high[which][reg] << 8 | value);

	reg_written[which][reg] = true;
	if (force_deaf[which]) {
		return;
	}
	tfa_wr16(device.bank, reg, word);
	if (reg == 0x0f) {
		unlock_key2_writes[which]++;
	} else if (reg == 0xa0) {
		unlock_a0[which] = word;
	} else if (reg == 0xa1) {
		unlock_a1[which] = word;
	} else if (reg == 0x00) {
		/* PWDN (bit 0) controls MANSTATE in 0x12[3:0] */
		if (word & 1u) {
			tfa_wr16(device.bank, 0x12, 0x0000u);
		} else {
			tfa_wr16(device.bank, 0x12, 0x0001u);
		}
		if (simulate_pdn_quirk && (word & 1u)) {
			if ((tfa_rd16(device.bank, 0x7c) >> 14) == 3u) {
				pdn_quirk_set[which]++;
			}
		}
	} else if (reg == 0x7c) {
		if (simulate_pdn_quirk && pdn_quirk_set[which] > 0 && ((word >> 14) == 0u)) {
			pdn_quirk_cleared[which]++;
		}
	} else if (reg == 0x51) {
		int vol = (int)(word >> 8);

		if (last_vol[which] >= 0 && abs(vol - last_vol[which]) > max_vol_step) {
			max_vol_step = abs(vol - last_vol[which]);
		}
		if (vol < min_vol[which]) {
			min_vol[which] = vol;
		}
		last_vol[which] = vol;
	}
}

#pragma GCC diagnostic ignored "-Wformat"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#define get tfa_get
#define put tfa_put
#include "board/speaker_tfa9865.c"
#undef get
#undef put

static struct hakios_board tfa_board;

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)
#define WAIT_FOR(cond, ms) do { for (int waited = 0; !(cond) && waited < (ms); waited += 5) usleep(5000); } while (0)

static void
setup_phone(void)
{
	static const struct resource supplies[] = {
		{ "lcx.lvl", 0x30000, NULL, 0 }, { "lmx.lvl", 0x30010, NULL, 0 },
		{ "cx.lvl", 0x30020, NULL, 0 }, { "mx.lvl", 0x30030, NULL, 0 },
	};

	board = "phone-keys";
	tfa_board = *hakios_board();
	tfa_board.features &= ~HAKIOS_HAS_SPEAKER_AW88261;
	tfa_board.features |= HAKIOS_HAS_SPEAKER_TFA9865;
	tfa_board.speaker.sda = (uint16_t)sda_pin;
	tfa_board.speaker.scl = (uint16_t)scl_pin;
	tfa_board.speaker.address[0] = 0x34;
	tfa_board.speaker.address[1] = 0x35;
	tfa_board.speaker.interrupt[0] = -1;
	tfa_board.speaker.interrupt[1] = -1;
	tfa_board.speaker.reset[0] = (int16_t)RESET_PIN_0;
	tfa_board.speaker.reset[1] = (int16_t)RESET_PIN_1;
	tfa_board.speaker.sound_pin[0] = 122;
	tfa_board.speaker.sound_pin[1] = 125;
	tfa_board.speaker.sound_pin[2] = 123;
	tfa_board.speaker.sound_pin[3] = 124;
	tfa_board.speaker.sound_function = 1;
	tfa_board.speaker.tdm = 0;
	found = &tfa_board;

	fake_delay_divisor = 10;
	tlmm_model_at(tfa_board.pins.tlmm);
	device.address_b = 0x35;
	model.after_write = changed;
	model.cfg[I2C_DEVICE_SDA] = model.cfg[I2C_DEVICE_SCL] = AS_FOUND;
	model.cfg[RESET_PIN_0] = model.cfg[RESET_PIN_1] = RESET_AS_FOUND_CFG;
	model.io[RESET_PIN_0] = model.io[RESET_PIN_1] = RESET_AS_FOUND_IO;
	device.wide = true;
	device.written16 = tfa_written;
	for (unsigned i = 0; i < 2; i++) {
		uint8_t *bank = i == 0 ? device.reg : device.reg_b;

		tfa_wr16(bank, 0x00, 0x0001u);  /* PWDN=1, AMPE=0 */
		tfa_wr16(bank, 0x01, 0x0000u);
		tfa_wr16(bank, 0x03, 0x9865u);  /* rev low byte 0x65, high 0x98 */
		tfa_wr16(bank, 0x06, 0x3000u);  /* rev decode -> 0x3a65 */
		tfa_wr16(bank, 0x10, 0x000eu);  /* OT=1, UV=1, OV=1, CURR_HIGH=0, OCP=0 */
		tfa_wr16(bank, 0x11, 0x0001u);  /* CLKS=1 */
		tfa_wr16(bank, 0x12, 0x0000u);  /* MANSTATE=0 */
		tfa_wr16(bank, 0x51, 0xff00u);  /* muted */
		tfa_wr16(bank, 0xfb, 0x1234u);  /* key seed */
	}
	lines();
	device.was_sda = device.was_scl = true;
	empty();
	slave(0, CMD_DB_ARC, supplies, sizeof(supplies) / sizeof(supplies[0]));
}

/* ---- Build a valid synthetic PM3_01 container image ------------------------------------------------ */

static void
put16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void
put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static size_t
build_container(uint8_t *buf, size_t cap, bool include_second_dev)
{
	memset(buf, 0, cap);
	/* Header: 46 bytes */
	buf[0] = 'P'; buf[1] = 'M';
	buf[2] = '3'; buf[3] = '_';
	buf[4] = '0'; buf[5] = '1';
	/* [6..9] = total size, [10..13] = CRC-32 over [14..size) */
	put16(buf + 40, include_second_dev ? 2u : 1u);  /* ndev */
	put16(buf + 42, include_second_dev ? 2u : 1u);  /* nprof */

	uint32_t off = CNT_HEADER_SIZE;
	uint32_t dsc_pos = off;
	uint32_t ndev = include_second_dev ? 2u : 1u;

	off += ndev * 4u;

	/* Strings */
	uint32_t str_dev0 = off;
	memcpy(buf + off, "left", 5); off += 5;
	uint32_t str_dev1 = off;
	memcpy(buf + off, "right", 6); off += 6;
	uint32_t str_prof0 = off;
	memcpy(buf + off, "speaker", 8); off += 8;
	uint32_t str_prof1 = off;
	memcpy(buf + off, "speakerR", 9); off += 9;

	/* Profile 0 ("speaker"): 4B header + name + 1 enter bf + marker + 1 exit bf */
	uint32_t bf_area = off + 240u;
	uint32_t bf_cur = bf_area;
	uint32_t bf_dev0 = bf_cur; put16(buf + bf_cur, 0x000au); put16(buf + bf_cur + 2, 0x2203u); bf_cur += 4;
	uint32_t bf_dev1 = bf_cur; put16(buf + bf_cur, 0x000bu); put16(buf + bf_cur + 2, 0x2203u); bf_cur += 4;
	uint32_t bf_ent0 = bf_cur; put16(buf + bf_cur, 0x0005u); put16(buf + bf_cur + 2, 0x2303u); bf_cur += 4;
	uint32_t bf_ext0 = bf_cur; put16(buf + bf_cur, 0x0001u); put16(buf + bf_cur + 2, 0x2303u); bf_cur += 4;
	uint32_t bf_ent1 = bf_cur; put16(buf + bf_cur, 0x0006u); put16(buf + bf_cur + 2, 0x2303u); bf_cur += 4;
	uint32_t bf_ext1 = bf_cur; put16(buf + bf_cur, 0x0002u); put16(buf + bf_cur + 2, 0x2303u); bf_cur += 4;

	uint32_t prof0_off = off;
	put16(buf + off, 4u); off += 4;
	put32(buf + off, (CNT_DSC_STRING << 24) | str_prof0); off += 4;
	put32(buf + off, (CNT_DSC_BITFIELD << 24) | bf_ent0); off += 4;
	put32(buf + off, (CNT_DSC_MARKER << 24)); off += 4;
	put32(buf + off, (CNT_DSC_BITFIELD << 24) | bf_ext0); off += 4;

	uint32_t prof1_off = off;
	if (include_second_dev) {
		put16(buf + off, 4u); off += 4;
		put32(buf + off, (CNT_DSC_STRING << 24) | str_prof1); off += 4;
		put32(buf + off, (CNT_DSC_BITFIELD << 24) | bf_ent1); off += 4;
		put32(buf + off, (CNT_DSC_MARKER << 24)); off += 4;
		put32(buf + off, (CNT_DSC_BITFIELD << 24) | bf_ext1); off += 4;
	}

	/* Device 0 (addr 0x34): 12B header + 2 entries */
	uint32_t dev0_off = off;
	buf[off] = 2u;                  /* dlen = 2 entries */
	buf[off + 2] = 0x34u;           /* I2C addr */
	put32(buf + off + 8, (CNT_DSC_STRING << 24) | str_dev0);
	put32(buf + off + 12, (CNT_DSC_BITFIELD << 24) | bf_dev0);
	put32(buf + off + 16, (CNT_DSC_PROFILE << 24) | prof0_off);
	off += 20;

	uint32_t dev1_off = off;
	if (include_second_dev) {
		buf[off] = 2u;
		buf[off + 2] = 0x35u;
		put32(buf + off + 8, (CNT_DSC_STRING << 24) | str_dev1);
		put32(buf + off + 12, (CNT_DSC_BITFIELD << 24) | bf_dev1);
		put32(buf + off + 16, (CNT_DSC_PROFILE << 24) | prof1_off);
		off += 20;
	}

	/* Fill root device descriptors */
	put32(buf + dsc_pos, (CNT_DSC_DEVICE << 24) | dev0_off);
	if (include_second_dev) {
		put32(buf + dsc_pos + 4, (CNT_DSC_DEVICE << 24) | dev1_off);
	}

	uint32_t total = bf_cur;
	put32(buf + 6, total);
	put32(buf + 10, crc32_ieee(buf + 14, total - 14));
	return total;
}

/* ---- scenarios ------------------------------------------------------------------------------------- */

static void
probe_level_1_reads_only(void)
{
	setup_phone();
	boot_args = "speaker_probe=1";
	hakios_speaker_tfa9865_init();
	WAIT_FOR(logged("speaker: done"), 2000);
	CHECK(logged("speaker: done"), "probe finished: %s", log_text);
	CHECK(writes_into[0] == 0 && writes_into[1] == 0, "no I2C writes: %u, %u", writes_into[0], writes_into[1]);
	CHECK(reset_low_seen[0] == 0 && reset_low_seen[1] == 0, "resets untouched");
	CHECK(logged("gpio2") && logged("gpio160"), "reset pins shown: %s", log_text);
	CHECK(logged("supply \"lcx.lvl\""), "supplies shown: %s", log_text);
	CHECK(!logged("is there") && device.starts == 0, "level 1 does not touch I2C: starts=%u %s", device.starts, log_text);
}

static void
probe_level_2_reads_only(void)
{
	setup_phone();
	boot_args = "speaker_probe=2";
	hakios_speaker_tfa9865_init();
	WAIT_FOR(logged("speaker: done"), 2000);
	CHECK(logged("speaker: done"), "probe finished: %s", log_text);
	CHECK(writes_into[0] == 0 && writes_into[1] == 0, "read-only probe wrote nothing: %u, %u", writes_into[0], writes_into[1]);
	CHECK(reset_low_seen[0] == 0 && reset_low_seen[1] == 0, "resets untouched");
	CHECK(logged("0x34, slot 0 is there") && logged("0x35, slot 1 is there") && logged("rev 0x3a65, TFA9865"),
	    "both amplifiers identified: %s", log_text);
	CHECK(model.cfg[I2C_DEVICE_SDA] == AS_FOUND && model.cfg[I2C_DEVICE_SCL] == AS_FOUND, "I2C pins restored");
}

static void
bad_containers_rejected(void)
{
	uint8_t cnt[1024];
	size_t sz;

	setup_phone();
	CHECK(!hakios_speaker_tfa9865_prepare(NULL, 0), "NULL container rejected");
	sz = build_container(cnt, sizeof(cnt), true);
	cnt[0] = 'X';
	CHECK(!hakios_speaker_tfa9865_prepare(cnt, sz), "bad magic rejected");
	sz = build_container(cnt, sizeof(cnt), true);
	cnt[sz - 1] ^= 0xffu;
	CHECK(!hakios_speaker_tfa9865_prepare(cnt, sz), "bad CRC rejected");
	sz = build_container(cnt, sizeof(cnt), false);
	CHECK(!hakios_speaker_tfa9865_prepare(cnt, sz), "missing second amplifier rejected");
	CHECK(writes_into[0] == 0 && writes_into[1] == 0 && reset_low_seen[0] == 0, "hardware untouched on bad container");
}

static void
prepare_start_volume_stop(void)
{
	uint8_t cnt[1024];
	size_t sz;

	setup_phone();
	simulate_pdn_quirk = true;
	sz = build_container(cnt, sizeof(cnt), true);
	CHECK(hakios_speaker_tfa9865_prepare(cnt, sz), "prepare succeeded: %s", log_text);
	CHECK(reset_low_seen[0] >= 1 && reset_high_after_low[0] >= 1 &&
	    reset_low_seen[1] >= 1 && reset_high_after_low[1] >= 1, "both reset pins pulsed low then high");
	for (unsigned i = 0; i < 2; i++) {
		uint8_t *bank = i == 0 ? device.reg : device.reg_b;

		CHECK(unlock_a0[i] == (0x1234u ^ 0x005au) && unlock_a1[i] == 0x005au && unlock_key2_writes[i] >= 3,
		    "amp %u unlocked properly (%#x, %#x, %u)", i, unlock_a0[i], unlock_a1[i], unlock_key2_writes[i]);
		CHECK(reg_written[i][0x5a] && reg_written[i][0xdd], "amp %u received tfa986x_defaults", i);
		CHECK((tfa_rd16(bank, 0x22) & 0xfu) == (i == 0 ? 0xau : 0xbu), "amp %u dev bitfield applied: %#x", i,
		    tfa_rd16(bank, 0x22));
		CHECK((tfa_rd16(bank, 0x23) & 0xfu) == (i == 0 ? 5u : 6u), "amp %u enter bitfield applied: %#x", i,
		    tfa_rd16(bank, 0x23));
		CHECK((tfa_rd16(bank, 0x00) & 0x0009u) == 0x0001u, "amp %u in standby (PWDN=1, AMPE=0): %#x", i,
		    tfa_rd16(bank, 0x00));
		CHECK((tfa_rd16(bank, 0x51) >> 8) == 0xffu, "amp %u muted after prepare", i);
	}

	/* Start with CLKS=1 + PDN_STATE=1 and 0x5b[15]=1 to also exercise the stop PDN quirk */
	tfa_wr16(device.reg, 0x11, 0x0009u);
	tfa_wr16(device.reg_b, 0x11, 0x0009u);
	tfa_wr16(device.reg, 0x5b, 0x8000u);
	tfa_wr16(device.reg_b, 0x5b, 0x8000u);

	CHECK(hakios_speaker_tfa9865_start(), "start succeeded: %s", log_text);
	for (unsigned i = 0; i < 2; i++) {
		uint8_t *bank = i == 0 ? device.reg : device.reg_b;

		CHECK((tfa_rd16(bank, 0x00) & 0x0009u) == 0x0008u, "amp %u active (AMPE=1, PWDN=0): %#x", i,
		    tfa_rd16(bank, 0x00));
		CHECK((tfa_rd16(bank, 0x01) & 0x0004u) != 0, "amp %u SBSL=1", i);
	}
	CHECK(hakios_speaker_tfa9865_healthy(), "both amplifiers healthy");

	/* Volume: 240 eighths of a dB = 30 dB = 60 x 0.5 dB steps */
	CHECK(hakios_speaker_tfa9865_volume(240u, 1u), "volume ramped to -30 dB");
	CHECK(min_vol[0] == 60 && min_vol[1] == 60, "target volume 60 (30 dB): %d, %d", min_vol[0], min_vol[1]);
	CHECK(max_vol_step <= 12, "max volume step <= 6 dB (12): %d", max_vol_step);

	/* Stop: quirk triggered, exit bitfields applied, reset pins restored */
	hakios_speaker_tfa9865_stop();
	for (unsigned i = 0; i < 2; i++) {
		uint8_t *bank = i == 0 ? device.reg : device.reg_b;

		CHECK((tfa_rd16(bank, 0x00) & 0x0009u) == 0x0001u, "amp %u powered down: %#x", i, tfa_rd16(bank, 0x00));
		CHECK(pdn_quirk_set[i] >= 1 && pdn_quirk_cleared[i] >= 1, "amp %u PDN quirk applied (%u, %u)",
		    i, pdn_quirk_set[i], pdn_quirk_cleared[i]);
		CHECK((tfa_rd16(bank, 0x23) & 0xfu) == (i == 0 ? 1u : 2u), "amp %u exit bitfield applied: %#x",
		    i, tfa_rd16(bank, 0x23));
	}
	CHECK(model.cfg[RESET_PIN_0] == RESET_AS_FOUND_CFG && model.io[RESET_PIN_0] == RESET_AS_FOUND_IO &&
	    model.cfg[RESET_PIN_1] == RESET_AS_FOUND_CFG && model.io[RESET_PIN_1] == RESET_AS_FOUND_IO,
	    "reset pins restored cleanly");
}

static void
fault_powers_down_both(void)
{
	uint8_t cnt[1024];
	size_t sz;

	setup_phone();
	sz = build_container(cnt, sizeof(cnt), true);
	CHECK(hakios_speaker_tfa9865_prepare(cnt, sz) && hakios_speaker_tfa9865_start(), "started");
	/* Inject OCP fault on amp 1 */
	tfa_wr16(device.reg_b, 0x10, 0x002eu);
	CHECK(!hakios_speaker_tfa9865_healthy(), "OCP fault caught");
	CHECK((tfa_rd16(device.reg, 0x00) & 0x0009u) == 0x0001u &&
	    (tfa_rd16(device.reg_b, 0x00) & 0x0009u) == 0x0001u, "both amplifiers powered down on fault");
	CHECK(!hakios_speaker_tfa9865_volume(120u, 1u), "volume refused after fault");
}

static void
quiesce_unconfirmed_holds_reset_low(void)
{
	uint8_t cnt[1024];
	size_t sz;

	setup_phone();
	sz = build_container(cnt, sizeof(cnt), true);
	CHECK(hakios_speaker_tfa9865_prepare(cnt, sz) && hakios_speaker_tfa9865_start(), "started");
	/* Make amp 1 ignore I2C writes so quiesce cannot confirm PWDN over I2C */
	force_deaf[1] = true;
	hakios_speaker_tfa9865_quiesce();
	CHECK((tfa_rd16(device.reg, 0x00) & 0x0009u) == 0x0001u, "amp 0 powered down via I2C");
	CHECK((model.io[RESET_PIN_1] & 2u) == 0u && (model.cfg[RESET_PIN_1] & (1u << 9)) != 0,
	    "amp 1 reset pin held LOW as hardware safety fallback (cfg=%#x io=%#x)",
	    model.cfg[RESET_PIN_1], model.io[RESET_PIN_1]);
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "probe_level_1_reads_only", probe_level_1_reads_only },
		{ "probe_level_2_reads_only", probe_level_2_reads_only },
		{ "bad_containers_rejected", bad_containers_rejected },
		{ "prepare_start_volume_stop", prepare_start_volume_stop },
		{ "fault_powers_down_both", fault_powers_down_both },
		{ "quiesce_unconfirmed_holds_reset_low", quiesce_unconfirmed_holds_reset_low },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			if (freopen("/dev/null", "w", stdout) == NULL) {
				return 2;
			}
			scenarios[i].run();
			fprintf(stderr, "%-36s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
