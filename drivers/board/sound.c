/*
 * The sound, step 3: what the audio DSP's services are told so that the speakers play. Which TDM
 * interface and pins the amplifiers are on is the board's speaker { }; nothing here happens
 * unless boot-arg sound=N asks for it, with adsp=1 (board/adsp.c), which starts the DSP and
 * calls hakios_sound_dsp_up() once its audio services are up.
 *
 * Under Android the speakers' sound goes from the audio server through three of the DSP's
 * services: ASM, a stream the samples are written into; ADM, the matrix that routes a stream to
 * a device path ("COPP"); and AFE, the port at the SoC's interface. The amplifiers
 * (board/speaker.c) sit on one of the SoC's TDM interfaces, which the DSP runs; the board's
 * speaker { } tdm says which (the primary is Android's PRI_TDM_RX_0, AFE port 0x9000 in group
 * 0x9100). The samples themselves lie in memory of ours that the DSP reads through the
 * application processors' SMMU, as the SoC file's smmu { } audio-stream (Android:
 * qcom,msm-audio-ion, e.g. iommus <&apps_smmu 0x1801 0>, its addresses from
 * 0x10000000, and the stream's low four bits in bits 32 to 35 of every address the DSP is given:
 * qcom,smmu-sid-mask 0xf, msm_audio_ion.c).
 *
 *   sound=1  the port: the TDM pins to the interface, the interface's bit clock, the group, the
 *            port, started; whether the bit clock and the frame sync then toggle at the pins is
 *            looked at; held for sound_secs (default 3), then everything stopped and put back
 *   sound=2  ... and a stream: our memory shown to the DSP through the SMMU, a device path
 *            (ADM) to the port, an ASM stream routed to it, and a test tone -- 1 kHz at -20 dBFS,
 *            both channels -- written into it for sound_secs (at most 3); the DSP's "written"
 *            events say whether it takes the samples at 48 kHz. The amplifiers stay off.
 *   sound=3  ... and the amplifiers, with the tone playing: set up as Android's driver sets them
 *            up, started once the clock runs, faded in to sound_below eighths of a dB under
 *            Android's own level (default 240: 30 dB under, the least it may be is 0, the most 960), faded
 *            out and powered down at the end. Audible.
 *   sound=4  what Darwin plays (/dev/hakios-audio, board/audio.c), until the run ends: the port
 *            and the stream as above, kept running (silence when Darwin writes nothing); the
 *            amplifiers set up once and powered down, started and faded in (the driver's quick
 *            fade) whenever a write is not silence, stopped after three seconds of silence; their
 *            level is what is set on the plug-in's volume control (ioctl HAKIOS_AUDIO_SET_VOLUME):
 *            so far under sound_below, which stays the loudest, and at 0 they stay off. (Darwin sets
 *            that control only once, to the top, and applies its volume to the samples itself --
 *            see components/audio/audio_plugin.c --; at its volume 0 it writes silence, and the
 *            amplifiers stay off for that too.) On their way the samples go through the speakers'
 *            guard (board/guard.c), in place of the DSP's speaker protection that Android has:
 *            sound_gain eighths of a dB of gain (default and most 96, 12 dB: Darwin's own processing
 *            keeps its top that far under full scale), a high-pass filter, three averages of the
 *            power at the speakers and a peak limiter. sound_guard_as=N, for a test: the guard
 *            reckons the amplifiers N eighths of a dB under Android's level (louder than they are)
 *            and holds back as it would there -- with sound_below=720 (the amplifiers at -90 dB)
 *            what it does at the loudest can be seen in the log and the recording without a sound.
 *            Amplifiers given up on (one would not start, or reported a fault, or did not answer)
 *            may not have been seen to power down (board/speaker.c tries again, every 200 ms): from
 *            then on until the run ends the DSP is sent silence in place of what Darwin plays.
 *
 * The numbers are Android's own, from the phone's live device tree (qcom,msm-dai-tdm-pri-rx and
 * its port, the pins pri_tdm_*_active), its mixer paths (the speaker: PRI_TDM_RX_0 at 48 kHz,
 * two channels, S32_LE) and its vendor's open kernel (techpack/audio: asoc/lahaina.c,
 * asoc/msm-dai-q6-v2.c, dsp/q6afe.c, dsp/q6adm.c, dsp/q6asm.c):
 *   - the bit clock: the interface's internal one (clock 0x200, "PRI_TDM_IBIT"), attribute 4
 *     ("invert, couple no", msm-dai-q6-v2.c's default; the tree names none), at 48000 x 32 bits x
 *     2 slots = 3.072 MHz -- the machine driver sets that rate itself (lahaina.c, which on the phone this was
 *     found on halves its four slots to two: "Using default tdm max slot: 4" in Android's log), not the
 *     tree's 1.536 MHz
 *   - the group: ports 0x9000 and 0x9002, two 32-bit slots, mask 3, 48 kHz
 *   - the port: two channels of 32 bits at 48 kHz, linear PCM; sync mode 0, sync source 1, data
 *     out 0, inverted sync 1, data delay 1; slot mapping: channels at byte offsets 0 and 4 (slot
 *     0, the amplifier at 0x35; slot 1, the one at 0x34), MSB-aligned
 *   - the pins: GPIO 97 (bit clock) and 100 (frame sync) function mi2s0, 8 mA, no pull, output
 *     high; 98 and 99 (data in and out) function mi2s0, 8 mA, no pull (pinctrl-yupik.c: function
 *     1 for all four)
 *   - the path: ADM's device open (version 5) for playback to port 0x9000 with no processing
 *     (topology 0x10312), two channels, 24 bits, 48 kHz; the stream: ASM session 1, stream 1,
 *     opened for writing linear PCM of 16 bits, no processing (0x10c68), routed to that path
 *
 * What is started is stopped, and what is written is put back, when the time is over -- or, if
 * the DSP is to be shut down earlier (the run's end), before that (hakios_sound_dsp_down()).
 * The amplifiers are powered down on a panic's way out (hakios_sound_quiesce()).
 *
 * Message layouts: the files above, and Linux's sound/soc/qcom/qdsp6/ (q6afe.c, q6adm.c,
 * q6asm.c); the SMMU: board/wifi.c, which does the same for the Wi-Fi's stream.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/board/audio.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>  /* xnu-12377: the KMA flags and kmem_alloc moved to the internal header */

#include "kernel.h"
#include "smmu.h"
#include "cache.h"
#include "board.h"
#include "kconfig.h"
#include "log.h"
#include "time.h"

/* The SMMU's match registers and contexts are found free and taken by the Wi-Fi's start as well (board/wifi.c). */
extern lck_mtx_t hakios_smmu_lock;

static LCK_GRP_DECLARE(sound_lock_group, "hakios-sound");
static LCK_MTX_DECLARE(sound_lock, &sound_lock_group);  /* the path being set up or taken down */

static uint32_t level, seconds = 3, below = 240, pause_ms = 1000, gain = HAKIOS_GUARD_MAX_GAIN;
static uint32_t sound_idle_pause = 1;   /* boot-arg sound_idle_pause=0: keep submitting silent 20 ms periods while idle */
static uint32_t guard_as = UINT32_MAX;  /* boot-arg sound_guard_as=N: the guard reckons the amplifiers at most N under (a test) */
static char last_write[96] = "nothing written";

static bool quiescing;                  /* on panic or post-DSP-off cleanup: never sleep, never printf */

/* ---- what is said: to the loader's log as well, as it happens ---------------------------------------- */

HAKIOS_DEFINE_SAY(!quiescing)

/* The time of day (UTC, as the host gave it: boot-arg epoch) and since the kernel began, for whoever listens. */
static void
say_when(const char *what)
{
	clock_sec_t secs;
	clock_usec_t usecs;
	uint64_t up = now_us();

	clock_get_calendar_microtime(&secs, &usecs);
	say("sound: %s at %02lu:%02lu:%02lu.%01u UTC (%llu.%01llu s after the kernel began)\n", what, (unsigned long)(secs / 3600 % 24),
	    (unsigned long)(secs / 60 % 60), (unsigned long)(secs % 60), (unsigned)(usecs / 100000), up / 1000000, up / 100000 % 10);
}

/* Time for the loader to note what has just been said, before something not yet seen to be harmless. */
static void
announce(const char *what)
{
	say("sound: %s\n", what);
	if (pause_ms) {
		sleep_ms(pause_ms);
	}
}

#define HAKIOS_MMIO_EXACT
#include "mmio.h"

struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	value = rd(b->base + offset);
	say("sound: %s %s (%#x) = %#x\n", b->name, name, b->phys + offset, value);
	return value;
}

static void
put(struct block *b, const char *name, uint32_t offset, uint32_t value)
{
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	say("sound: about to write %s %s at %#x: %#x\n", b->name, name, b->phys + offset, value);
	snprintf(last_write, sizeof(last_write), "wrote %#x to %s %s at %#x", value, b->name, name, b->phys + offset);
	wr(b->base + offset, value);
}

/* ---- the TDM pins ------------------------------------------------------------------------------------- */

static struct block tlmm = { "pin controller", 0, 0x100000 };   /* where: the SoC file's pins { }, at the start */
#define GPIO_CFG(n)             (0x1000u * (n))         /* [1:0] pull, [5:2] function, [8:6] drive (mA / 2 - 1), [9] output */
#define GPIO_IO(n)              (0x1000u * (n) + 4)     /* bit 0 in, bit 1 out */
#define CFG_8MA                 (3u << 6)
#define CFG_OUTPUT              (1u << 9)
#define CFG_EGPIO_PRESENT       (1u << 11)
#define CFG_EGPIO_ENABLE        (1u << 12)

/*
 * The sound's four pins. Which pins of the SoC they are, and which of a pin's functions is the sound's,
 * is the board file's speaker { } (sound_pins in this order, sound_function); what each is set to is
 * Android's active state for them.
 */
#define TDM_PINS                4
static struct {
	unsigned pin;
	char name[32];                  /* "gpioN (bit clock)" */
	const char *what;
	uint32_t cfg, io;               /* without the function, which is the board's */
} tdm_pins[TDM_PINS] = {
	{ .what = "bit clock", .cfg = CFG_8MA | CFG_OUTPUT, .io = 2 },
	{ .what = "frame sync", .cfg = CFG_8MA | CFG_OUTPUT, .io = 2 },
	{ .what = "data in", .cfg = CFG_8MA, .io = 0 },
	{ .what = "data out", .cfg = CFG_8MA, .io = 0 },
};
static uint32_t found_cfg[TDM_PINS], found_io[TDM_PINS];
static bool pins_taken;

static void
pins_on(void)
{
	for (unsigned i = 0; i < TDM_PINS; i++) {
		tdm_pins[i].pin = hakios_board()->speaker.sound_pin[i];
		snprintf(tdm_pins[i].name, sizeof(tdm_pins[i].name), "gpio%u (%s)", tdm_pins[i].pin, tdm_pins[i].what);
	}
	for (unsigned i = 0; i < TDM_PINS; i++) {
		found_cfg[i] = get(&tlmm, tdm_pins[i].name, GPIO_CFG(tdm_pins[i].pin));
		found_io[i] = get(&tlmm, tdm_pins[i].name, GPIO_IO(tdm_pins[i].pin));
	}
	pins_taken = true;
	for (unsigned i = 0; i < TDM_PINS; i++) {
		uint32_t cfg = tdm_pins[i].cfg | (uint32_t)hakios_board()->speaker.sound_function << 2;

		if (found_cfg[i] & CFG_EGPIO_PRESENT) {
			cfg |= CFG_EGPIO_PRESENT | CFG_EGPIO_ENABLE;
		}
		put(&tlmm, tdm_pins[i].name, GPIO_IO(tdm_pins[i].pin), tdm_pins[i].io);
		put(&tlmm, tdm_pins[i].name, GPIO_CFG(tdm_pins[i].pin), cfg);
	}
}

static void
pins_off(void)
{
	if (!pins_taken) {
		return;
	}
	for (unsigned i = 0; i < TDM_PINS; i++) {
		put(&tlmm, tdm_pins[i].name, GPIO_CFG(tdm_pins[i].pin), found_cfg[i]);
		put(&tlmm, tdm_pins[i].name, GPIO_IO(tdm_pins[i].pin), found_io[i] & 2);
		get(&tlmm, tdm_pins[i].name, GPIO_CFG(tdm_pins[i].pin));
	}
	pins_taken = false;
}

/* Whether a pin toggles: read many times as fast as it goes. */
static void
pin_activity(unsigned pin, const char *name, uint32_t *changes, uint32_t *ones)
{
	uint32_t last = rd(tlmm.base + GPIO_IO(pin)) & 1, reads = 20000;
	uint64_t began = now_us();

	*changes = *ones = 0;
	for (uint32_t i = 0; i < reads; i++) {
		uint32_t now = rd(tlmm.base + GPIO_IO(pin)) & 1;

		*changes += now != last;
		*ones += now;
		last = now;
	}
	say("sound: %s: %u changes and %u ones in %u reads (%llu us)\n", name, *changes, *ones, reads, now_us() - began);
}

/* Whether the interface's bit clock and frame sync run, seen at the board's pins for them. */
static bool
tdm_clock_runs(void)
{
	uint32_t changes, ones, sync_changes, sync_ones;

	pin_activity(tdm_pins[0].pin, tdm_pins[0].name, &changes, &ones);
	pin_activity(tdm_pins[1].pin, tdm_pins[1].name, &sync_changes, &sync_ones);
	return changes > 100 && sync_changes > 4;
}

/* ---- speaker amplifier dispatch (AW88261 or TFA9865) ------------------------------------------------- */

static bool
speaker_is_tfa9865(void)
{
	return CONFIG_SPEAKER_TFA9865 && hakios_board_has(HAKIOS_HAS_SPEAKER_TFA9865);
}

static bool
speaker_prepare(const uint8_t *fw, uint64_t size)
{
	return speaker_is_tfa9865() ? hakios_speaker_tfa9865_prepare(fw, size) : hakios_speaker_prepare(fw, size);
}

static bool
speaker_start(void)
{
	return speaker_is_tfa9865() ? hakios_speaker_tfa9865_start() : hakios_speaker_start();
}

static bool
speaker_volume(uint32_t level_below, uint32_t step_ms)
{
	return speaker_is_tfa9865() ? hakios_speaker_tfa9865_volume(level_below, step_ms) :
	    hakios_speaker_volume(level_below, step_ms);
}

static bool
speaker_healthy(void)
{
	return speaker_is_tfa9865() ? hakios_speaker_tfa9865_healthy() : hakios_speaker_healthy();
}

static void
speaker_stop(void)
{
	if (speaker_is_tfa9865()) {
		hakios_speaker_tfa9865_stop();
	} else {
		hakios_speaker_stop();
	}
}

static void
speaker_release(void)
{
	if (speaker_is_tfa9865()) {
		hakios_speaker_tfa9865_release();
	}
}

static uint32_t
speaker_monitor(bool tell)
{
	return speaker_is_tfa9865() ? hakios_speaker_tfa9865_monitor(tell) : hakios_speaker_monitor(tell);
}

static uint32_t
speaker_digital_below(void)
{
	return speaker_is_tfa9865() ? hakios_speaker_tfa9865_digital_below() : 0u;
}

static uint32_t
speaker_digital_for(uint32_t level_below)
{
	return speaker_is_tfa9865() ? hakios_speaker_tfa9865_digital_for(level_below) : 0u;
}

static bool
use_gpr(void)
{
	return hakios_board() != NULL && hakios_board()->adsp.no_apr;
}

/* ---- APR ------------------------------------------------------------------------------------------- */

#define APR_SVC_AFE             4
#define APR_SVC_ASM             7
#define APR_SVC_ADM             8
#define APR_BASIC_RSP_RESULT    0x000110e8u
#define APR_WAIT_MS             1000

/*
 * One command, its answer waited for: true if the answer is the basic one with status 0, or the
 * opcode `wanted' (then in *answer).
 */
static bool
command(const char *what, uint8_t service, uint16_t port, uint32_t opcode, const void *payload, uint32_t length, uint32_t wanted,
    struct hakios_apr_answer *answer)
{
	struct hakios_apr_answer local;

	if (answer == NULL) {
		answer = &local;
	}
	snprintf(last_write, sizeof(last_write), "sent %s (opcode %#x)", what, opcode);
	if (!hakios_adsp_apr(service, port, 0, opcode, payload, length, APR_WAIT_MS, answer)) {
		say("sound: %s (opcode %#x to service %u, port %#x): NO ANSWER\n", what, opcode, service, port);
		return false;
	}
	if (answer->opcode == APR_BASIC_RSP_RESULT && answer->words[0] == opcode) {
		say("sound: %s: %s%s\n", what, answer->words[1] == 0 ? "done" : "REFUSED: ", answer->words[1] == 0 ? "" :
		    hakios_apr_status_name(answer->words[1]));
		return answer->words[1] == 0 && wanted == 0;
	}
	if (wanted != 0 && answer->opcode == wanted) {
		return true;
	}
	say("sound: %s: an answer not expected: opcode %#x, %u bytes: %#x %#x\n", what, answer->opcode, answer->length,
	    answer->words[0], answer->words[1]);
	return false;
}

/* ---- AFE: the port ---------------------------------------------------------------------------------- */

#define AFE_PORT_CMD_DEVICE_START               0x000100e5u
#define AFE_PORT_CMD_DEVICE_STOP                0x000100e6u
#define AFE_PORT_CMD_SET_PARAM_V2               0x000100efu
#define AFE_SVC_CMD_SET_PARAM                   0x000100f3u
#define AFE_MODULE_AUDIO_DEV_INTERFACE          0x0001020cu
#define AFE_PARAM_ID_TDM_CONFIG                 0x0001029du
#define AFE_MODULE_TDM                          0x0001028au
#define AFE_PARAM_ID_PORT_SLOT_MAPPING_CONFIG   0x00010297u
#define AFE_MODULE_GROUP_DEVICE                 0x00010254u
#define AFE_PARAM_ID_GROUP_DEVICE_ENABLE        0x00010256u
#define AFE_PARAM_ID_GROUP_DEVICE_TDM_CONFIG    0x0001029eu
#define AFE_MODULE_CLOCK_SET                    0x0001028fu
#define AFE_PARAM_ID_CLOCK_SET                  0x00010290u

/*
 * Which of the SoC's TDM interfaces the amplifiers are on is the board's speaker { } tdm: 0 the primary,
 * 1 the secondary, 2 the tertiary, 3 the quaternary, 4 the quinary. The DSP numbers each interface's ports, its
 * group and its internal bit clock alike (Linux: sound/soc/qcom/qdsp6/q6afe.c, q6afe.h; the group as the
 * vendor's kernel has it, the port's number + 0x100).
 */
#define TDM                     ((uint32_t)hakios_board()->speaker.tdm)
#define PORT                    (0x9000u + 0x10u * TDM)         /* *_TDM_RX_0 */
#define GROUP                   (PORT + 0x100u)                 /* *_TDM_RX */
#define GROUP_OTHER_PORT        (PORT + 2u)                     /* *_TDM_RX_1 */
#define PORT_INVALID            0xffff
#define CLOCK_TDM_IBIT          (0x200u + 2u * TDM)             /* Q6AFE_LPASS_CLK_ID_*_TDM_IBIT */
#define CLOCK_INVERT_COUPLE_NO  4
#define RATE                    48000
#define SLOTS                   2
#define SLOT_BITS               32
#define PORT_BITS               32              /* the mixer path's S32_LE */

struct afe_param {
	uint32_t module, param;
	uint16_t size, reserved;
} __attribute__((packed));

struct afe_clock_set {
	uint32_t version, id, hz;
	uint16_t attribute, root;
	uint32_t enable;
} __attribute__((packed));

struct afe_group_tdm {
	uint32_t version;
	uint16_t group, reserved;
	uint16_t ports[8];
	uint32_t channels, rate, bits;
	uint16_t slots, slot_bits;
	uint32_t slot_mask;
} __attribute__((packed));

struct afe_group_enable {
	uint16_t group, enable;
} __attribute__((packed));

struct afe_tdm {
	uint32_t version, channels, rate, bits;
	uint16_t data_format, sync_mode, sync_source, slots, data_out, invert_sync, data_delay, slot_bits;
	uint32_t slot_mask;
} __attribute__((packed));

struct afe_slot_mapping {
	uint32_t version;
	uint16_t channels, bits;
	uint32_t align;
	uint16_t offsets[8];
} __attribute__((packed));

/* A parameter for the AFE as a whole (its clocks, its groups): in the packet, not in shared memory. */
static bool
afe_service_param(const char *what, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	uint32_t *head = (uint32_t *)packet;
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	head[0] = (uint32_t)sizeof(*p) + size;          /* payload size; address 0 and handle 0: in band */
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(packet + 16 + sizeof(*p), data, size);
	return command(what, APR_SVC_AFE, 0, AFE_SVC_CMD_SET_PARAM, packet, 16 + (uint32_t)sizeof(*p) + size, 0, NULL);
}

/* A parameter of the port. */
static bool
afe_port_param(const char *what, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	*(uint16_t *)packet = PORT;
	*(uint16_t *)(packet + 2) = (uint16_t)(sizeof(*p) + size);
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(packet + 16 + sizeof(*p), data, size);
	return command(what, APR_SVC_AFE, 0, AFE_PORT_CMD_SET_PARAM_V2, packet, 16 + (uint32_t)sizeof(*p) + size, 0, NULL);
}

static bool clock_on, group_on, port_on;

static bool
afe_clock(bool on)
{
	struct afe_clock_set clock = { 1, CLOCK_TDM_IBIT, RATE * SLOT_BITS * SLOTS, CLOCK_INVERT_COUPLE_NO, 0, on };

	return afe_service_param(on ? "the TDM bit clock at 3.072 MHz, on" : "the TDM bit clock, off", AFE_MODULE_CLOCK_SET,
	           AFE_PARAM_ID_CLOCK_SET, &clock, sizeof(clock));
}

static bool
afe_on(void)
{
	struct afe_group_tdm group = {
		.version = 1, .group = GROUP, .ports = { PORT, GROUP_OTHER_PORT, PORT_INVALID, PORT_INVALID, PORT_INVALID,
		                                         PORT_INVALID, PORT_INVALID, PORT_INVALID },
		.channels = SLOTS, .rate = RATE, .bits = SLOT_BITS, .slots = SLOTS, .slot_bits = SLOT_BITS, .slot_mask = 3,
	};
	struct afe_group_enable enable = { GROUP, 1 };
	struct afe_tdm tdm = {
		.version = 1, .channels = 2, .rate = RATE, .bits = PORT_BITS, .data_format = 0, .sync_mode = 0, .sync_source = 1,
		.slots = SLOTS, .data_out = 0, .invert_sync = 1, .data_delay = 1, .slot_bits = SLOT_BITS, .slot_mask = 3,
	};
	struct afe_slot_mapping mapping = { .version = 1, .channels = 2, .bits = PORT_BITS, .align = 0,
		                            .offsets = { 0, 4, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff } };
	uint16_t start[2] = { PORT, 0 };

	say("sound: the amplifiers' TDM interface: %u (speaker { } tdm), its port %#x in group %#x (with %#x), its bit clock %#x\n", TDM,
	    PORT, GROUP, GROUP_OTHER_PORT, CLOCK_TDM_IBIT);
	announce("the DSP is asked for the TDM interface's bit clock, the group, the port and its start (AFE)");
	clock_on = afe_clock(true);
	if (!clock_on) {
		return false;
	}
	group_on = afe_service_param("the group: its two ports, 2 slots of 32 bits, 48 kHz", AFE_MODULE_GROUP_DEVICE,
	    AFE_PARAM_ID_GROUP_DEVICE_TDM_CONFIG, &group, sizeof(group)) &&
	    afe_service_param("the group, on", AFE_MODULE_GROUP_DEVICE, AFE_PARAM_ID_GROUP_DEVICE_ENABLE, &enable,
	    sizeof(enable));
	if (!group_on) {
		return false;
	}
	if (!afe_port_param("the port: 2 channels of 32 bits at 48 kHz in 2 slots, sync 0 1, inverted, delay 1",
	    AFE_MODULE_AUDIO_DEV_INTERFACE, AFE_PARAM_ID_TDM_CONFIG, &tdm, sizeof(tdm)) ||
	    !afe_port_param("the port's slots: channels at bytes 0 and 4", AFE_MODULE_TDM, AFE_PARAM_ID_PORT_SLOT_MAPPING_CONFIG,
	    &mapping, sizeof(mapping))) {
		return false;
	}
	port_on = command("the port, started", APR_SVC_AFE, 0, AFE_PORT_CMD_DEVICE_START, start, sizeof(start), 0, NULL);
	return port_on;
}

static void
afe_off(void)
{
	uint16_t stop[2] = { PORT, 0 };
	struct afe_group_enable disable = { GROUP, 0 };

	if (port_on) {
		command("the port, stopped", APR_SVC_AFE, 0, AFE_PORT_CMD_DEVICE_STOP, stop, sizeof(stop), 0, NULL);
		port_on = false;
	}
	if (group_on) {
		afe_service_param("the group, off", AFE_MODULE_GROUP_DEVICE, AFE_PARAM_ID_GROUP_DEVICE_ENABLE, &disable,
		    sizeof(disable));
		group_on = false;
	}
	if (clock_on) {
		afe_clock(false);
		clock_on = false;
	}
}

/* ---- the DSP's view of our memory: stream 0x1801 of the SMMU ------------------------------------------- */

static struct block apps_smmu = { "apps smmu", 0, 0x2000 };     /* where: the SoC file's smmu { }, at the start */
static struct block apps_smmu_second = { "apps smmu", 0, 0x1000 };              /* the second page: a word per context */
static struct block apps_smmu_context = { "apps smmu, the audio context", 0, 0x1000 };
#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12)
#define PTE_ADDRESS             0x0000fffffffff000ull
#define AUDIO_PTE               (3ull | 1ull << 6 | 2ull << 8 | 1ull << 10 | 1ull << 11)       /* as board/wifi.c's */

#define AUDIO_STREAM            (hakios_board()->smmu.audio_stream[0])     /* the SoC file's smmu { } */
#define AUDIO_STREAM_MASK       (hakios_board()->smmu.audio_stream[1])
#define AUDIO_STREAM_ALT        (hakios_board()->smmu.audio_stream_alt[0])
#define AUDIO_STREAM_ALT_MASK   (hakios_board()->smmu.audio_stream_alt[1])
#define AUDIO_ADDRESSES         0x10000000ull   /* dt: qcom,iommu-dma-addr-pool of qcom,msm-audio-ion */
#define AUDIO_STREAM_BITS       ((uint64_t)(AUDIO_STREAM & 0xf) << 32)    /* the stream's low bits, where the DSP takes them from */

#define PERIODS                 8
#define PERIOD_FRAMES           960             /* 20 ms */
#define PERIOD_BYTES            (PERIOD_FRAMES * 4)
#define BUFFER_BYTES            (PERIODS * 4096)        /* a page each */
#define MIC_BYTES               (16 * 4096)             /* the microphones' (board/mic.c), behind the periods */
#define SHARED_BYTES            (BUFFER_BYTES + MIC_BYTES)

static struct {
	bool found, on, passed, has_alt; /* passed: the boot chain lets the stream(s) through untranslated */
	uint32_t page, pages, match, match_alt, context;
	uint32_t old_smr, old_s2cr, old_smr_alt, old_s2cr_alt, old_sctlr;
	uint32_t old_cba2r, old_cbar, old_tcr2, old_tcr;
	uint32_t old_ttbr0_lo, old_ttbr0_hi, old_ttbr1_lo, old_ttbr1_hi;
	uint32_t old_mair0, old_mair1;
	bool ctx_dirty;
	vm_offset_t tables;             /* three of 4K: the root, one of the second level, one of the third */
} space;
static vm_offset_t buffer;              /* BUFFER_BYTES of ours, the periods (and MIC_BYTES behind them: the microphones') */
static uint64_t buffer_address;         /* as the DSP is to know it */

static bool
space_find(void)
{
	bool used[256] = { false };
	bool has_alt = AUDIO_STREAM_ALT != 0;
	bool primary_passed = false, alt_passed = false;
	uint32_t scr0 = get(&apps_smmu, "scr0", SMMU_SCR0), idr0 = get(&apps_smmu, "idr0", SMMU_IDR0);
	uint32_t idr1 = get(&apps_smmu, "idr1", SMMU_IDR1), matches = idr0 & 0xff, contexts = idr1 & 0xff;

	if (scr0 & 1u << 3) {
		say("sound: this SMMU numbers its streams with 16 bits, which nothing here is written for\n");
		return false;
	}
	space.page = idr1 >> 31 ? 0x10000 : 0x1000;
	space.pages = 2u << (idr1 >> 28 & 7);
	if (2 * space.pages * space.page != 0x100000) {
		say("sound: the SMMU says it has 2 x %u pages of %#x bytes, not a megabyte: its contexts are not looked for\n",
		    space.pages, space.page);
		return false;
	}
	space.match = ~0u;
	space.match_alt = ~0u;
	for (uint32_t n = 0; n < matches && SMMU_SMR(n) < 0xc00; n++) {
		uint32_t smr = rd(apps_smmu.base + SMMU_SMR(n)), s2cr = rd(apps_smmu.base + SMMU_S2CR(n));
		uint32_t stream = smr & 0x7fff, mask = smr >> 16 & 0x7fff;

		if (smr >> 31) {
			used[s2cr & 0xff] = true;
			if (((stream ^ AUDIO_STREAM) & ~(mask | AUDIO_STREAM_MASK)) == 0) {
				say("sound: match register %u covers the audio stream already: stream %#x mask %#x, s2cr %#x\n", n,
				    stream, mask, s2cr);
				if ((s2cr >> 16 & 3) == 1 && (AUDIO_STREAM_MASK & ~mask) == 0) {
					primary_passed = true;
				} else {
					say("sound: ... and does not let it through untranslated: it is somebody's, and is left alone\n");
					return false;
				}
			}
			if (has_alt && ((stream ^ AUDIO_STREAM_ALT) & ~(mask | AUDIO_STREAM_ALT_MASK)) == 0) {
				say("sound: match register %u covers the alt audio stream already: stream %#x mask %#x, s2cr %#x\n", n,
				    stream, mask, s2cr);
				if ((s2cr >> 16 & 3) == 1 && (AUDIO_STREAM_ALT_MASK & ~mask) == 0) {
					alt_passed = true;
				} else {
					say("sound: ... and does not let it through untranslated (alt): it is somebody's, and is left alone\n");
					return false;
				}
			}
		} else if (space.match == ~0u) {
			space.match = n;
			space.old_smr = smr;
			space.old_s2cr = s2cr;
		} else if (has_alt && space.match_alt == ~0u) {
			space.match_alt = n;
			space.old_smr_alt = smr;
			space.old_s2cr_alt = s2cr;
		}
	}
	if (primary_passed && (!has_alt || alt_passed)) {
		space.passed = true;
		return true;
	}
	if (primary_passed || alt_passed) {
		say("sound: only one of the audio streams is passed through untranslated: left alone\n");
		return false;
	}
	for (space.context = 0; space.context < contexts && used[space.context]; space.context++) {
	}
	if (space.match == ~0u || (has_alt && space.match_alt == ~0u) || space.context >= contexts) {
		say("sound: the SMMU has no match register or no context left\n");
		return false;
	}
	apps_smmu_second.phys = apps_smmu.phys + space.page;
	if (apps_smmu_context.phys != apps_smmu.phys + (space.pages + space.context) * space.page) {
		/*
		 * A context other than the one an earlier look found (that look came to nothing, or the one it found was
		 * given back and taken by somebody else since): mapped where it is. The mapping of the old one would have
		 * this one's registers written into that one -- which may be the Wi-Fi's or the modem's by now.
		 */
		apps_smmu_context.phys = apps_smmu.phys + (space.pages + space.context) * space.page;
		apps_smmu_context.base = 0;
	}
	if (has_alt) {
		say("sound: the boot chain has set nothing up for streams %#x/%#x and %#x/%#x; free: match registers %u and %u and "
		    "context %u, at %#x\n", AUDIO_STREAM, AUDIO_STREAM_MASK, AUDIO_STREAM_ALT, AUDIO_STREAM_ALT_MASK, space.match,
		    space.match_alt, space.context, apps_smmu_context.phys);
	} else {
		say("sound: the boot chain has set nothing up for stream %#x; free: match register %u (smr %#x, s2cr %#x) and context %u, at "
		    "%#x\n", AUDIO_STREAM, space.match, space.old_smr, space.old_s2cr, space.context, apps_smmu_context.phys);
	}
	space.old_sctlr = get(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR);
	if (space.old_sctlr & 1) {
		say("sound: CONTEXT %u IS SWITCHED ON although no stream is sent through it: it is somebody's, and is left alone\n",
		    space.context);
		return false;
	}
	space.old_cba2r = get(&apps_smmu_second, "cba2r", SMMU_CBA2R(space.context));
	space.old_cbar = get(&apps_smmu_second, "cbar", SMMU_CBAR(space.context));
	space.old_tcr2 = get(&apps_smmu_context, "tcr2", SMMU_CB_TCR2);
	space.old_tcr = get(&apps_smmu_context, "tcr", SMMU_CB_TCR);
	space.old_ttbr0_lo = get(&apps_smmu_context, "ttbr0, low", SMMU_CB_TTBR0);
	space.old_ttbr0_hi = get(&apps_smmu_context, "ttbr0, high", SMMU_CB_TTBR0 + 4);
	space.old_ttbr1_lo = get(&apps_smmu_context, "ttbr1, low", SMMU_CB_TTBR1);
	space.old_ttbr1_hi = get(&apps_smmu_context, "ttbr1, high", SMMU_CB_TTBR1 + 4);
	space.old_mair0 = get(&apps_smmu_context, "mair0", SMMU_CB_MAIR0);
	space.old_mair1 = get(&apps_smmu_context, "mair1", SMMU_CB_MAIR1);
	space.has_alt = has_alt;
	space.found = true;
	return true;
}

static void
space_faults(void)
{
	uint32_t status, global;

	if (!space.on) {
		return;
	}
	status = rd(apps_smmu_context.base + SMMU_CB_FSR);
	global = rd(apps_smmu.base + SMMU_SGFSR);
	if ((status & SMMU_FSR_ALL) == 0 && global == 0) {
		say("sound: the SMMU has refused the DSP nothing (context %u: fsr %#x; sgfsr 0)\n", space.context, status);
		return;
	}
	say("sound: THE SMMU HAS REFUSED A REQUEST: context %u: status %#x, address %#llx, syndrome %#x; the SMMU as a whole: status "
	    "%#x, stream %#x\n", space.context, status, (uint64_t)rd(apps_smmu_context.base + SMMU_CB_FAR + 4) << 32 |
	    rd(apps_smmu_context.base + SMMU_CB_FAR), rd(apps_smmu_context.base + SMMU_CB_FSYNR0), global,
	    rd(apps_smmu.base + SMMU_SGFSYNR1));
}

static void space_off(void);

/* Our buffer behind the DSP's addresses from AUDIO_ADDRESSES on, through a context of ours. */
static bool
space_on(void)
{
	uint64_t *root, *second, *third, table_root;
	uint32_t smr = SMMU_SMR(space.match), s2cr = SMMU_S2CR(space.match), sees = 1u << 31 | (uint32_t)AUDIO_STREAM_MASK << 16 | AUDIO_STREAM;

	/* (made once and kept: the next user after the last has left finds them as they were, the same buffer behind them) */
	if (space.tables == 0 &&
	    kmem_alloc(kernel_map, &space.tables, 3 * 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		space.tables = 0;
		return false;
	}
	root = (uint64_t *)space.tables;
	second = (uint64_t *)(space.tables + 4096);
	third = (uint64_t *)(space.tables + 8192);
	root[AUDIO_ADDRESSES >> 30 & 0x1ff] = kvtophys((vm_offset_t)second) | 3;
	second[AUDIO_ADDRESSES >> 21 & 0x1ff] = kvtophys((vm_offset_t)third) | 3;
	for (unsigned page = 0; page < SHARED_BYTES / 4096; page++) {
		third[(AUDIO_ADDRESSES >> 12 & 0x1ff) + page] = kvtophys(buffer + 4096 * page) | AUDIO_PTE;
	}
	hakios_cache_flush(space.tables, space.tables + 3 * 4096);
	table_root = kvtophys(space.tables) | (uint64_t)space.context << 48;
	say("sound: THE SMMU IS ABOUT TO BE WRITTEN: context %u gets page tables of ours (root %#llx) for the %u KB of the periods and the microphones' "
	    "at %#llx, and match register %u sends stream %#x through it\n", space.context, table_root & PTE_ADDRESS,
	    SHARED_BYTES / 1024, AUDIO_ADDRESSES, space.match, AUDIO_STREAM);
	if (pause_ms) {
		sleep_ms(pause_ms);
	}
	space.ctx_dirty = true;
	put(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR, 0);
	put(&apps_smmu_second, "cba2r", SMMU_CBA2R(space.context), SMMU_CBA2R_64_BIT);
	put(&apps_smmu_second, "cbar", SMMU_CBAR(space.context), SMMU_CBAR_STAGE_1);
	put(&apps_smmu_context, "tcr2", SMMU_CB_TCR2, SMMU_TCR2);
	put(&apps_smmu_context, "tcr", SMMU_CB_TCR, SMMU_TCR_39_BITS);
	put(&apps_smmu_context, "ttbr0, low", SMMU_CB_TTBR0, (uint32_t)table_root);
	put(&apps_smmu_context, "ttbr0, high", SMMU_CB_TTBR0 + 4, (uint32_t)(table_root >> 32));
	put(&apps_smmu_context, "ttbr1, low", SMMU_CB_TTBR1, 0);
	put(&apps_smmu_context, "ttbr1, high", SMMU_CB_TTBR1 + 4, 0);
	put(&apps_smmu_context, "mair0", SMMU_CB_MAIR0, SMMU_MAIR0);
	put(&apps_smmu_context, "mair1", SMMU_CB_MAIR1, 0);
	put(&apps_smmu_context, "fsr", SMMU_CB_FSR, SMMU_FSR_ALL);
	put(&apps_smmu_context, "tlbiasid", SMMU_CB_TLBIASID, space.context);
	put(&apps_smmu_context, "tlbsync", SMMU_CB_TLBSYNC, 1);
	for (unsigned ms = 0; rd(apps_smmu_context.base + SMMU_CB_TLBSTATUS) & 1; ms++) {
		if (ms == 100) {
			say("sound: the SMMU does not finish forgetting old translations\n");
			space_off();
			return false;
		}
		sleep_ms(1);
	}
	put(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR, SMMU_SCTLR_ON);
	space.on = true;
	put(&apps_smmu, "s2cr", s2cr, space.context);
	put(&apps_smmu, "smr", smr, sees);
	if (get(&apps_smmu, "smr", smr) != sees || (get(&apps_smmu, "s2cr", s2cr) & 0x300ff) != space.context ||
	    !(get(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR) & 1) ||
	    get(&apps_smmu_context, "ttbr0, low", SMMU_CB_TTBR0) != (uint32_t)table_root) {
		say("sound: THE SMMU DID NOT TAKE WHAT WAS WRITTEN: stream %#x is not going through context %u\n", AUDIO_STREAM,
		    space.context);
		space_off();            /* (nobody uses it now: what was written is put back, not left behind) */
		return false;
	}
	if (space.has_alt) {
		uint32_t smr2 = SMMU_SMR(space.match_alt), s2cr2 = SMMU_S2CR(space.match_alt);
		uint32_t sees2 = 1u << 31 | (uint32_t)AUDIO_STREAM_ALT_MASK << 16 | AUDIO_STREAM_ALT;

		put(&apps_smmu, "s2cr (alt)", s2cr2, space.context);
		put(&apps_smmu, "smr (alt)", smr2, sees2);
		if (get(&apps_smmu, "smr (alt)", smr2) != sees2 || (get(&apps_smmu, "s2cr (alt)", s2cr2) & 0x300ff) != space.context) {
			say("sound: THE SMMU DID NOT TAKE WHAT WAS WRITTEN: alt stream %#x is not going through context %u\n",
			    AUDIO_STREAM_ALT, space.context);
			space_off();
			return false;
		}
	}
	say("sound: THE AUDIO STREAM GOES THROUGH CONTEXT %u of the SMMU, with our page tables\n", space.context);
	return true;
}

static void
space_off(void)
{
	if (!space.on && !space.ctx_dirty) {
		return;
	}
	if (space.on) {
		space_faults();
		say("sound: the audio stream and context %u of the SMMU are put back as they were found\n", space.context);
		put(&apps_smmu, "smr", SMMU_SMR(space.match), space.old_smr);
		put(&apps_smmu, "s2cr", SMMU_S2CR(space.match), space.old_s2cr);
		if (space.has_alt) {
			put(&apps_smmu, "smr (alt)", SMMU_SMR(space.match_alt), space.old_smr_alt);
			put(&apps_smmu, "s2cr (alt)", SMMU_S2CR(space.match_alt), space.old_s2cr_alt);
		}
	}
	put(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR, 0);
	put(&apps_smmu_context, "tcr2", SMMU_CB_TCR2, space.old_tcr2);
	put(&apps_smmu_context, "tcr", SMMU_CB_TCR, space.old_tcr);
	put(&apps_smmu_context, "ttbr0, low", SMMU_CB_TTBR0, space.old_ttbr0_lo);
	put(&apps_smmu_context, "ttbr0, high", SMMU_CB_TTBR0 + 4, space.old_ttbr0_hi);
	put(&apps_smmu_context, "ttbr1, low", SMMU_CB_TTBR1, space.old_ttbr1_lo);
	put(&apps_smmu_context, "ttbr1, high", SMMU_CB_TTBR1 + 4, space.old_ttbr1_hi);
	put(&apps_smmu_context, "mair0", SMMU_CB_MAIR0, space.old_mair0);
	put(&apps_smmu_context, "mair1", SMMU_CB_MAIR1, space.old_mair1);
	put(&apps_smmu_context, "fsr", SMMU_CB_FSR, SMMU_FSR_ALL);
	if (space.on) {
		put(&apps_smmu_context, "tlbiasid", SMMU_CB_TLBIASID, space.context);
		put(&apps_smmu_context, "tlbsync", SMMU_CB_TLBSYNC, 1);
		for (unsigned i = 0; i < 100 && (rd(apps_smmu_context.base + SMMU_CB_TLBSTATUS) & 1); i++) {
			if (quiescing) {
				spin_us(10);
			} else {
				sleep_ms(1);
			}
		}
	}
	put(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR, space.old_sctlr);
	/*
	 * Restore CBA2R/CBAR last (while Stage-1 AArch64 context-bank registers above are still accessible).
	 * Never write CBAR.TYPE == 0 (Stage 2): on Qualcomm SMMU-500 under EL2/QHEE, non-secure EL1 writes
	 * selecting Stage 2 trap with an IMPDEF SError; leaving the disabled context in Stage 1 (with no SMR
	 * pointing to it and SCTLR.M == 0) is safe.
	 */
	put(&apps_smmu_second, "cba2r", SMMU_CBA2R(space.context), space.old_cba2r);
	if (((space.old_cbar >> 16) & 3u) != 0) {
		put(&apps_smmu_second, "cbar", SMMU_CBAR(space.context), space.old_cbar);
	}
	if (space.on) {
		get(&apps_smmu, "smr", SMMU_SMR(space.match));
	}
	space.on = false;
	space.ctx_dirty = false;
	/*
	 * The match register and the context are free again, and the Wi-Fi's start or the modem's (board/wifi.c,
	 * board/mpss.c) may take them before the next user of ours comes: that one looks for free ones again, and does
	 * not write its stream over somebody's.
	 */
	space.found = false;
	space.has_alt = false;
}

/*
 * The DSP's view of our memory is one: the sound's periods and the microphones' buffers behind them
 * (board/mic.c), through the same stream and context. Whoever comes first sets it up, whoever
 * leaves last takes it down. user: 0 the sound, 1 the microphones. With hakios_smmu_lock held.
 */
static uint32_t space_users;

static bool
shared_get(unsigned user)
{
	if (space_users == 0) {
		if (buffer == 0 && kmem_alloc(kernel_map, &buffer, SHARED_BYTES, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			buffer = 0;
			say("sound: no memory for the DSP's buffers\n");
			return false;
		}
		if (apps_smmu.phys == 0) {
			if (hakios_board() == NULL || hakios_board()->smmu.apps == 0) {
				say("sound: no apps SMMU address in board table\n");
				return false;
			}
			apps_smmu.phys = hakios_board()->smmu.apps;
		}
		if (!space.found && !space.passed && !space_find()) {
			return false;
		}
		if (!space.passed && !space.on && !space_on()) {
			space.found = false;    /* (the next try looks for free ones again, as after space_off()) */
			return false;
		}
		buffer_address = space.passed ? (kvtophys(buffer) | AUDIO_STREAM_BITS) : (AUDIO_ADDRESSES | AUDIO_STREAM_BITS);
		if (space.passed) {
			for (unsigned page = 1; page < SHARED_BYTES / 4096; page++) {
				if (kvtophys(buffer + 4096 * page) != kvtophys(buffer) + 4096 * page) {
					say("sound: the DSP's buffers are not one piece of memory, and the stream is not translated\n");
					return false;
				}
			}
		}
	}
	space_users |= 1u << user;
	return true;
}

static void
shared_put(unsigned user)
{
	if (!(space_users & 1u << user)) {
		return;
	}
	space_users &= ~(1u << user);
	if (space_users == 0) {
		space_off();
	}
}

bool
hakios_audio_dsp_memory(uintptr_t *memory, uint64_t *dsp_address, uint32_t *bytes)
{
	bool ok;

	lck_mtx_lock(&hakios_smmu_lock);
	ok = shared_get(1);
	lck_mtx_unlock(&hakios_smmu_lock);
	if (ok) {
		*memory = buffer + BUFFER_BYTES;
		*dsp_address = buffer_address + BUFFER_BYTES;
		*bytes = MIC_BYTES;
	}
	return ok;
}

void
hakios_audio_dsp_memory_put(void)
{
	lck_mtx_lock(&hakios_smmu_lock);
	shared_put(1);
	lck_mtx_unlock(&hakios_smmu_lock);
}

/* ---- ADM and ASM: the path and the stream --------------------------------------------------------------- */

#define ADM_CMD_DEVICE_OPEN_V5                  0x00010326u
#define ADM_CMDRSP_DEVICE_OPEN_V5               0x00010329u
#define ADM_CMD_DEVICE_CLOSE_V5                 0x00010327u
#define ADM_CMD_MATRIX_MAP_ROUTINGS_V5          0x00010325u
#define ADM_PATH_PLAYBACK                       1
#define ADM_MATRIX_AUDIO_RX                     0
#define ADM_TOPOLOGY_NONE                       0x00010312u
#define ADM_BITS                                24

#define ASM_CMD_SHARED_MEM_MAP_REGIONS          0x00010d92u
#define ASM_CMDRSP_SHARED_MEM_MAP_REGIONS       0x00010d93u
#define ASM_CMD_SHARED_MEM_UNMAP_REGIONS        0x00010d94u
#define ASM_STREAM_CMD_OPEN_WRITE_V3            0x00010db3u
#define ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2        0x00010d98u
#define ASM_SESSION_CMD_RUN_V2                  0x00010daau
#define ASM_DATA_CMD_WRITE_V2                   0x00010dabu
#define ASM_DATA_EVENT_WRITE_DONE_V2            0x00010d99u
#define ASM_SESSION_EVENT_RX_UNDERFLOW          0x00010c17u
#define ASM_STREAM_CMD_CLOSE                    0x00010bcdu
#define ASM_TOPOLOGY_NONE                       0x00010c68u
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2      0x00010da5u
#define ASM_SHMEM_4K_POOL                       3
#define SESSION                                 1
#define STREAM_PORT                             (SESSION << 8 | 1)
#define WRITE_TOKEN                             0x80000000u     /* | the period: what a write's "done" carries back */
#define PCM_CHANNEL_FL                          1
#define PCM_CHANNEL_FR                          2

static volatile bool stopping;          /* the run is ending: whatever plays stops */
static bool mapped, copp_open, stream_open;
static uint32_t map_handle, copp;
static volatile uint32_t returned;      /* the periods the DSP has said it is done with (a bit each) */
static volatile uint32_t written_done, underflows, write_errors;

/* The DSP's events: the "done" of every write, and underflows. On the link's thread. */
static bool
events(uint8_t service, __unused uint16_t port, uint32_t opcode, uint32_t token, const uint32_t *payload, uint32_t length)
{
	if (service != APR_SVC_ASM) {
		return false;
	}
	if (opcode == ASM_DATA_EVENT_WRITE_DONE_V2 && (token & WRITE_TOKEN)) {
		if (length >= 16 && payload[3] != 0) {
			OSIncrementAtomic((volatile SInt32 *)&write_errors);
		}
		OSIncrementAtomic((volatile SInt32 *)&written_done);
		OSBitOrAtomic(1u << (token & 31), &returned);
		thread_wakeup((event_t)&returned);
		return true;
	}
	if (opcode == APR_BASIC_RSP_RESULT && (token & WRITE_TOKEN)) {
		/* (a write the DSP refused outright: it answers it as a command) */
		OSIncrementAtomic((volatile SInt32 *)&write_errors);
		OSIncrementAtomic((volatile SInt32 *)&written_done);
		OSBitOrAtomic(1u << (token & 31), &returned);
		thread_wakeup((event_t)&returned);
		return true;
	}
	if (opcode == ASM_SESSION_EVENT_RX_UNDERFLOW) {
		OSIncrementAtomic((volatile SInt32 *)&underflows);
		return true;
	}
	return false;
}

static bool
stream_on(void)
{
	struct {
		uint16_t pool, regions;
		uint32_t property;
		uint32_t low, high, size;
	} __attribute__((packed)) map = { ASM_SHMEM_4K_POOL, 1, 0, (uint32_t)buffer_address, (uint32_t)(buffer_address >> 32),
		                          BUFFER_BYTES };
	struct {
		uint16_t flags, mode, endpoint1, endpoint2;
		uint32_t topology;
		uint16_t channels, bits;
		uint32_t rate;
		uint8_t map[8];
	} __attribute__((packed)) open = { 0, ADM_PATH_PLAYBACK, PORT, 0xffff, ADM_TOPOLOGY_NONE, 2, ADM_BITS, RATE,
		                           { PCM_CHANNEL_FL, PCM_CHANNEL_FR } };
	struct {
		uint32_t matrix, sessions;
		uint16_t session, copps;
		uint16_t copp[2];
	} __attribute__((packed)) route = { ADM_MATRIX_AUDIO_RX, 1, SESSION, 1, { 0, 0 } };
	struct {
		uint32_t flags;
		uint16_t sink, bits;
		uint32_t topology, format;
	} __attribute__((packed)) write = { 0, 0, 16, ASM_TOPOLOGY_NONE, ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2 };
	struct {
		uint32_t size;
		uint16_t channels, bits;
		uint32_t rate;
		uint16_t is_signed, reserved;
		uint8_t map[8];
	} __attribute__((packed)) format = { 20, 2, 16, RATE, 1, 0, { PCM_CHANNEL_FL, PCM_CHANNEL_FR } };
	uint32_t run[3] = { 0, 0, 0 };
	struct hakios_apr_answer answer;

	announce("the DSP is given our periods (ASM), a device path to the port (ADM) and a stream routed to it (ASM)");
	if (!command("our periods, mapped for the DSP", APR_SVC_ASM, 0, ASM_CMD_SHARED_MEM_MAP_REGIONS, &map, sizeof(map),
	    ASM_CMDRSP_SHARED_MEM_MAP_REGIONS, &answer)) {
		return false;
	}
	mapped = true;
	map_handle = answer.words[0];
	say("sound: our %u KB at %#llx are the DSP's handle %#x\n", BUFFER_BYTES / 1024, buffer_address, map_handle);
	if (!command("a device path to the port: playback, no processing, 2 channels of 24 bits at 48 kHz", APR_SVC_ADM, PORT,
	    ADM_CMD_DEVICE_OPEN_V5, &open, sizeof(open), ADM_CMDRSP_DEVICE_OPEN_V5, &answer)) {
		return false;
	}
	if (answer.words[0] != 0) {
		say("sound: the device path: REFUSED: %s\n", hakios_apr_status_name(answer.words[0]));
		return false;
	}
	copp_open = true;
	copp = answer.words[1] & 0xffff;        /* (the upper half is reserved) */
	route.copp[0] = (uint16_t)copp;
	say("sound: the device path is open: COPP %u\n", copp);
	if (!command("the stream, opened for writing: 16-bit linear PCM, no processing", APR_SVC_ASM, STREAM_PORT,
	    ASM_STREAM_CMD_OPEN_WRITE_V3, &write, sizeof(write), 0, NULL)) {
		return false;
	}
	stream_open = true;
	return command("session 1 routed to the device path", APR_SVC_ADM, 0, ADM_CMD_MATRIX_MAP_ROUTINGS_V5, &route, sizeof(route),
	           0, NULL) &&
	       command("the stream's format: 2 channels of 16 bits at 48 kHz, left and right", APR_SVC_ASM, STREAM_PORT,
	           ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2, &format, sizeof(format), 0, NULL) &&
	       command("the session, run", APR_SVC_ASM, STREAM_PORT, ASM_SESSION_CMD_RUN_V2, run, sizeof(run), 0, NULL);
}

static bool
stream_off(void)
{
	uint32_t handle = map_handle;

	if (stream_open) {
		if (!command("the stream, closed", APR_SVC_ASM, STREAM_PORT, ASM_STREAM_CMD_CLOSE, NULL, 0, 0, NULL)) {
			return false;
		}
		stream_open = false;
	}
	if (copp_open) {
		if (!command("the device path, closed", APR_SVC_ADM, (uint16_t)copp, ADM_CMD_DEVICE_CLOSE_V5, NULL, 0, 0, NULL)) {
			return false;
		}
		copp_open = false;
	}
	if (mapped) {
		if (!command("our periods, unmapped", APR_SVC_ASM, 0, ASM_CMD_SHARED_MEM_UNMAP_REGIONS, &handle, sizeof(handle), 0, NULL)) {
			return false;
		}
		mapped = false;
	}
	return true;
}

/* ---- AudioReach / GPR: PRM clocks + APM graph (SM8450+ when adsp { no-apr; }) ------------------------- */

#define GPR_APM_MODULE_IID                      0x00000001u
#define GPR_PRM_MODULE_IID                      0x00000002u
#define GPR_HOST_APM_PORT                       0x00002001u
#define GPR_HOST_PRM_PORT                       0x00002002u
#define GPR_HOST_DATA_PORT                      0x00002003u
#define GPR_WAIT_MS                             2000u

#define GPR_BASIC_RSP_RESULT                    0x02001005u
#define PRM_CMD_REQUEST_HW_RSC                  0x0100100fu
#define PRM_CMD_RELEASE_HW_RSC                  0x01001010u
#define PRM_CMD_RSP_REQUEST_HW_RSC              0x02001002u
#define PRM_CMD_RSP_RELEASE_HW_RSC              0x02001003u
#define PRM_PARAM_ID_RSC_AUDIO_HW_CLK           0x0800102cu
#define PRM_PARAM_ID_RSC_HW_CORE                0x08001032u
#define PRM_HW_CORE_ID_LPASS                    1u
#define PRM_CLK_ATTR_COUPLE_NO                  1u

#define APM_CMD_GRAPH_OPEN                      0x01001000u
#define APM_CMD_GRAPH_PREPARE                   0x01001001u
#define APM_CMD_GRAPH_START                     0x01001002u
#define APM_CMD_GRAPH_STOP                      0x01001003u
#define APM_CMD_GRAPH_CLOSE                     0x01001004u
#define APM_CMD_SET_CFG                         0x01001006u
#define APM_CMD_SHARED_MEM_MAP_REGIONS          0x0100100cu
#define APM_CMD_SHARED_MEM_UNMAP_REGIONS        0x0100100du
#define APM_CMD_RSP_SHARED_MEM_MAP_REGIONS      0x02001001u

#define APM_PARAM_ID_CONTAINER_CONFIG           0x08001000u
#define APM_PARAM_ID_SUB_GRAPH_CONFIG           0x08001001u
#define APM_PARAM_ID_MODULE_LIST                0x08001002u
#define APM_PARAM_ID_MODULE_PROP                0x08001003u
#define APM_PARAM_ID_MODULE_CONN                0x08001004u
#define APM_PARAM_ID_SUB_GRAPH_LIST             0x08001005u
#define APM_PARAM_ID_PCM_OUTPUT_FORMAT_CFG      0x08001008u
#define APM_PARAM_ID_MEDIA_FORMAT               0x0800100cu
#define APM_SG_PROP_ID_PERF_MODE                0x0800100eu
#define APM_SG_PROP_ID_DIRECTION                0x0800100fu
#define APM_SG_PROP_ID_SCENARIO_ID              0x08001010u
#define APM_CONT_PROP_ID_CAPABILITY_LIST        0x08001011u
#define APM_CONT_PROP_ID_GRAPH_POS              0x08001012u
#define APM_CONT_PROP_ID_STACK_SIZE             0x08001013u
#define APM_CONT_PROP_ID_PROC_DOMAIN            0x08001014u
#define APM_MOD_PROP_ID_PORT_INFO               0x08001015u
#define APM_PARAM_ID_HW_EP_MF_CFG               0x08001017u
#define APM_PARAM_ID_HW_EP_FRAME_SIZE_FACTOR    0x08001018u
#define APM_PARAM_ID_I2S_INTF_CFG               0x08001019u

#define AR_MODULE_ID_WR_SHARED_MEM_EP           0x07001000u
#define AR_MODULE_ID_PCM_CNV                    0x07001003u
#define AR_MODULE_ID_I2S_SINK                   0x0700100au
#define AR_DATA_CMD_WR_SHMEM_BUFFER_V2          0x0400100au
#define AR_DATA_RSP_WR_SHMEM_BUFFER_DONE_V2     0x05001004u

#define AR_SG_ID                                0x4001u
#define AR_CONT_STREAM_ID                       0x5001u
#define AR_CONT_DEV_ID                          0x5002u
#define AR_MOD_WR_SHMEM_IID                     0x6001u
#define AR_MOD_PCM_CNV_IID                      0x6002u
#define AR_MOD_I2S_SINK_IID                     0x6003u
#define AR_PORT_OUT                             1u
#define AR_PORT_IN                              2u
#define AR_DATA_FMT_FIXED_POINT                 1u
#define AR_MEDIA_FMT_PCM                        0x09001000u
#define AR_CONTAINER_TYPE_GENERIC               0x0b001001u
#define AR_WR_SHMEM_FLAGS_NONE                  0u
#define AR_PCM_DEINTERLEAVED_UNPACKED           3u

/*
 * Async GPR write tokens use a disjoint namespace (0x40000000..) from synchronous GPR auto-tokens
 * (0x80000001.. in board/adsp.c), tagged with a 16-bit stream generation and period index.
 */
#define GPR_WRITE_TOKEN_TAG                     0x40000000u
#define GPR_WRITE_TOKEN_MASK                    0xf0000000u
#define GPR_WRITE_GEN_SHIFT                     8u
#define GPR_WRITE_GEN_MASK                      0x00ffff00u
#define GPR_WRITE_PERIOD_MASK                   0x000000ffu

static bool prm_core_on, prm_clk_on, gpr_graph_open, gpr_graph_started;
static volatile uint32_t gpr_stream_gen, outstanding_periods;
static bool gpr_done_logged;

static uint32_t
prm_mi2s_ibit_clock(uint32_t intf)
{
	static const uint32_t clocks[5] = { 0x100u, 0x102u, 0x104u, 0x106u, 0x10bu };

	return intf < 5u ? clocks[intf] : clocks[0];
}

static bool
gpr_command(const char *what, uint32_t src_port, uint32_t dst_port, uint32_t opcode, const void *payload, uint32_t length,
    uint32_t wanted, uint32_t min_bytes, struct hakios_gpr_answer *answer)
{
	struct hakios_gpr_answer local;

	if (answer == NULL) {
		answer = &local;
	}
	snprintf(last_write, sizeof(last_write), "sent GPR %s (opcode %#x)", what, opcode);
	if (!hakios_adsp_gpr_ready()) {
		say("sound: %s: AudioReach GPR channel is not ready\n", what);
		return false;
	}
	if (!hakios_adsp_gpr(src_port, dst_port, 0, opcode, payload, length, GPR_WAIT_MS, answer)) {
		say("sound: %s (GPR opcode %#x to port %#x): NO ANSWER\n", what, opcode, dst_port);
		return false;
	}
	if (answer->opcode == GPR_BASIC_RSP_RESULT && answer->copied >= 8u && answer->words[0] == opcode) {
		say("sound: %s: %s%s\n", what, answer->words[1] == 0 ? "done" : "REFUSED: ", answer->words[1] == 0 ? "" :
		    hakios_apr_status_name(answer->words[1]));
		return answer->words[1] == 0 && wanted == 0;
	}
	if (wanted != 0 && answer->opcode == wanted && answer->copied >= min_bytes) {
		return true;
	}
	say("sound: %s: unexpected GPR answer: opcode %#x, %u bytes (%u copied): %#x %#x\n", what, answer->opcode,
	    answer->length, answer->copied, answer->words[0], answer->words[1]);
	return false;
}

static bool
prm_resource(const char *what, bool request, uint32_t param_id, const void *body, uint32_t body_len)
{
	uint8_t packet[16 + 16 + 32];
	uint32_t *w = (uint32_t *)packet;
	uint32_t opcode = request ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC;
	uint32_t rsp = request ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC;
	struct hakios_gpr_answer answer;

	if (body_len > 32u) {
		return false;
	}
	bzero(packet, sizeof(packet));
	/* apm_cmd_header (16 bytes) */
	w[3] = 16u + body_len;
	/* apm_module_param_data (16 bytes) */
	w[4] = GPR_PRM_MODULE_IID;
	w[5] = param_id;
	w[6] = body_len;
	memcpy(packet + 32, body, body_len);
	if (!gpr_command(what, GPR_HOST_PRM_PORT, GPR_PRM_MODULE_IID, opcode, packet, 32u + body_len, rsp, 8u, &answer)) {
		return false;
	}
	if (answer.words[0] != param_id || answer.words[1] != 0) {
		say("sound: %s: PRM REFUSED (param %#x, status %#x: %s)\n", what, answer.words[0], answer.words[1],
		    hakios_apr_status_name(answer.words[1]));
		return false;
	}
	say("sound: %s: done\n", what);
	return true;
}

static bool
gpr_port_on(void)
{
	uint32_t core_id = PRM_HW_CORE_ID_LPASS;
	uint32_t clk_id = prm_mi2s_ibit_clock(TDM);
	struct {
		uint32_t num_clk_id;
		uint32_t clk_id;
		uint32_t clk_freq;
		uint32_t clk_attri;
		uint32_t clk_root;
	} __attribute__((packed)) clk_req = { 1u, clk_id, RATE * SLOT_BITS * SLOTS, PRM_CLK_ATTR_COUPLE_NO, 0u };

	say("sound: AudioReach MI2S interface %u (speaker { } tdm): PRM clock %#x at %u Hz\n", TDM, clk_id, clk_req.clk_freq);
	announce("the DSP is asked for the LPASS HW core vote and MI2S bit clock (PRM)");
	prm_core_on = prm_resource("LPASS HW core vote, on", true, PRM_PARAM_ID_RSC_HW_CORE, &core_id, sizeof(core_id));
	if (!prm_core_on) {
		return false;
	}
	prm_clk_on = prm_resource("MI2S bit clock at 3.072 MHz, on", true, PRM_PARAM_ID_RSC_AUDIO_HW_CLK, &clk_req,
	    sizeof(clk_req));
	return prm_clk_on;
}

static void
gpr_port_off(void)
{
	if (prm_clk_on) {
		uint32_t clk_rel[2] = { 1u, prm_mi2s_ibit_clock(TDM) };

		prm_resource("MI2S bit clock, off", false, PRM_PARAM_ID_RSC_AUDIO_HW_CLK, clk_rel, sizeof(clk_rel));
		prm_clk_on = false;
	}
	if (prm_core_on) {
		uint32_t core_id = PRM_HW_CORE_ID_LPASS;

		prm_resource("LPASS HW core vote, off", false, PRM_PARAM_ID_RSC_HW_CORE, &core_id, sizeof(core_id));
		prm_core_on = false;
	}
}

static bool
gpr_sg_cmd(const char *what, uint32_t opcode)
{
	uint32_t pkt[10] = {
		0u, 0u, 0u, 24u,                                /* apm_cmd_header */
		GPR_APM_MODULE_IID, APM_PARAM_ID_SUB_GRAPH_LIST, 8u, 0u,
		1u, AR_SG_ID,
	};

	return gpr_command(what, GPR_HOST_APM_PORT, GPR_APM_MODULE_IID, opcode, pkt, sizeof(pkt), 0, 0, NULL);
}

static void
put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static void
put_le16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static bool
gpr_graph_open_try(uint32_t stream_cap, uint32_t dev_cap)
{
	/*
	 * 5 APM parameter blocks, each 8-byte aligned (64 + 144 + 72 + 96 + 56 = 432 bytes) behind
	 * the 16-byte apm_cmd_header = 448 bytes total.
	 */
	uint8_t buf[16 + 432];
	uint8_t *p;

	bzero(buf, sizeof(buf));
	put_le32(buf + 12, 432u);

	/* 1. SUB_GRAPH_CONFIG (64 bytes, param_size = 48) */
	p = buf + 16;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_SUB_GRAPH_CONFIG);
	put_le32(p + 8, 48u);
	put_le32(p + 16, 1u);                           /* num_sub_graphs */
	put_le32(p + 20, AR_SG_ID);
	put_le32(p + 24, 3u);                           /* num_sub_graph_prop */
	put_le32(p + 28, APM_SG_PROP_ID_PERF_MODE);
	put_le32(p + 32, 4u);
	put_le32(p + 36, 1u);                           /* LOW_POWER */
	put_le32(p + 40, APM_SG_PROP_ID_DIRECTION);
	put_le32(p + 44, 4u);
	put_le32(p + 48, 2u);                           /* RX */
	put_le32(p + 52, APM_SG_PROP_ID_SCENARIO_ID);
	put_le32(p + 56, 4u);
	put_le32(p + 60, 1u);                           /* AUDIO_PLAYBACK */

	/* 2. CONTAINER_CONFIG (144 bytes, param_size = 128; 20B hdr + 2 containers x 60 bytes + 4 pad) */
	p = buf + 16 + 64;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_CONTAINER_CONFIG);
	put_le32(p + 8, 128u);
	put_le32(p + 16, 2u);                           /* num_containers */
	/* Container 0: stream (POS_STREAM=1, stack 4096, ADSP=2) */
	put_le32(p + 20, AR_CONT_STREAM_ID);
	put_le32(p + 24, 4u);
	put_le32(p + 28, APM_CONT_PROP_ID_CAPABILITY_LIST);
	put_le32(p + 32, 8u);
	put_le32(p + 36, 1u);
	put_le32(p + 40, stream_cap);
	put_le32(p + 44, APM_CONT_PROP_ID_GRAPH_POS);
	put_le32(p + 48, 4u);
	put_le32(p + 52, 1u);                           /* GRAPH_POS_STREAM */
	put_le32(p + 56, APM_CONT_PROP_ID_STACK_SIZE);
	put_le32(p + 60, 4u);
	put_le32(p + 64, 4096u);
	put_le32(p + 68, APM_CONT_PROP_ID_PROC_DOMAIN);
	put_le32(p + 72, 4u);
	put_le32(p + 76, 2u);                           /* PROC_DOMAIN_ADSP */
	/* Container 1: device endpoint (POS_GLOBAL_DEV=4, stack 2048, ADSP=2) */
	put_le32(p + 80, AR_CONT_DEV_ID);
	put_le32(p + 84, 4u);
	put_le32(p + 88, APM_CONT_PROP_ID_CAPABILITY_LIST);
	put_le32(p + 92, 8u);
	put_le32(p + 96, 1u);
	put_le32(p + 100, dev_cap);
	put_le32(p + 104, APM_CONT_PROP_ID_GRAPH_POS);
	put_le32(p + 108, 4u);
	put_le32(p + 112, 4u);                          /* GRAPH_POS_GLOBAL_DEV */
	put_le32(p + 116, APM_CONT_PROP_ID_STACK_SIZE);
	put_le32(p + 120, 4u);
	put_le32(p + 124, 2048u);
	put_le32(p + 128, APM_CONT_PROP_ID_PROC_DOMAIN);
	put_le32(p + 132, 4u);
	put_le32(p + 136, 2u);                          /* PROC_DOMAIN_ADSP */

	/* 3. MODULE_LIST (72 bytes, param_size = 56; 20 + 28 + 20 = 68 + 4 pad) */
	p = buf + 16 + 64 + 144;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_MODULE_LIST);
	put_le32(p + 8, 56u);
	put_le32(p + 16, 2u);                           /* num_modules_list */
	/* list 0: container AR_CONT_STREAM_ID, 2 modules (WR_SHMEM, PCM_CNV) */
	put_le32(p + 20, AR_SG_ID);
	put_le32(p + 24, AR_CONT_STREAM_ID);
	put_le32(p + 28, 2u);
	put_le32(p + 32, AR_MODULE_ID_WR_SHARED_MEM_EP);
	put_le32(p + 36, AR_MOD_WR_SHMEM_IID);
	put_le32(p + 40, AR_MODULE_ID_PCM_CNV);
	put_le32(p + 44, AR_MOD_PCM_CNV_IID);
	/* list 1: container AR_CONT_DEV_ID, 1 module (I2S_SINK) */
	put_le32(p + 48, AR_SG_ID);
	put_le32(p + 52, AR_CONT_DEV_ID);
	put_le32(p + 56, 1u);
	put_le32(p + 60, AR_MODULE_ID_I2S_SINK);
	put_le32(p + 64, AR_MOD_I2S_SINK_IID);

	/* 4. MODULE_PROP (96 bytes, param_size = 80; 20 + 3 x 24 = 92 + 4 pad) */
	p = buf + 16 + 64 + 144 + 72;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_MODULE_PROP);
	put_le32(p + 8, 80u);
	put_le32(p + 16, 3u);                           /* num_modules_prop_cfg */
	/* WR_SHMEM: max_ip=0, max_op=1 */
	put_le32(p + 20, AR_MOD_WR_SHMEM_IID);
	put_le32(p + 24, 1u);
	put_le32(p + 28, APM_MOD_PROP_ID_PORT_INFO);
	put_le32(p + 32, 8u);
	put_le32(p + 36, 0u);
	put_le32(p + 40, 1u);
	/* PCM_CNV: max_ip=1, max_op=1 */
	put_le32(p + 44, AR_MOD_PCM_CNV_IID);
	put_le32(p + 48, 1u);
	put_le32(p + 52, APM_MOD_PROP_ID_PORT_INFO);
	put_le32(p + 56, 8u);
	put_le32(p + 60, 1u);
	put_le32(p + 64, 1u);
	/* I2S_SINK: max_ip=1, max_op=0 */
	put_le32(p + 68, AR_MOD_I2S_SINK_IID);
	put_le32(p + 72, 1u);
	put_le32(p + 76, APM_MOD_PROP_ID_PORT_INFO);
	put_le32(p + 80, 8u);
	put_le32(p + 84, 1u);
	put_le32(p + 88, 0u);

	/* 5. MODULE_CONN (56 bytes, param_size = 40; 20 + 2 x 16 = 52 + 4 pad) */
	p = buf + 16 + 64 + 144 + 72 + 96;
	put_le32(p + 0, GPR_APM_MODULE_IID);
	put_le32(p + 4, APM_PARAM_ID_MODULE_CONN);
	put_le32(p + 8, 40u);
	put_le32(p + 16, 2u);                           /* num_connections */
	/* WR_SHMEM(out=1) -> PCM_CNV(in=2) */
	put_le32(p + 20, AR_MOD_WR_SHMEM_IID);
	put_le32(p + 24, AR_PORT_OUT);
	put_le32(p + 28, AR_MOD_PCM_CNV_IID);
	put_le32(p + 32, AR_PORT_IN);
	/* PCM_CNV(out=1) -> I2S_SINK(in=2) */
	put_le32(p + 36, AR_MOD_PCM_CNV_IID);
	put_le32(p + 40, AR_PORT_OUT);
	put_le32(p + 44, AR_MOD_I2S_SINK_IID);
	put_le32(p + 48, AR_PORT_IN);

	return gpr_command("AudioReach graph opened (WR_SHMEM -> PCM_CNV -> I2S_SINK)", GPR_HOST_APM_PORT,
	    GPR_APM_MODULE_IID, APM_CMD_GRAPH_OPEN, buf, sizeof(buf), 0, 0, NULL);
}

static bool
gpr_graph_open_send(void)
{
	/* AudioReach SPF v11+ (SM8550..SM8850) expects generic container type 0x0B001001; fall back to legacy 1/3 if refused. */
	if (gpr_graph_open_try(AR_CONTAINER_TYPE_GENERIC, AR_CONTAINER_TYPE_GENERIC)) {
		return true;
	}
	if (!hakios_adsp_gpr_ready()) {
		return false;
	}
	say("sound: retrying AudioReach GRAPH_OPEN with legacy container capability IDs (1/3)\n");
	return gpr_graph_open_try(1u, 3u);
}

/*
 * AudioReach APM_CMD_SET_CFG packs apm_module_param_data_t blocks on 8-byte aligned offsets with
 * trailing zero padding, while param_size carries each parameter struct's exact unpadded byte size
 * (per Qualcomm SPF/AGM apm_api.h: 12B, 12B, 4B, 30B, 30B inside 32B/32B/24B/48B/48B slots).
 */
static bool
gpr_configure_modules(void)
{
	/* 1. I2S_SINK: I2S_INTF_CFG (32B) + HW_EP_MF_CFG (32B) + FRAME_SIZE_FACTOR (24B) = 88B + 16B hdr */
	uint8_t i2s_pkt[16 + 88];
	/* 2. PCM_CNV: PCM_OUTPUT_FORMAT_CFG (48B) + 16B hdr */
	uint8_t pcm_pkt[16 + 48];
	/* 3. WR_SHARED_MEM_EP: PARAM_ID_MEDIA_FORMAT (48B) + 16B hdr, sent to AR_MOD_WR_SHMEM_IID */
	uint8_t shm_pkt[16 + 48];
	uint16_t sd_line = hakios_board()->speaker.i2s_sd_line != 0 ? hakios_board()->speaker.i2s_sd_line : 1u;
	uint8_t *p;

	bzero(i2s_pkt, sizeof(i2s_pkt));
	put_le32(i2s_pkt + 12, 88u);
	/* PARAM_ID_I2S_INTF_CFG (32B aligned block, param_size=12) */
	p = i2s_pkt + 16;
	put_le32(p + 0, AR_MOD_I2S_SINK_IID);
	put_le32(p + 4, APM_PARAM_ID_I2S_INTF_CFG);
	put_le32(p + 8, 12u);
	put_le32(p + 16, 0u);                           /* LPAIF = 0 */
	put_le32(p + 20, TDM);                          /* I2S_INTF_TYPE_* */
	put_le16(p + 24, sd_line);                      /* I2S_SD0=1 .. I2S_SD3=4 */
	put_le16(p + 26, 1u);                           /* CONFIG_I2S_WS_SRC_INTERNAL */
	/* PARAM_ID_HW_EP_MF_CFG (32B aligned block, param_size=12; 24-bit in 32-bit I2S slots per SPF/ACDB) */
	p = i2s_pkt + 16 + 32;
	put_le32(p + 0, AR_MOD_I2S_SINK_IID);
	put_le32(p + 4, APM_PARAM_ID_HW_EP_MF_CFG);
	put_le32(p + 8, 12u);
	put_le32(p + 16, RATE);
	put_le16(p + 20, 24u);
	put_le16(p + 22, 2u);
	put_le32(p + 24, AR_DATA_FMT_FIXED_POINT);
	/* PARAM_ID_HW_EP_FRAME_SIZE_FACTOR (24B aligned block, param_size=4) */
	p = i2s_pkt + 16 + 64;
	put_le32(p + 0, AR_MOD_I2S_SINK_IID);
	put_le32(p + 4, APM_PARAM_ID_HW_EP_FRAME_SIZE_FACTOR);
	put_le32(p + 8, 4u);
	put_le32(p + 16, 1u);
	say("sound: configuring I2S_SINK (48 kHz, 24-bit stereo, SD%u, internal WS)\n", sd_line - 1u);
	if (!gpr_command("I2S_SINK configured", GPR_HOST_APM_PORT,
	    GPR_APM_MODULE_IID, APM_CMD_SET_CFG, i2s_pkt, sizeof(i2s_pkt), 0, 0, NULL)) {
		return false;
	}

	bzero(pcm_pkt, sizeof(pcm_pkt));
	put_le32(pcm_pkt + 12, 48u);
	p = pcm_pkt + 16;
	put_le32(p + 0, AR_MOD_PCM_CNV_IID);
	put_le32(p + 4, APM_PARAM_ID_PCM_OUTPUT_FORMAT_CFG);
	put_le32(p + 8, 30u);                           /* 0x1c + num_channels (8-byte padded to 32B) */
	put_le32(p + 16, AR_DATA_FMT_FIXED_POINT);
	put_le32(p + 20, AR_MEDIA_FMT_PCM);
	put_le32(p + 24, 18u);                          /* 0x10 + num_channels */
	put_le16(p + 28, 24u);                          /* bit_width */
	put_le16(p + 30, 1u);                           /* PCM_LSB_ALIGNED */
	put_le16(p + 32, 32u);                          /* bits_per_sample (Q27 unpacked in 32-bit words) */
	put_le16(p + 34, 27u);                          /* q_factor (SPF internal 24-bit Q27 format) */
	put_le16(p + 36, 1u);                           /* PCM_LITTLE_ENDIAN */
	put_le16(p + 38, AR_PCM_DEINTERLEAVED_UNPACKED); /* internal SPF graph format */
	put_le16(p + 40, 0u);                           /* reserved */
	put_le16(p + 42, 2u);                           /* num_channels */
	p[44] = PCM_CHANNEL_FL;
	p[45] = PCM_CHANNEL_FR;
	if (!gpr_command("PCM_CNV output format (24-bit Q27 deinterleaved stereo LE)", GPR_HOST_APM_PORT,
	    GPR_APM_MODULE_IID, APM_CMD_SET_CFG, pcm_pkt, sizeof(pcm_pkt), 0, 0, NULL)) {
		return false;
	}

	bzero(shm_pkt, sizeof(shm_pkt));
	put_le32(shm_pkt + 12, 48u);
	p = shm_pkt + 16;
	put_le32(p + 0, AR_MOD_WR_SHMEM_IID);
	put_le32(p + 4, APM_PARAM_ID_MEDIA_FORMAT);
	put_le32(p + 8, 30u);                           /* 0x1c + num_channels (8-byte padded to 32B) */
	put_le32(p + 16, AR_DATA_FMT_FIXED_POINT);
	put_le32(p + 20, AR_MEDIA_FMT_PCM);
	put_le32(p + 24, 18u);                          /* sizeof(payload_media_fmt_pcm) + 2 */
	put_le32(p + 28, RATE);
	put_le16(p + 32, 16u);                          /* bit_width */
	put_le16(p + 34, 1u);                           /* PCM_LSB_ALIGNED */
	put_le16(p + 36, 16u);                          /* bits_per_sample */
	put_le16(p + 38, 15u);                          /* q_factor */
	put_le16(p + 40, 1u);                           /* PCM_LITTLE_ENDIAN */
	put_le16(p + 42, 2u);                           /* num_channels */
	p[44] = PCM_CHANNEL_FL;
	p[45] = PCM_CHANNEL_FR;
	return gpr_command("WR_SHMEM media format (16-bit stereo 48 kHz)", GPR_HOST_DATA_PORT, AR_MOD_WR_SHMEM_IID,
	    APM_CMD_SET_CFG, shm_pkt, sizeof(shm_pkt), 0, 0, NULL);
}

static bool
gpr_events(uint32_t src_port, uint32_t dest_port, uint32_t opcode, uint32_t token, const uint32_t *payload,
    uint32_t length)
{
	uint32_t gen, period, bit;

	if (dest_port != GPR_HOST_DATA_PORT || src_port != AR_MOD_WR_SHMEM_IID) {
		return false;
	}
	if ((token & GPR_WRITE_TOKEN_MASK) != GPR_WRITE_TOKEN_TAG) {
		return false;
	}
	gen = (token & GPR_WRITE_GEN_MASK) >> GPR_WRITE_GEN_SHIFT;
	period = token & GPR_WRITE_PERIOD_MASK;
	if (gen == 0 || gen != (__atomic_load_n(&gpr_stream_gen, __ATOMIC_ACQUIRE) & 0xffffu) || period >= PERIODS) {
		return true;                    /* stale or out-of-range completion: consume without completing a period */
	}
	bit = 1u << period;
	if (opcode == AR_DATA_RSP_WR_SHMEM_BUFFER_DONE_V2) {
		uint64_t expected_addr = buffer_address + 4096ull * period;
		bool bad;

		if ((__atomic_load_n(&outstanding_periods, __ATOMIC_ACQUIRE) & bit) == 0) {
			return true;            /* duplicate completion: ignore */
		}
		if (!gpr_done_logged) {
			gpr_done_logged = true;
			say("sound: first V2 DONE (%u B): addr=%#x:%#x handle=%#x status=%#x\n", length,
			    length >= 4u ? payload[0] : 0u, length >= 8u ? payload[1] : 0u,
			    length >= 12u ? payload[2] : 0u, length >= 16u ? payload[3] : 0u);
		}
		bad = length < 16u || payload[0] != (uint32_t)expected_addr ||
		    payload[1] != (uint32_t)(expected_addr >> 32) || payload[2] != map_handle || payload[3] != 0;
		if (bad) {
			OSIncrementAtomic((volatile SInt32 *)&write_errors);
		}
		OSBitAndAtomic(~bit, &outstanding_periods);
		OSIncrementAtomic((volatile SInt32 *)&written_done);
		OSBitOrAtomic(bit, &returned);
		thread_wakeup((event_t)&returned);
		return true;
	}
	if (opcode == GPR_BASIC_RSP_RESULT && length >= 8u && payload[0] == AR_DATA_CMD_WR_SHMEM_BUFFER_V2) {
		if ((__atomic_load_n(&outstanding_periods, __ATOMIC_ACQUIRE) & bit) == 0) {
			return true;
		}
		OSBitAndAtomic(~bit, &outstanding_periods);
		OSIncrementAtomic((volatile SInt32 *)&write_errors);
		OSIncrementAtomic((volatile SInt32 *)&written_done);
		OSBitOrAtomic(bit, &returned);
		thread_wakeup((event_t)&returned);
		return true;
	}
	return false;
}

static uint32_t
gpr_next_stream_gen(void)
{
	uint32_t next = (gpr_stream_gen + 1u) & 0xffffu;

	if (next == 0) {
		next = 1u;
	}
	__atomic_store_n(&gpr_stream_gen, next, __ATOMIC_RELEASE);
	__atomic_store_n(&outstanding_periods, 0u, __ATOMIC_RELEASE);
	return next;
}

static bool
gpr_stream_on(void)
{
	struct {
		uint16_t pool, regions;
		uint32_t property;
		uint32_t low, high, size;
	} __attribute__((packed)) map = { ASM_SHMEM_4K_POOL, 1, 0, (uint32_t)buffer_address,
		                          (uint32_t)(buffer_address >> 32), BUFFER_BYTES };
	struct hakios_gpr_answer answer;

	gpr_done_logged = false;
	(void)gpr_next_stream_gen();
	announce("the DSP is given our periods and AudioReach playback graph (APM)");
	if (!gpr_command("our periods, mapped for APM", GPR_HOST_APM_PORT, GPR_APM_MODULE_IID,
	    APM_CMD_SHARED_MEM_MAP_REGIONS, &map, sizeof(map), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS, 4u, &answer)) {
		return false;
	}
	mapped = true;
	map_handle = answer.words[0];
	say("sound: our %u KB at %#llx are APM handle %#x\n", BUFFER_BYTES / 1024, buffer_address, map_handle);
	if (!gpr_graph_open_send()) {
		return false;
	}
	gpr_graph_open = true;
	if (!gpr_configure_modules()) {
		return false;
	}
	if (!gpr_sg_cmd("AudioReach graph prepared", APM_CMD_GRAPH_PREPARE) ||
	    !gpr_sg_cmd("AudioReach graph started", APM_CMD_GRAPH_START)) {
		return false;
	}
	gpr_graph_started = true;
	return true;
}

static bool
gpr_stream_off(void)
{
	uint32_t handle = map_handle;

	__atomic_store_n(&gpr_stream_gen, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&outstanding_periods, 0u, __ATOMIC_RELEASE);
	if (gpr_graph_started) {
		if (!gpr_sg_cmd("AudioReach graph stopped", APM_CMD_GRAPH_STOP)) {
			return false;
		}
		gpr_graph_started = false;
	}
	if (gpr_graph_open) {
		if (!gpr_sg_cmd("AudioReach graph closed", APM_CMD_GRAPH_CLOSE)) {
			return false;
		}
		gpr_graph_open = false;
	}
	if (mapped) {
		if (!gpr_command("our periods, unmapped from APM", GPR_HOST_APM_PORT, GPR_APM_MODULE_IID,
		    APM_CMD_SHARED_MEM_UNMAP_REGIONS, &handle, sizeof(handle), 0, 0, NULL)) {
			return false;
		}
		mapped = false;
	}
	return true;
}

/* ---- the test tone ----------------------------------------------------------------------------------- */

/* 1 kHz at 48 kHz, -20 dBFS (a peak of 3277): one cycle */
static const int16_t tone[48] = {
	0, 428, 848, 1254, 1638, 1995, 2317, 2600, 2838, 3028, 3165, 3249,
	3277, 3249, 3165, 3028, 2838, 2600, 2317, 1995, 1638, 1254, 848, 428,
	0, -428, -848, -1254, -1638, -1995, -2317, -2600, -2838, -3028, -3165, -3249,
	-3277, -3249, -3165, -3028, -2838, -2600, -2317, -1995, -1638, -1254, -848, -428,
};
static uint32_t tone_at;

static void
period_fill(unsigned period, bool silent, bool guarded)
{
	int16_t *samples = (int16_t *)(buffer + 4096 * period);

	for (unsigned frame = 0; frame < PERIOD_FRAMES; frame++) {
		int16_t sample = silent ? 0 : tone[tone_at++ % 48];

		samples[2 * frame] = sample;
		samples[2 * frame + 1] = sample;
	}
	if (guarded) {
		hakios_guard_process(samples, PERIOD_FRAMES);
	}
	/* the DSP reads memory, not our caches */
	hakios_cache_clean((uintptr_t)samples, (uintptr_t)samples + PERIOD_BYTES);
}

static bool
period_write(unsigned period)
{
	uint64_t addr = buffer_address + 4096ull * period;

	if (use_gpr()) {
		uint32_t gen = __atomic_load_n(&gpr_stream_gen, __ATOMIC_ACQUIRE) & 0xffffu;
		uint32_t tok = GPR_WRITE_TOKEN_TAG | (gen << GPR_WRITE_GEN_SHIFT) | (period & GPR_WRITE_PERIOD_MASK);
		uint32_t bit = 1u << period;
		uint32_t write[11] = {
			(uint32_t)addr, (uint32_t)(addr >> 32),
			map_handle, PERIOD_BYTES,
			0u, 0u, AR_WR_SHMEM_FLAGS_NONE,
			0u, 0u, 0u, 0u,
		};
		bool ok;

		if (gen == 0 || period >= PERIODS) {
			return false;
		}
		OSBitOrAtomic(bit, &outstanding_periods);
		ok = hakios_adsp_gpr(GPR_HOST_DATA_PORT, AR_MOD_WR_SHMEM_IID, tok,
		    AR_DATA_CMD_WR_SHMEM_BUFFER_V2, write, sizeof(write), 0, NULL);
		if (!ok) {
			OSBitAndAtomic(~bit, &outstanding_periods);
		}
		return ok;
	}
	{
		uint32_t write[8] = { (uint32_t)addr, (uint32_t)(addr >> 32), map_handle, PERIOD_BYTES, period, 0, 0, 0 };

		return hakios_adsp_apr(APR_SVC_ASM, STREAM_PORT, WRITE_TOKEN | period, ASM_DATA_CMD_WRITE_V2, write, sizeof(write),
		    0, NULL);
	}
}

/*
 * The tone, written period after period as the DSP gives them back, for `ms'; then silence until
 * the DSP has given every period back. What came back and how fast is said.
 */
static bool
play(uint32_t ms, bool amplifiers)
{
	uint64_t began, last_look, ended;
	uint32_t sent = 0, done_before = written_done, errors_before = write_errors, healthy_looks = 0;
	bool ok = true, tone_over = false;

	returned = 0;
	__atomic_store_n(&outstanding_periods, 0u, __ATOMIC_RELEASE);
	tone_at = 0;
	if (amplifiers) {
		int16_t prime[2] = { 0, 0 };

		hakios_guard_configure(true, 0);
		hakios_guard_attenuation(below < guard_as ? below : guard_as);
		hakios_guard_monitor(speaker_digital_below());
		hakios_guard_process(prime, 1); /* latch guard.level before period 0 */
	}
	for (unsigned p = 0; p < PERIODS; p++) {
		period_fill(p, false, amplifiers);
	}
	began = last_look = now_us();
	for (unsigned p = 0; p < PERIODS; p++) {
		if (!period_write(p)) {
			say("sound: the write of period %u could not be sent\n", p);
			if (amplifiers) {
				hakios_guard_monitor(0);
				hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
			}
			return false;
		}
		sent++;
	}
	for (;;) {
		uint32_t back = returned;
		uint64_t now = now_us();

		if (back != 0) {
			OSBitAndAtomic(~back, &returned);
			for (unsigned p = 0; p < PERIODS; p++) {
				if (!(back & 1u << p) || tone_over) {
					continue;
				}
				period_fill(p, false, amplifiers);
				if (!period_write(p)) {
					say("sound: the write of period %u could not be sent\n", p);
					ok = false;
					tone_over = true;
					break;
				}
				sent++;
			}
		}
		if (!tone_over && (now - began >= ms * 1000ull || stopping)) {
			tone_over = true;
		}
		if (tone_over && written_done - done_before >= sent) {
			break;
		}
		if (now - began > ms * 1000ull + 2000000) {
			say("sound: THE DSP HAS NOT GIVEN EVERY PERIOD BACK 2 s after the end (%u of %u)\n", written_done - done_before,
			    sent);
			ok = false;
			break;
		}
		if (written_done == done_before && now - began > 1000000) {
			say("sound: THE DSP HAS GIVEN NO PERIOD BACK IN A SECOND\n");
			ok = false;
			break;
		}
		if (amplifiers && now - last_look >= 200000) {
			last_look = now;
			healthy_looks++;
			if (!speaker_healthy()) {
				ok = false;
				tone_over = true;
			}
		}
		assert_wait_timeout((event_t)&returned, THREAD_UNINT, 20, NSEC_PER_MSEC);
		if (stopping || returned != 0) {
			clear_wait(current_thread(), THREAD_AWAKENED);
		} else {
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
	ended = now_us();
	if (amplifiers) {
		hakios_guard_monitor(0);
		hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
	}
	if (write_errors != errors_before) {
		ok = false;
	}
	{
		uint32_t done = written_done - done_before;
		uint64_t frames = (uint64_t)done * PERIOD_FRAMES, us = ended - began;

		say("sound: %u periods written, %u given back (%u with an error), %u underflows, in %llu ms: the DSP took %llu frames a "
		    "second%s\n", sent, done, write_errors - errors_before, underflows, us / 1000, us ? frames * 1000000 / us : 0,
		    amplifiers ? "" : " (the amplifiers off: nothing to hear)");
		if (amplifiers) {
			say("sound: the amplifiers' status looked at %u times while it played\n", healthy_looks);
		}
	}
	return ok;
}

/* ---- sound=4: what Darwin plays ------------------------------------------------------------------------------ */

/*
 * /dev/hakios-audio's writer (the audio server's real-time thread, board/audio.c) puts frames
 * into a ring and does not wait; the feeder, a thread of ours, takes them from there into each
 * period the DSP gives back (and silence when there is nothing), so the stream never stops
 * while the run lasts. The amplifiers are only on while there is sound: the watcher starts them
 * (and fades them in to sound_below) when a write is not silence, and stops them after three
 * seconds of silence or no writes.
 */
#define RING_FRAMES             32768           /* 0.68 s; a power of two, the indices run on and wrap */
#define SILENCE                 8               /* samples no larger than this are silence (as board/audio.c's) */
#define QUIET_BEFORE_OFF_US     3000000ull
#define RESUME_LEAD_PERIODS     4u              /* 80 ms silent lead-in on resume so amps power up before first audio frame */
#define WATCH_IDLE_WAIT_MS      250u            /* idle watcher poll cadence (wakes immediately on last_sound_us) */

static int16_t ring[RING_FRAMES * 2];
static volatile uint32_t ring_head, ring_tail;  /* frames: written by the sink, taken by the feeder */
static volatile uint64_t last_sound_us;         /* when the latest write that was not silence came */
static volatile uint32_t sound_seq;             /* monotonic non-silent write counter (guards pause-entry drain) */
static volatile bool feeder_runs, watcher_runs;
static volatile bool feeder_paused;             /* true while feeder_thread pauses silent GPR submission */
static uint64_t fed_frames, silent_frames, darwin_frames, dropped_frames;
static volatile bool cut_off;                   /* the amplifiers given up on: none of Darwin's sound goes to the DSP */
static volatile uint32_t darwin_peak;              /* the largest sample since the amplifiers last started */

/* From the writer's thread, under board/audio.c's lock: never waits. */
static uint32_t
darwin_sink(const int16_t *frames, uint32_t count)
{
	uint32_t head, room, taken;
	bool sound = false;

	/*
	 * While feeder_thread is paused in silence, scan incoming frames first so pure-silence
	 * writes do not fill ring[] with stale zeros ahead of the next real audio burst.
	 */
	if (__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE)) {
		for (uint32_t i = 0; i < count; i++) {
			int16_t left = frames[2 * i], right = frames[2 * i + 1];
			uint32_t l = left < 0 ? (uint32_t)-(int32_t)left : (uint32_t)left;
			uint32_t r = right < 0 ? (uint32_t)-(int32_t)right : (uint32_t)right;

			if (l > SILENCE || r > SILENCE) {
				sound = true;
				break;
			}
		}
		if (!sound) {
			darwin_frames += count;
			return count;
		}
		sound = false;
	}

	head = __atomic_load_n(&ring_head, __ATOMIC_RELAXED);
	room = RING_FRAMES - (head - __atomic_load_n(&ring_tail, __ATOMIC_ACQUIRE));
	taken = count < room ? count : room;

	for (uint32_t i = 0; i < taken; i++) {
		int16_t left = frames[2 * i], right = frames[2 * i + 1];
		uint32_t l = left < 0 ? (uint32_t)-(int32_t)left : (uint32_t)left, r = right < 0 ? (uint32_t)-(int32_t)right : (uint32_t)right;

		ring[2 * ((head + i) % RING_FRAMES)] = left;
		ring[2 * ((head + i) % RING_FRAMES) + 1] = right;
		sound |= l > SILENCE || r > SILENCE;
		if (l > darwin_peak || r > darwin_peak) {
			darwin_peak = l > r ? l : r;
		}
	}
	darwin_frames += taken;
	if (sound) {
		__atomic_store_n(&last_sound_us, now_us(), __ATOMIC_RELEASE);
		__atomic_add_fetch(&sound_seq, 1u, __ATOMIC_SEQ_CST);
		__atomic_store_n(&ring_head, head + taken, __ATOMIC_SEQ_CST);
		thread_wakeup((event_t)&last_sound_us);
		thread_wakeup((event_t)&returned);
	} else {
		__atomic_store_n(&ring_head, head + taken, __ATOMIC_RELEASE);
	}
	return taken;
}

static uint32_t guard_periods;                  /* periods through the guard */
static volatile bool guard_on;                  /* the amplifiers are on: what the guard lets through is heard */

/* tenths of a dB as text: "-5.7" */
static const char *
db_text(char *text, int tenths)
{
	snprintf(text, 16, "%s%d.%d", tenths < 0 ? "-" : "", (tenths < 0 ? -tenths : tenths) / 10, (tenths < 0 ? -tenths : tenths) % 10);
	return text;
}

/* What the guard has done since it was last said (board/guard.c), as one line; nothing if `quiet'. */
static void
guard_say(const char *when, bool quiet)
{
	struct hakios_guard_report r;
	char t[6][16];

	hakios_guard_take_report(&r);
	if (r.blocks == 0 || quiet) {
		return;
	}
	/* (levels at the speakers: dB under a full-scale square wave at Android's level; gains in dB) */
	say("sound: the guard%s: peaks in %u, out %u (of 32768); gain now %s dB, least %s dB, held down by the 0.2 s/3 s/60 s "
	    "averages in %u/%u/%u of %u periods; peaks limited in %u frames (by %s dB at most); averages %s/%s/%s dB\n",
	    when, r.peak_in, r.peak_out, db_text(t[0], hakios_guard_decibels(r.gain * r.gain >> 30)),
	    db_text(t[1], hakios_guard_decibels(r.least_gain * r.least_gain >> 30)), r.rms_blocks, r.fast_blocks, r.slow_blocks,
	    r.blocks, r.limited_frames, db_text(t[2], hakios_guard_decibels((uint64_t)r.least_peak_gain * r.least_peak_gain >> 2)),
	    db_text(t[3], hakios_guard_decibels(r.rms)), db_text(t[4], hakios_guard_decibels(r.fast)),
	    db_text(t[5], hakios_guard_decibels(r.slow)));
}

/*
 * A period from the ring, the rest of it silence; once the amplifiers have been given up on, all of it
 * silence, and what Darwin wrote is taken from the ring and dropped.
 */
static void
period_fill_darwin(unsigned period)
{
	int16_t *samples = (int16_t *)(buffer + 4096 * period);
	uint32_t tail = __atomic_load_n(&ring_tail, __ATOMIC_RELAXED);
	uint32_t available = __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE) - tail;
	uint32_t n = available < PERIOD_FRAMES ? available : PERIOD_FRAMES;
	uint32_t kept = cut_off ? 0 : n;

	for (uint32_t i = 0; i < kept; i++) {
		samples[2 * i] = ring[2 * ((tail + i) % RING_FRAMES)];
		samples[2 * i + 1] = ring[2 * ((tail + i) % RING_FRAMES) + 1];
	}
	bzero(samples + 2 * kept, (PERIOD_FRAMES - kept) * 4);
	__atomic_store_n(&ring_tail, tail + n, __ATOMIC_RELEASE);
	/* the guard, on every period, silence too: its filter and its averages go on (board/guard.c) */
	hakios_guard_process(samples, PERIOD_FRAMES);
	/*
	 * (and looked at again after it: the amplifiers given up on while this period was in the guard, it may have gone
	 * through as nothing that reaches the speakers -- HAKIOS_GUARD_SILENT, no limit -- and is not sent)
	 */
	OSMemoryBarrier();
	if (kept != 0 && cut_off) {
		bzero(samples, PERIOD_BYTES);
		kept = 0;
	}
	fed_frames += kept;
	dropped_frames += n - kept;
	silent_frames += PERIOD_FRAMES - kept;
	if (kept != 0 && hakios_audio_recording_fed()) {
		hakios_audio_record_fed(samples, kept);
	}
	guard_periods++;
	hakios_cache_clean((uintptr_t)samples, (uintptr_t)samples + PERIOD_BYTES);
}

/* Fill one period with silence through the guard without consuming Darwin's ring (used for resume lead-in). */
static void
period_fill_silent_leadin(unsigned period)
{
	int16_t *samples = (int16_t *)(buffer + 4096 * period);

	bzero(samples, PERIOD_BYTES);
	hakios_guard_process(samples, PERIOD_FRAMES);
	silent_frames += PERIOD_FRAMES;
	guard_periods++;
	hakios_cache_clean((uintptr_t)samples, (uintptr_t)samples + PERIOD_BYTES);
}

static bool
feeder_should_pause(uint64_t now)
{
	uint64_t sounded;

	if (sound_idle_pause == 0 || guard_on) {
		return false;
	}
	sounded = __atomic_load_n(&last_sound_us, __ATOMIC_ACQUIRE);
	if (sounded > now) {
		sounded = now;
	}
	if (sounded != 0 && now - sounded <= QUIET_BEFORE_OFF_US) {
		return false;
	}
	return true;
}

static bool
feeder_try_enter_pause(uint32_t seq0)
{
	__atomic_store_n(&feeder_paused, true, __ATOMIC_SEQ_CST);
	uint32_t head = __atomic_load_n(&ring_head, __ATOMIC_SEQ_CST);
	uint32_t seq1 = __atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE);

	if (seq1 == seq0 && feeder_should_pause(now_us())) {
		__atomic_store_n(&ring_tail, head, __ATOMIC_RELEASE);
		return true;
	}
	__atomic_store_n(&feeder_paused, false, __ATOMIC_RELEASE);
	return false;
}

static uint32_t
mask_popcount(uint32_t m)
{
	uint32_t n = 0;

	while (m != 0) {
		n += m & 1u;
		m >>= 1;
	}
	return n;
}

static void
feeder_thread(__unused void *parameter, __unused wait_result_t result)
{
	const uint32_t all_periods = (1u << PERIODS) - 1u;
	uint32_t sent = 0, failed = 0;
	/*
	 * The periods whose write could not be sent (the link found no room at the DSP for five seconds, say): the DSP
	 * never gives those back, so they are written again on the next pass, filled anew. Were they not, every period
	 * that once failed would be gone for good -- and after eight, nothing would be queued at the DSP and nothing
	 * would ever come back to be written: silence until the run ends.
	 */
	uint32_t unsent = 0;
	/*
	 * Periods returned by the DSP while paused in silence (sound_idle_pause=1). They remain host-owned
	 * with zero in-flight GPR traffic until darwin_sink() wakes the feeder on the first non-silent write.
	 */
	uint32_t parked = 0;
	bool was_on = false;

	returned = 0;
	__atomic_store_n(&sound_seq, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&feeder_paused, false, __ATOMIC_RELEASE);
	for (unsigned p = 0; p < PERIODS; p++) {
		period_fill_darwin(p);
		if (period_write(p)) {
			sent++;
		} else {
			failed++;
			unsent |= 1u << p;
		}
	}
	while (!stopping) {
		uint32_t back = returned, due;
		uint32_t seq0;
		bool pause_now;

		if (guard_on && !was_on) {
			guard_say("", true);    /* (what it did to the silence meanwhile is of no interest) */
			guard_periods = 0;
		} else if (was_on && !guard_on) {
			guard_say(" until the amplifiers stopped", false);
		} else if (guard_on && guard_periods >= 250) {
			guard_say(", 5 s", false);
			guard_periods = 0;
		}
		was_on = guard_on;
		if (back != 0) {
			OSBitAndAtomic(~back, &returned);
		}
		seq0 = __atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE);
		pause_now = (unsent == 0) && feeder_should_pause(now_us());
		if (pause_now) {
			parked = (parked | back) & all_periods;
			if (!__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE)) {
				if (!feeder_try_enter_pause(seq0)) {
					continue;
				}
			}
			assert_wait_timeout((event_t)&returned, THREAD_UNINT, 1000, NSEC_PER_MSEC);
			if (stopping || returned != 0 ||
			    __atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE) != seq0 ||
			    !feeder_should_pause(now_us())) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				thread_block(THREAD_CONTINUE_NULL);
			}
			continue;
		}

		/* Active or resuming from idle pause. */
		if (__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE)) {
			__atomic_store_n(&feeder_paused, false, __ATOMIC_RELEASE);
			/*
			 * On resume from an empty or shallow DSP queue, pre-queue silent lead-in periods
			 * (RESUME_LEAD_PERIODS = 80 ms) WITHOUT draining ring[], so the amplifiers finish
			 * powering on before the first real audio period reaches them and no silent gap is
			 * inserted between consecutive Darwin periods.
			 */
			uint32_t avail_mask = (back | parked) & all_periods;
			uint32_t in_flight = PERIODS - mask_popcount((avail_mask | unsent) & all_periods);
			uint32_t lead_need = in_flight < RESUME_LEAD_PERIODS ? RESUME_LEAD_PERIODS - in_flight : 0u;

			for (unsigned p = 0; p < PERIODS && lead_need > 0u; p++) {
				if (avail_mask & (1u << p)) {
					period_fill_silent_leadin(p);
					if (period_write(p)) {
						sent++;
						back &= ~(1u << p);
						parked &= ~(1u << p);
						lead_need--;
					} else {
						failed++;
						unsent |= 1u << p;
						back &= ~(1u << p);
						parked &= ~(1u << p);
						break;
					}
				}
			}
		}

		/* (filled anew also when it is one that could not be sent: not Darwin's sound of long ago, nor any once given up on) */
		due = (back | unsent) & all_periods;
		/* If we still hold parked periods and Darwin already buffered >= 1 full period, promote them with real audio. */
		if (parked != 0) {
			uint32_t queued = __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE) -
			    __atomic_load_n(&ring_tail, __ATOMIC_RELAXED);

			for (unsigned p = 0; p < PERIODS && queued >= PERIOD_FRAMES; p++) {
				if (parked & (1u << p)) {
					due |= 1u << p;
					parked &= ~(1u << p);
					queued -= PERIOD_FRAMES;
				}
			}
		}
		for (unsigned p = 0; p < PERIODS; p++) {
			if (due & 1u << p) {
				period_fill_darwin(p);
				if (period_write(p)) {
					sent++;
					unsent &= ~(1u << p);
				} else {
					failed++;
					unsent |= 1u << p;
				}
			}
		}
		if (unsent != 0) {
			sleep_ms(2);
		} else {
			assert_wait_timeout((event_t)&returned, THREAD_UNINT, 50, NSEC_PER_MSEC);
			if (stopping || returned != 0) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				thread_block(THREAD_CONTINUE_NULL);
			}
		}
	}
	__atomic_store_n(&feeder_paused, false, __ATOMIC_RELEASE);
	say("sound: the feeder stops: %u periods written (%u could not be sent), %u given back (%u with an error), %u underflows; "
	    "from Darwin %llu frames came, %llu went to the DSP, %llu were dropped (the amplifiers given up on), %llu of silence "
	    "filled in\n", sent, failed, written_done, write_errors, underflows, darwin_frames, fed_frames, dropped_frames, silent_frames);
	feeder_runs = false;
	thread_terminate(current_thread());
}

/* The amplifiers' level as the guard is to reckon with it (sound_guard_as: louder than it is, for a test). */
static void
guard_level(uint32_t level_below)
{
	hakios_guard_attenuation(level_below < guard_as ? level_below : guard_as);
}

/*
 * The amplifiers are off. The guard goes on at their level all the same: what it lets through now reaches them
 * 160 ms later, behind the periods queued at the DSP, and if that is sound, they will have been started by then
 * (70 ms after it comes). While they are off nothing but silence comes, and the averages fall as a speaker cools.
 * Only when nothing can be heard at all -- Darwin's volume at 0 (it writes silence), the amplifiers given up on
 * (give_up(): silence is sent in place of Darwin's sound) -- is the guard told so. HAKIOS_GUARD_SILENT holds
 * nothing back, so Darwin's sound never goes through it to amplifiers that may still be on.
 */
static void
guard_off(bool unheard)
{
	guard_on = false;
	if (unheard) {
		hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
	}
}

/*
 * The amplifiers given up on, for the rest of the run: their power-down may not have read back (board/speaker.c
 * tries it again, here every 200 ms), so from now on none of Darwin's sound goes to the DSP -- silence in its
 * place -- and only then is the guard told that nothing reaches the speakers.
 */
static void
give_up(void)
{
	if (!cut_off) {
		say("sound: THE AMPLIFIERS ARE GIVEN UP ON: silence goes to the DSP in place of what Darwin plays, until the run ends\n");
	}
	cut_off = true;
	OSMemoryBarrier();
	guard_off(true);
}

/*
 * The amplifiers on while there is sound, at the volume Darwin has set (hakios_audio_volume(): how
 * far under the loudest, sound_below under Android's level), and off while Darwin's volume is 0;
 * their status looked at every 200 ms while they are on. On the sound's thread.
 */
static void
watch(void)
{
	bool on = false, given_up = false, muted = false;
	uint64_t last_look = 0, last_monitor = 0;
	uint32_t starts = 0, changes = 0, generation = 0, extra = 0, monitor = 0, monitor_looks = 0;

	guard_level(below);                     /* (from the first sample on: see guard_off()) */
	hakios_guard_monitor(speaker_digital_for(below));

	while (!stopping) {
		/*
		 * When the latest sound came, then the time: in that order. The other way round, a write that came between
		 * the two looks (on the writer's thread, at any moment) would be one from after `now', and `now - sounded'
		 * would wrap to centuries -- "three seconds of silence", and the amplifiers stopped in the middle of the
		 * sound. (And should one still seem to come from later than now, it is taken as just now.)
		 */
		uint64_t sounded = last_sound_us, now = now_us();
		uint32_t extra_now, generation_now;
		bool muted_now;

		if (sounded > now) {
			sounded = now;
		}

		if (hakios_audio_volume(&extra_now, &muted_now, &generation_now) && generation_now != generation) {
			generation = generation_now;
			extra = extra_now;
			muted = muted_now;
			changes++;
			say("sound: Darwin sets the volume: %s%u.%03u dB under the loudest, which is %u.%03u dB under Android's level%s\n",
			    muted ? "muted (0), " : "", extra / 8, extra % 8 * 125, below / 8, below % 8 * 125,
			    on ? (muted ? ": the amplifiers are stopped" : ": the amplifiers follow") : "");
			if (muted) {
				guard_off(true);
				if (on) {
					speaker_stop();
					on = false;
					if (!speaker_healthy()) {
						give_up();      /* (the stop failed: both were powered down at once) */
						given_up = true;
					}
				}
			} else if (!given_up) {
				uint32_t target = below + extra;
				uint32_t next_dig = speaker_digital_for(target);
				uint32_t prev_dig = speaker_digital_below();

				if (next_dig > prev_dig) {
					hakios_guard_monitor(monitor + next_dig);
				}
				if (on && !speaker_volume(target, 1)) {
					give_up();
					on = false;
					given_up = true;
				} else {
					guard_level(target);
					hakios_guard_monitor(monitor + (on ? speaker_digital_below() : next_dig));
				}
			}
		}
		if (!on && !given_up && !muted && sounded != 0 && now - sounded < 100000) {
			say_when("Darwin plays: the amplifiers are started");
			starts++;
			darwin_peak = 0;
			guard_level(below + extra);
			hakios_guard_monitor(monitor + speaker_digital_for(below + extra));
			if (!speaker_start() || !speaker_volume(below + extra, 1)) {
				say("sound: THE AMPLIFIERS DID NOT START\n");
				give_up();
				given_up = true;
				last_look = now_us();
			} else {
				on = true;
				guard_on = true;
				hakios_guard_monitor(monitor + speaker_digital_below());
				last_look = now_us();
				last_monitor = 0;
				monitor_looks = 0;
				/* (what is written now is heard after the periods already queued at the DSP: PERIODS x 20 ms) */
				say("sound: the amplifiers are up %llu ms after the first write that was not silence; that write reaches "
				    "them %u ms after it was made, behind the periods queued at the DSP\n", (last_look - sounded) / 1000,
				    PERIODS * PERIOD_FRAMES / 48);
			}
		} else if (on && now - sounded > QUIET_BEFORE_OFF_US) {
			say_when("three seconds of silence: the amplifiers are stopped");
			say("sound: what Darwin wrote while they were on peaked at %u%% of full scale (%u)\n", darwin_peak * 100 / 32768,
			    darwin_peak);
			guard_off(false);
			speaker_stop();
			on = false;
			if (!speaker_healthy()) {
				give_up();              /* (the stop failed: both were powered down at once) */
				given_up = true;
				last_look = now_us();
			}
		} else if (given_up && now - last_look >= 200000) {
			/* a power-down that did not read back, tried again (nothing, once it has) */
			last_look = now;
			speaker_stop();
		} else if (on && now - last_look >= 200000) {
			last_look = now;
			if (!speaker_healthy()) {
				give_up();
				on = false;
				given_up = true;
			} else if (now - last_monitor >= 1000000) {
				/* the amplifiers' temperature and the battery as they see it, every second: a reduction if Android's table asks for one */
				uint32_t wanted;

				last_monitor = now;
				wanted = speaker_monitor(monitor_looks++ % 10 == 0);
				if (wanted != monitor) {
					say("sound: the amplifiers' watch asks for %u.%03u dB less (it was %u.%03u)\n", wanted / 8, wanted % 8 * 125,
					    monitor / 8, monitor % 8 * 125);
					monitor = wanted;
					hakios_guard_monitor(monitor + speaker_digital_below());
				}
			}
		}
		{
			uint32_t wait_ms = (on || given_up) ? 20u : WATCH_IDLE_WAIT_MS;

			assert_wait_timeout((event_t)&last_sound_us, THREAD_UNINT, wait_ms, NSEC_PER_MSEC);
			if (stopping || (!on && !given_up && !muted && last_sound_us > sounded)) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				thread_block(THREAD_CONTINUE_NULL);
			}
		}
	}
	guard_off(true);
	say("sound: the watcher stops; the amplifiers were started %u times, Darwin set the volume %u times%s\n", starts, changes,
	    given_up ? ", and the amplifiers were then given up on" : "");
	watcher_runs = false;
}

/* ---- the whole ---------------------------------------------------------------------------------------- */

static bool running, taken_down;

static void
take_down(void)
{
	bool workers_stuck = false;

	stopping = true;
	thread_wakeup((event_t)&returned);
	thread_wakeup((event_t)&last_sound_us);
	hakios_adsp_audio_cancel(true);
	if (level >= 4) {
		hakios_audio_set_sink("nothing", NULL);
	}
	/*
	 * The feeder and the watcher stop on `stopping' (and any blocked async GLINK send returns ECANCELED
	 * immediately via hakios_adsp_audio_cancel). Wait until both have exited before touching SMMU or clocks.
	 */
	for (unsigned again = 0; ; again++) {
		for (unsigned ms = 0; ms < 5000 && (feeder_runs || watcher_runs); ms++) {
			sleep_ms(1);
		}
		lck_mtx_lock(&sound_lock);
		if (!(feeder_runs || watcher_runs) || again == 1) {
			workers_stuck = feeder_runs || watcher_runs;
			break;
		}
		lck_mtx_unlock(&sound_lock);
	}
	if (level >= 4) {
		hakios_audio_set_sink("nothing", NULL);
	}
	if (running && !taken_down) {
		taken_down = true;
		speaker_stop();
		speaker_release();
		if (workers_stuck) {
			say("sound: WORKER THREAD STILL ACTIVE AT TEARDOWN (feeder=%u watcher=%u): keeping SMMU and clocks until ADSP shutdown\n",
			    feeder_runs, watcher_runs);
		} else {
			bool stream_clean = use_gpr() ? gpr_stream_off() : stream_off();

			if (use_gpr()) {
				gpr_port_off();
			} else {
				afe_off();
			}
			if (stream_clean) {
				pins_off();
				lck_mtx_lock(&hakios_smmu_lock);
				shared_put(0);
				lck_mtx_unlock(&hakios_smmu_lock);
				if (use_gpr()) {
					hakios_adsp_gpr_events(NULL);
				} else {
					hakios_adsp_apr_events(NULL);
				}
				say("sound: everything of the sound's is stopped and put back\n");
			} else {
				say("sound: DSP stream teardown incomplete: keeping audio SMMU mapping and pins until ADSP shutdown\n");
			}
		}
	}
	lck_mtx_unlock(&sound_lock);
}

static void
sound_thread(__unused void *parameter, __unused wait_result_t result)
{
	const uint8_t *acf = NULL;
	uint64_t acf_size = 0;
	const char *fw_name = speaker_is_tfa9865() ? "tfa98xx.cnt" : "aw882xx_acf.bin";
	bool ok = false, clock_ok = false;

	lck_mtx_lock(&sound_lock);
	if (taken_down) {
		lck_mtx_unlock(&sound_lock);
		thread_terminate(current_thread());
	}
	hakios_adsp_audio_cancel(false);
	if (level == 4) {
		say("sound: level 4: what Darwin plays, through the port, a stream and the amplifiers, until the run ends\n");
	} else {
		say("sound: level %u: %s, for %u s\n", level, level == 1 ? "the speakers' TDM/MI2S port" : level == 2 ?
		    "the port and a stream with a test tone, the amplifiers off" :
		    "the port, a stream with a test tone, and the amplifiers", seconds);
	}
	if (level >= 3) {
		acf = hakios_adsp_fw_file(fw_name, &acf_size);
		if (acf == NULL) {
			say("sound: no %s in fw/ of the small image nor /fw of the root: put the phone's %s into firmware/BOARD/fw/ "
			    "(iOS 26/27) or fw-audio/ (16.5)\n", fw_name, fw_name);
			goto out;
		}
	}
	if (level >= 2) {
		lck_mtx_lock(&hakios_smmu_lock);
		ok = shared_get(0);
		lck_mtx_unlock(&hakios_smmu_lock);
		if (!ok) {
			goto out;
		}
		ok = false;
		if (use_gpr()) {
			hakios_adsp_gpr_events(gpr_events);
		} else {
			hakios_adsp_apr_events(events);
		}
	}
	announce("the TDM/MI2S pins (the board's speaker { } sound-pins) to the interface, as Android's active state has them");
	pins_on();
	if (!(use_gpr() ? gpr_port_on() : afe_on())) {
		goto out;
	}
	sleep_ms(20);
	clock_ok = tdm_clock_runs();
	say("sound: %s\n", clock_ok ? "THE TDM CLOCK AND FRAME SYNC RUN at the pins" :
	    "THE PINS DO NOT SHOW A RUNNING TDM CLOCK");
	if (level == 1) {
		/* (the run's end waits for this under sound_lock: it is not held past it) */
		for (uint64_t ms = 0; ms < seconds * 1000ull && !stopping; ms += 10) {
			sleep_ms(10);
		}
		ok = true;
		goto out;
	}
	if (!(use_gpr() ? gpr_stream_on() : stream_on())) {
		goto out;
	}
	if (use_gpr()) {
		sleep_ms(20);
		clock_ok = tdm_clock_runs();
		say("sound: after AudioReach start: %s\n", clock_ok ?
		    "THE TDM CLOCK AND FRAME SYNC RUN at the pins" : "THE PINS DO NOT SHOW A RUNNING TDM CLOCK");
	}
	if (level >= 3 && !clock_ok) {
		say("sound: REFUSING TO START AMPLIFIERS: bit clock and frame sync are not both running at the pins\n");
		goto out;
	}
	if (level == 4) {
		thread_t feeder;

		announce("the amplifiers, set up from Android's profile, powered down until Darwin plays");
		if (!speaker_prepare(acf, acf_size)) {
			goto out;
		}
		hakios_adsp_fw_free(acf, acf_size);
		acf = NULL;
		if (stopping) {
			/* (the run ended while this was being set up: take_down() waits for the lock, and puts it all back) */
			say("sound: the run has ended: Darwin's sound is not started\n");
			goto out;
		}
		/* Arm guard attenuation and residual digital attenuation before the feeder processes any period. */
		{
			int16_t prime[2] = { 0, 0 };

			guard_level(below);
			hakios_guard_monitor(speaker_digital_for(below));
			hakios_guard_process(prime, 1);
		}
		feeder_runs = true;
		if (kernel_thread_start(feeder_thread, NULL, &feeder) != KERN_SUCCESS) {
			feeder_runs = false;
			say("sound: no thread for the feeder\n");
			goto out;
		}
		thread_deallocate(feeder);
		watcher_runs = true;
		hakios_audio_set_sink("the speakers (the audio DSP, board/sound.c)", darwin_sink);
		say("sound: WHAT DARWIN PLAYS GOES TO THE SPEAKERS from here on, %u.%03u dB under Android's level, until the run ends\n",
		    below / 8, below % 8 * 125);
		say("sound: through the guard (board/guard.c): %u.%03u dB of gain first (sound_gain), then high-pass at 200 Hz; peaks "
		    "3 dB, the 0.2 s/3 s/60 s power 6/9/12 dB under full scale at Android's level\n", gain / 8, gain % 8 * 125);
		if (guard_as < below) {
			say("sound: sound_guard_as=%u: FOR A TEST the guard reckons the amplifiers %u.%03u dB under Android's level, louder "
			    "than they are, and holds back as much as it would there\n", guard_as, guard_as / 8, guard_as % 8 * 125);
		}
		lck_mtx_unlock(&sound_lock);
		watch();
		thread_terminate(current_thread());
	}
	if (level >= 3) {
		/* the clock runs (the port is started, the stream as well): the amplifiers can lock to it */
		announce("the amplifiers, set up from Android's profile, then started at the lowest volume");
		if (!speaker_prepare(acf, acf_size) || !speaker_start()) {
			goto out;
		}
	}
	/* (the amplifiers are faded in before the tone begins: they fade in on silence, and the tone starts at that level) */
	if (level >= 3 && !speaker_volume(below, 50)) {
		goto out;
	}
	if (level >= 3) {
		say("sound: THE TONE PLAYS NOW for %u s: 1 kHz at -20 dBFS, both speakers, %u.%03u dB under Android's level\n",
		    seconds, below / 8, below % 8 * 125);
	}
	say_when("the tone begins");
	ok = play(seconds * 1000, level >= 3);
	say_when("the tone has ended");
	space_faults();
out:
	if (acf != NULL) {
		hakios_adsp_fw_free(acf, acf_size);
	}
	lck_mtx_unlock(&sound_lock);
	take_down();
	say("sound: %s; last: %s\n", ok ? "LEVEL DONE" : "STOPPED SHORT", last_write);
	thread_terminate(current_thread());
}

void
hakios_sound_dsp_up(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("sound", &level, sizeof(level)) || level == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_SPEAKER_AW88261) && !hakios_board_has(HAKIOS_HAS_SPEAKER_TFA9865)) {
		/* what the DSP is told here is for those amplifiers and their wiring */
		say("sound: disabled: this board's board.dts lists no \"speaker-aw88261\" or \"speaker-tfa9865\"\n");
		level = 0;
		return;
	}
	if (hakios_board_has(HAKIOS_HAS_SPEAKER_TFA9865) && !CONFIG_SPEAKER_TFA9865) {
		say("sound: disabled: this board's NXP TFA9865 amplifiers have no driver in this kernel (CONFIG_SPEAKER_TFA9865)\n");
		level = 0;
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_SPEAKER_TFA9865) && hakios_board_has(HAKIOS_HAS_SPEAKER_AW88261) &&
	    !CONFIG_SPEAKER_AMPS) {
		say("sound: disabled: this board's speaker amplifiers have no driver in this kernel (CONFIG_SPEAKER_AMPS)\n");
		level = 0;
		return;
	}
	if (hakios_board()->pins.tlmm == 0 || hakios_board()->smmu.apps == 0) {
		say("sound: disabled: the SoC file does not say where the pins and the SMMU are (pins { }, smmu { })\n");
		level = 0;
		return;
	}
	tlmm.phys = hakios_board()->pins.tlmm;
	apps_smmu.phys = hakios_board()->smmu.apps;
	if (level > 4) {
		level = 4;
	}
	PE_parse_boot_argn("sound_secs", &seconds, sizeof(seconds));
	PE_parse_boot_argn("sound_below", &below, sizeof(below));
	if (below > HAKIOS_AUDIO_BELOW_MOST) {
		/*
		 * Further under than the amplifiers go is as far as they go. Not left as it was: sound=4 adds Darwin's own
		 * volume to it (up to HAKIOS_AUDIO_BELOW_MOST, from any process), and a sum past 32 bits -- a sound_below of -8,
		 * say, which reads as 0xfffffff8 -- would wrap to a level near Android's loudest: Darwin turning it down
		 * would turn the speakers up.
		 */
		below = HAKIOS_AUDIO_BELOW_MOST;
	}
	/* boot-arg sound_pause=MS: the pause after each step is said, for the loader to note it (default 1000; 0: none) */
	PE_parse_boot_argn("sound_pause", &pause_ms, sizeof(pause_ms));
	PE_parse_boot_argn("sound_idle_pause", &sound_idle_pause, sizeof(sound_idle_pause));
	PE_parse_boot_argn("sound_guard_as", &guard_as, sizeof(guard_as));
	PE_parse_boot_argn("sound_gain", &gain, sizeof(gain));
	if (gain > HAKIOS_GUARD_MAX_GAIN) {
		gain = HAKIOS_GUARD_MAX_GAIN;
	}
	hakios_guard_configure(true, gain);
	if (level >= 2 && level <= 3 && seconds > 3) {
		seconds = 3;            /* the test tone: three seconds at most */
	}
	running = true;
	if (kernel_thread_start(sound_thread, NULL, &thread) != KERN_SUCCESS) {
		running = false;
		say("sound: no thread\n");
		return;
	}
	thread_deallocate(thread);
}

void
hakios_sound_dsp_down(void)
{
	if (running) {
		take_down();
	}
}

void
hakios_sound_quiesce(void)
{
	if (speaker_is_tfa9865()) {
		hakios_speaker_tfa9865_quiesce();
	} else if (CONFIG_SPEAKER_AMPS) {
		hakios_speaker_quiesce();
	}
}

/* Non-sleeping, lock-free cleanup called once the audio DSP is confirmed off (normal stop or panic). */
void
hakios_sound_quiesce_dsp_off(void)
{
	if (!space.on && !space.ctx_dirty && !pins_taken) {
		return;
	}
	quiescing = true;
	if (space.on || space.ctx_dirty) {
		space_off();
	}
	space_users = 0;
	if (pins_taken && tlmm.base != 0) {
		pins_off();
	}
}
