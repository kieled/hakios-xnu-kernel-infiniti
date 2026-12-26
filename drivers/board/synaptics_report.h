/* Synaptics TCM custom report configured by the Ace 6T reference driver. */
#ifndef _HAKIOS_SYNAPTICS_REPORT_H
#define _HAKIOS_SYNAPTICS_REPORT_H

#include <stdbool.h>
#include <stdint.h>

enum { SYNAPTICS_CONTACTS = 10, SYNAPTICS_CONTACT_BYTES = 5 };

struct synaptics_contact {
	uint16_t x, y;
	bool active;
};

static inline unsigned
synaptics_le16(const uint8_t *bytes)
{
	return bytes[0] | ((unsigned)bytes[1] << 8);
}

/* Commit the decoded frame only when every record is valid. */
static inline bool
synaptics_parse_contacts(const uint8_t *report, unsigned length, unsigned max_x, unsigned max_y,
    struct synaptics_contact out[SYNAPTICS_CONTACTS])
{
	if (length != SYNAPTICS_CONTACTS * SYNAPTICS_CONTACT_BYTES || !max_x || !max_y) {
		return false;
	}

	struct synaptics_contact contacts[SYNAPTICS_CONTACTS] = { 0 };
	unsigned seen = 0;
	for (unsigned i = 0; i < SYNAPTICS_CONTACTS; i++, report += SYNAPTICS_CONTACT_BYTES) {
		unsigned id = report[0] & 15;
		unsigned classification = report[0] >> 4;
		if (id >= SYNAPTICS_CONTACTS || (seen & (1u << id)) || classification > 3) {
			return false;
		}
		seen |= 1u << id;
		if (classification == 1 || classification == 2) {
			unsigned x = synaptics_le16(report + 1);
			unsigned y = synaptics_le16(report + 3);
			if (x > max_x || y > max_y) {
				return false;
			}
			contacts[id].active = true;
			contacts[id].x = (uint16_t)(x * UINT32_C(65535) / max_x);
			contacts[id].y = (uint16_t)(y * UINT32_C(65535) / max_y);
		}
	}

	for (unsigned i = 0; i < SYNAPTICS_CONTACTS; i++) {
		out[i] = contacts[i];
	}
	return true;
}

#define SYNAPTICS_ACTIVE_PERIOD_US      4152u           /* ~240.8 Hz (2x 120.42 Hz panel) fixed-deadline cadence during/after touch */
#define SYNAPTICS_IDLE_PERIOD_US        20000u          /* 50 Hz warm-idle GPIO158 polling (1..5 s without touch) */
#define SYNAPTICS_DEEP_IDLE_PERIOD_US   50000u          /* 20 Hz deep-idle GPIO158 polling (>= 5 s without touch) */
#define SYNAPTICS_DARK_PERIOD_US        100000u         /* 10 Hz sleep while display backlight is off */
#define SYNAPTICS_RECENT_TOUCH_US       1000000ull      /* stay at 240.8 Hz for 1000 ms after last touch activity */
#define SYNAPTICS_DEEP_IDLE_US          5000000ull      /* drop to 20 Hz after 5 s without touch activity */

static inline uint32_t
synaptics_poll_period_us(bool screen_off, bool touched_or_active, uint64_t idle_us)
{
	if (screen_off) {
		return SYNAPTICS_DARK_PERIOD_US;
	}
	if (touched_or_active || idle_us < SYNAPTICS_RECENT_TOUCH_US) {
		return SYNAPTICS_ACTIVE_PERIOD_US;
	}
	if (idle_us >= SYNAPTICS_DEEP_IDLE_US) {
		return SYNAPTICS_DEEP_IDLE_PERIOD_US;
	}
	return SYNAPTICS_IDLE_PERIOD_US;
}

struct synaptics_contact_state {
	bool down;
	uint32_t x, y;
};

typedef void (*synaptics_touch_emit_fn)(void *ctx, uint32_t kind, uint32_t id, uint32_t x, uint32_t y);

/*
 * Dispatch decoded contacts while enforcing screen-off suppression: when `screen_off` is true,
 * any currently held contacts receive a single UP release and all new DOWN/MOVE touches are
 * suppressed so pocket/desk touches cannot wake or actuate /dev/hakios-touch while dark.
 */
static inline uint32_t
synaptics_dispatch_contacts(struct synaptics_contact_state state[SYNAPTICS_CONTACTS],
    const struct synaptics_contact parsed[SYNAPTICS_CONTACTS], uint32_t flip, bool screen_off,
    uint32_t kind_down, uint32_t kind_move, uint32_t kind_up,
    synaptics_touch_emit_fn emit, void *ctx)
{
	uint32_t emitted_positions = 0u;

	for (uint32_t id = 0; id < SYNAPTICS_CONTACTS; id++) {
		if (!parsed[id].active || screen_off) {
			if (state[id].down) {
				emit(ctx, kind_up, id, state[id].x, state[id].y);
				state[id].down = false;
			}
			continue;
		}
		uint32_t x = parsed[id].x;
		uint32_t y = parsed[id].y;
		if (flip & 1u) { x = 65535u - x; }
		if (flip & 2u) { y = 65535u - y; }
		if (!state[id].down) {
			emit(ctx, kind_down, id, x, y);
		} else if (state[id].x != x || state[id].y != y) {
			emit(ctx, kind_move, id, x, y);
		}
		state[id].down = true;
		state[id].x = x;
		state[id].y = y;
		emitted_positions++;
	}
	return emitted_positions;
}

#endif /* _HAKIOS_SYNAPTICS_REPORT_H */
