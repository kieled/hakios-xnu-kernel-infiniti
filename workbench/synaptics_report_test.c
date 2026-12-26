#include <assert.h>
#include <stdio.h>

#include "board/synaptics_report.h"

struct emitted_event {
	uint32_t kind, id, x, y;
};

struct emit_log {
	struct emitted_event events[16];
	unsigned count;
};

static void
record_event(void *ctx, uint32_t kind, uint32_t id, uint32_t x, uint32_t y)
{
	struct emit_log *log = (struct emit_log *)ctx;

	assert(log->count < 16);
	log->events[log->count++] = (struct emitted_event){ kind, id, x, y };
}

int
main(void)
{
	uint8_t report[SYNAPTICS_CONTACTS * SYNAPTICS_CONTACT_BYTES] = { 0 };
	struct synaptics_contact contacts[SYNAPTICS_CONTACTS];

	for (unsigned i = 0; i < SYNAPTICS_CONTACTS; i++) {
		report[i * SYNAPTICS_CONTACT_BYTES] = (uint8_t)(SYNAPTICS_CONTACTS - 1 - i);
	}
	report[0] |= 0x10;
	report[1] = 0xe8;
	report[2] = 0x03;
	report[3] = 0xf4;
	report[4] = 0x01;
	assert(synaptics_parse_contacts(report, sizeof(report), 1000, 1000, contacts));
	assert(contacts[9].active && contacts[9].x == UINT16_MAX && contacts[9].y == 32767);
	assert(!contacts[0].active);

	assert(!synaptics_parse_contacts(report, sizeof(report) - 1, 1000, 1000, contacts));
	assert(!synaptics_parse_contacts(report, sizeof(report), 999, 1000, contacts));
	report[sizeof(report) - SYNAPTICS_CONTACT_BYTES] = 9;
	assert(!synaptics_parse_contacts(report, sizeof(report), 1000, 1000, contacts));
	assert(contacts[9].active && contacts[9].x == UINT16_MAX);

	/* Poll cadence: 240.8 Hz active / 50 Hz warm-idle / 20 Hz deep-idle / 10 Hz (100 ms) screen-off */
	assert(synaptics_poll_period_us(false, true, 9999999ull) == SYNAPTICS_ACTIVE_PERIOD_US);
	assert(synaptics_poll_period_us(false, false, 0ull) == SYNAPTICS_ACTIVE_PERIOD_US);
	assert(synaptics_poll_period_us(false, false, SYNAPTICS_RECENT_TOUCH_US - 1ull) == SYNAPTICS_ACTIVE_PERIOD_US);
	assert(synaptics_poll_period_us(false, false, SYNAPTICS_RECENT_TOUCH_US) == SYNAPTICS_IDLE_PERIOD_US);
	assert(synaptics_poll_period_us(false, false, SYNAPTICS_DEEP_IDLE_US - 1ull) == SYNAPTICS_IDLE_PERIOD_US);
	assert(synaptics_poll_period_us(false, false, SYNAPTICS_DEEP_IDLE_US) == SYNAPTICS_DEEP_IDLE_PERIOD_US);
	assert(synaptics_poll_period_us(true, false, 0ull) == SYNAPTICS_DARK_PERIOD_US);
	assert(synaptics_poll_period_us(true, true, 0ull) == SYNAPTICS_DARK_PERIOD_US);
	assert(SYNAPTICS_DARK_PERIOD_US == 100000u);

	/* Screen-off touch suppression: held contact emits UP once on dark, pocket touches suppressed, wake restores */
	{
		struct synaptics_contact_state state[SYNAPTICS_CONTACTS] = { 0 };
		struct synaptics_contact frame[SYNAPTICS_CONTACTS] = { 0 };
		struct emit_log log = { 0 };

		frame[0] = (struct synaptics_contact){ .x = 1000, .y = 2000, .active = true };
		assert(synaptics_dispatch_contacts(state, frame, 0u, false, 1u, 2u, 3u, record_event, &log) == 1u);
		assert(log.count == 1u && log.events[0].kind == 1u && log.events[0].id == 0u && state[0].down);

		/* Screen goes dark while finger still down -> emits UP once and clears state[0].down */
		frame[0].x = 1500;
		assert(synaptics_dispatch_contacts(state, frame, 0u, true, 1u, 2u, 3u, record_event, &log) == 0u);
		assert(log.count == 2u && log.events[1].kind == 3u && log.events[1].id == 0u && !state[0].down);

		/* Subsequent touches while dark emit NOTHING (pocket/desk touch suppression) */
		frame[1] = (struct synaptics_contact){ .x = 5000, .y = 6000, .active = true };
		assert(synaptics_dispatch_contacts(state, frame, 0u, true, 1u, 2u, 3u, record_event, &log) == 0u);
		assert(log.count == 2u && !state[0].down && !state[1].down);

		/* Screen wakes -> touches immediately dispatch again */
		frame[0].active = false;
		assert(synaptics_dispatch_contacts(state, frame, 0u, false, 1u, 2u, 3u, record_event, &log) == 1u);
		assert(log.count == 3u && log.events[2].kind == 1u && log.events[2].id == 1u && state[1].down);
	}

	puts("Synaptics report: contacts, 240.8/50/20/10 Hz backoff, and screen-off touch suppression checked");
	return 0;
}
