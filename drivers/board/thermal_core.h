/*
 * The arithmetic of the thermal limiter (bsd/dev/board/thermal.c), apart from any hardware: what a
 * sensor's word says, how hot the phone is, how far to hold the processors back. Integers only, no
 * state; compiled by the host tests too (workbench/thermal_test.c).
 *
 * Temperatures are in tenths of a degree Celsius throughout.
 */
#ifndef _HAKIOS_THERMAL_CORE_H
#define _HAKIOS_THERMAL_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define TH_NONE                 (-2730)         /* no reading */
#define TH_PLAUSIBLE_LOW        (-400)
#define TH_PLAUSIBLE_HIGH       1500

/*
 * A Qualcomm TSENS (v2) sensor's status word: the last reading in its low 12 bits, signed, in tenths of a
 * degree, and bit 21 when there is one (Linux's tsens-v2.c). TH_NONE when there is none or it cannot be
 * true (a sensor not wired up reads -273 or nonsense).
 */
#define TSENS_VALID             (1u << 21)

static inline int32_t
th_tsens_tenths(uint32_t status)
{
	int32_t tenths;

	if (!(status & TSENS_VALID)) {
		return TH_NONE;
	}
	tenths = (int32_t)(status << 20) >> 20;
	return tenths < TH_PLAUSIBLE_LOW || tenths > TH_PLAUSIBLE_HIGH ? TH_NONE : tenths;
}

/* the hottest of `n` readings (TH_NONE if none of them is one) */
static inline int32_t
th_hottest(const int32_t *tenths, unsigned n)
{
	int32_t hottest = TH_NONE;

	for (unsigned i = 0; i < n; i++) {
		if (tenths[i] != TH_NONE && tenths[i] > hottest) {
			hottest = tenths[i];
		}
	}
	return hottest;
}

/*
 * How far the processors are held back: 0 not at all, each step one row of every group's frequency
 * table lower, up to `most`. Above `trip` a step more each look; at or below `clear` a step less; in
 * between it stays (so it does not go up and down around one temperature); at `critical` all the way at
 * once. No reading at all: it stays where it is, neither more nor less. It used to be one step less, as if it
 * were cool -- but a sensor goes silent for reasons that have nothing to do with the phone being cool (a
 * TSENS controller that stops answering, sensors that read nonsense as they get hot), and taken for cool
 * that gave every row back, a step a look, to a phone that was held back because it was hot, with nothing
 * left to hold it back but the hardware's own reset. Not knowing how hot it is is no reason to let it run
 * faster: what was held back stays held back until a sensor answers again and says it has cooled.
 */
struct th_policy {
	int32_t trip, clear, critical;
};

static inline uint32_t
th_next_step(uint32_t step, uint32_t most, int32_t hottest, const struct th_policy *p)
{
	if (hottest == TH_NONE) {
		return step > most ? most : step;
	}
	if (hottest >= p->critical) {
		return most;
	}
	if (hottest >= p->trip) {
		return step < most ? step + 1 : most;
	}
	if (hottest <= p->clear && step > 0) {
		return step - 1;
	}
	return step > most ? most : step;
}

/* a group's row at `step`: its top row, so many lower, never below its floor */
static inline uint32_t
th_row(uint32_t top, uint32_t floor, uint32_t step)
{
	if (floor > top) {
		floor = top;
	}
	return top - floor < step ? floor : top - step;
}

/*
 * The panel's light is heat too (an AMOLED at full white draws more than a core): the most the backlight
 * may show at `step` of `most`, 1000 when not held back, down to `lowest` when held back all the way.
 */
static inline uint32_t
th_backlight_cap(uint32_t step, uint32_t most, uint32_t lowest)
{
	if (step == 0 || most == 0) {
		return 1000;
	}
	if (step >= most) {
		return lowest;
	}
	return 1000 - (1000 - lowest) * step / most;
}

/*
 * Recommended-core mask when parking Prime cores (those without l2_access_penalty): keeps every
 * non-Prime (Perf/small) core and ALWAYS preserves XNU logical boot CPU 0 (bit 0) so the boot
 * processor is never excluded from the recommended mask (under bootcpu=2 CPU 0 is Perf, so all
 * Prime cores park; under bootcpu=6 CPU 0 is Prime, so only secondary Prime cores park).
 * Returns 0 when Prime parking is a no-op (homogeneous topology, no non-Prime cores, or keeping
 * CPU 0 leaves all cores recommended).
 */
static inline uint32_t
th_prime_park_mask(uint32_t all_mask, uint32_t small_mask)
{
	uint32_t park_mask;

	if (all_mask == 0u || small_mask == 0u || small_mask == all_mask) {
		return 0u;
	}
	park_mask = (small_mask | (all_mask & 1u)) & all_mask;
	if (park_mask == 0u || park_mask == all_mask) {
		return 0u;
	}
	return park_mask;
}

/*
 * Adaptive load-gated Prime-core parking state machine (boot-arg park_prime_idle=1, park_small=0).
 *   - Park after PRIME_IDLE_CALM_TICKS (16 ticks, ~128 ms) with Prime cluster max busy < 15%,
 *     Perf cluster max busy < 65%, and aggregate busy < 110% — even during light UI scrolling
 *     (frame_moving / touch_moving) so 120 Hz scrolling stays on the 6 Perf cores when load fits.
 *   - Instant 1-tick (8 ms) unpark ONLY when genuine heavy load arrives:
 *     perf_max_busy >= 75% || total_busy >= 130% (App Library / Safari / Control Center blur).
 *   - Clean 65..74% Perf and 110..129% aggregate deadbands prevent park/unpark oscillation.
 *   - While screen_off is true, resets idle state so HAKIOS_PRIME_PARK_SCREEN_OFF owns parking
 *     and screen wake unparks cleanly without a stale idle hold.
 */
#define PRIME_IDLE_CALM_TICKS           16u
#define PRIME_IDLE_MAX_PRIME_BUSY       15u
#define PRIME_IDLE_MAX_PERF_BUSY        65u
#define PRIME_IDLE_MAX_TOTAL_BUSY       110u
#define PRIME_IDLE_UNPARK_TOTAL_BUSY    130u
#define PRIME_IDLE_UNPARK_PERF_BUSY     75u

struct prime_idle_state {
	uint32_t calm_ticks;
	bool parked;
};

static inline bool
prime_idle_step(struct prime_idle_state *st, uint32_t prime_max_busy, uint32_t perf_max_busy,
    uint32_t total_busy, bool touch_moving, bool frame_moving, bool screen_off)
{
	(void)touch_moving;
	(void)frame_moving;

	if (screen_off) {
		st->calm_ticks = 0u;
		st->parked = false;
		return false;
	}
	if (st->parked) {
		if (total_busy >= PRIME_IDLE_UNPARK_TOTAL_BUSY ||
		    perf_max_busy >= PRIME_IDLE_UNPARK_PERF_BUSY) {
			st->parked = false;
			st->calm_ticks = 0u;
		}
		return st->parked;
	}
	if (prime_max_busy < PRIME_IDLE_MAX_PRIME_BUSY &&
	    perf_max_busy < PRIME_IDLE_MAX_PERF_BUSY &&
	    total_busy < PRIME_IDLE_MAX_TOTAL_BUSY) {
		if (st->calm_ticks < PRIME_IDLE_CALM_TICKS) {
			st->calm_ticks++;
		}
		if (st->calm_ticks >= PRIME_IDLE_CALM_TICKS) {
			st->parked = true;
		}
	} else {
		st->calm_ticks = 0u;
	}
	return st->parked;
}

#endif /* _HAKIOS_THERMAL_CORE_H */
