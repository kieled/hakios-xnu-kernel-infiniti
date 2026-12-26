/*
 * Host tests of the thermal limiter's arithmetic (drivers/board/thermal_core.h).
 */
#include <stdio.h>

#include "board/thermal_core.h"

static int failures, checks;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	printf(__VA_ARGS__); printf("\n"); } } while (0)

int
main(void)
{
	const struct th_policy p = { 700, 620, 950 };
	int32_t r[4] = { TH_NONE, 455, 712, TH_NONE };
	uint32_t s;

	/* the sensor's word */
	CHECK(th_tsens_tenths(TSENS_VALID | 455) == 455, "%d", th_tsens_tenths(TSENS_VALID | 455));
	CHECK(th_tsens_tenths(455) == TH_NONE, "no valid bit");
	CHECK(th_tsens_tenths(TSENS_VALID | (0xfff & (uint32_t)-55)) == -55, "%d", th_tsens_tenths(TSENS_VALID | (0xfff & (uint32_t)-55)));
	CHECK(th_tsens_tenths(TSENS_VALID | (0xfff & (uint32_t)-2000)) == TH_NONE, "-200 C is no reading");
	CHECK(th_tsens_tenths(TSENS_VALID | 0x7ff) == TH_NONE, "204.7 C is no reading");
	CHECK(th_tsens_tenths(TSENS_VALID | 0xff000000u | 600) == 600, "high bits other than valid ignored");
	/* the hottest */
	CHECK(th_hottest(r, 4) == 712, "%d", th_hottest(r, 4));
	CHECK(th_hottest(r, 1) == TH_NONE, "none");
	/* the steps */
	CHECK(th_next_step(0, 5, 650, &p) == 0, "between clear and trip from cool: stays cool");
	CHECK(th_next_step(2, 5, 650, &p) == 2, "between: stays held");
	CHECK(th_next_step(2, 5, 700, &p) == 3, "at trip: one more");
	CHECK(th_next_step(5, 5, 800, &p) == 5, "never beyond most");
	CHECK(th_next_step(2, 5, 620, &p) == 1, "at clear: one less");
	CHECK(th_next_step(0, 5, 300, &p) == 0, "never below 0");
	CHECK(th_next_step(1, 5, 950, &p) == 5, "critical: all at once");
	CHECK(th_next_step(3, 5, TH_NONE, &p) == 3, "no reading: held where it is, not given back as if cool: %u", th_next_step(3, 5, TH_NONE, &p));
	CHECK(th_next_step(0, 5, TH_NONE, &p) == 0, "no reading from cool: not held back either");
	s = 5;
	for (int i = 0; i < 10; i++) {
		s = th_next_step(s, 5, TH_NONE, &p);
	}
	CHECK(s == 5, "held back all the way, then ten looks without a reading: still all the way: %u", s);
	CHECK(th_next_step(9, 5, 650, &p) == 5, "a step beyond most comes back within");
	CHECK(th_next_step(9, 5, TH_NONE, &p) == 5, "a step beyond most comes back within, a reading or none: %u", th_next_step(9, 5, TH_NONE, &p));
	/* a run: heating holds back a step a look, cooling gives back a step a look, hysteresis between */
	s = 0;
	for (int t = 600; t <= 760; t += 20) {
		s = th_next_step(s, 6, t, &p);
	}
	CHECK(s == 4, "after 700, 720, 740, 760: a step each: %u", s);
	for (int i = 0; i < 3; i++) {
		s = th_next_step(s, 6, 660, &p);
	}
	CHECK(s == 4, "held at 66 C: %u", s);
	for (int i = 0; i < 10; i++) {
		s = th_next_step(s, 6, 500, &p);
	}
	CHECK(s == 0, "cool: all given back: %u", s);
	/* rows */
	CHECK(th_row(20, 8, 0) == 20 && th_row(20, 8, 5) == 15 && th_row(20, 8, 12) == 8 && th_row(20, 8, 99) == 8, "rows");
	CHECK(th_row(5, 9, 3) == 5, "a floor above the top: the top, untouched");
	/* the panel */
	CHECK(th_backlight_cap(0, 6, 600) == 1000 && th_backlight_cap(6, 6, 600) == 600 && th_backlight_cap(3, 6, 600) == 800,
	    "%u %u %u", th_backlight_cap(0, 6, 600), th_backlight_cap(6, 6, 600), th_backlight_cap(3, 6, 600));
	CHECK(th_backlight_cap(3, 0, 600) == 1000, "nothing to hold back: full");
	/* Prime-park recommended-core mask: NEVER drops logical CPU 0 */
	CHECK(th_prime_park_mask(0x3fu, 0x0fu) == 0x0fu, "bootcpu=2 (Perf 0..3, Prime 4..5) parks both Prime: %#x",
	    th_prime_park_mask(0x3fu, 0x0fu));
	CHECK(th_prime_park_mask(0x3fu, 0x3cu) == 0x3du, "bootcpu=6 (Prime 0..1, Perf 2..5) keeps CPU 0, parks CPU 1: %#x",
	    th_prime_park_mask(0x3fu, 0x3cu));
	CHECK(th_prime_park_mask(0xffu, 0x3fu) == 0x3fu, "8-core (Perf 0..5, Prime 6..7): %#x",
	    th_prime_park_mask(0xffu, 0x3fu));
	CHECK(th_prime_park_mask(0x0fu, 0x0eu) == 0u, "single Prime at CPU 0 cannot be parked -> no-op: %#x",
	    th_prime_park_mask(0x0fu, 0x0eu));
	CHECK(th_prime_park_mask(0x3fu, 0x3fu) == 0u && th_prime_park_mask(0x3fu, 0u) == 0u && th_prime_park_mask(0u, 0u) == 0u,
	    "homogeneous or empty topology -> no-op");
	/* Adaptive idle Prime parking hysteresis + deadband + instant unpark + screen-off reset */
	{
		struct prime_idle_state st = { 0 };
		bool parked = false;

		for (unsigned i = 0; i < PRIME_IDLE_CALM_TICKS - 1u; i++) {
			parked = prime_idle_step(&st, 10u, 40u, 90u, false, false, false);
		}
		CHECK(!parked && st.calm_ticks == 31u, "not parked before 32 consecutive calm ticks: %u", st.calm_ticks);
		/* Interrupted by frame_moving on tick 32 -> resets calm counter cleanly */
		parked = prime_idle_step(&st, 10u, 40u, 90u, false, true, false);
		CHECK(!parked && st.calm_ticks == 0u, "frame_moving resets calm_ticks: %u", st.calm_ticks);
		/* Prime busy == 15% does not count as calm */
		parked = prime_idle_step(&st, 15u, 20u, 40u, false, false, false);
		CHECK(!parked && st.calm_ticks == 0u, "prime_max_busy >= 15 resets calm_ticks");
		/* total_busy == 120% does not count as calm */
		parked = prime_idle_step(&st, 10u, 40u, 120u, false, false, false);
		CHECK(!parked && st.calm_ticks == 0u, "total_busy >= 120 resets calm_ticks");
		/* 32 consecutive calm ticks -> parks cleanly */
		for (unsigned i = 0; i < PRIME_IDLE_CALM_TICKS; i++) {
			parked = prime_idle_step(&st, 14u, 50u, 119u, false, false, false);
		}
		CHECK(parked, "32 calm ticks parks Prime");
		/* Deadband (120..139% aggregate, Perf < 85%, no touch): stays parked without oscillation */
		parked = prime_idle_step(&st, 0u, 70u, 139u, false, true, false);
		CHECK(parked, "deadband 139%% stays parked (no oscillation)");
		/* Instant unpark on total_busy >= 140% */
		parked = prime_idle_step(&st, 0u, 70u, 140u, false, false, false);
		CHECK(!parked && st.calm_ticks == 0u, "total_busy >= 140 unparks immediately");
		/* Re-park then instant unpark on Perf core >= 85% */
		for (unsigned i = 0; i < PRIME_IDLE_CALM_TICKS; i++) {
			parked = prime_idle_step(&st, 5u, 20u, 50u, false, false, false);
		}
		CHECK(parked, "re-parked after 32 calm ticks");
		parked = prime_idle_step(&st, 0u, 85u, 85u, false, false, false);
		CHECK(!parked, "Perf >= 85%% unparks immediately");
		/* Re-park then instant unpark on touch_moving */
		for (unsigned i = 0; i < PRIME_IDLE_CALM_TICKS; i++) {
			parked = prime_idle_step(&st, 5u, 20u, 50u, false, false, false);
		}
		CHECK(parked, "re-parked before touch test");
		parked = prime_idle_step(&st, 0u, 10u, 10u, true, false, false);
		CHECK(!parked, "touch_moving unparks immediately");
		/* Re-park then screen_off resets idle state cleanly so wake unparks immediately */
		for (unsigned i = 0; i < PRIME_IDLE_CALM_TICKS; i++) {
			parked = prime_idle_step(&st, 0u, 5u, 5u, false, false, false);
		}
		CHECK(parked, "re-parked before screen_off");
		parked = prime_idle_step(&st, 0u, 0u, 0u, false, false, true);
		CHECK(!parked && st.calm_ticks == 0u, "screen_off clears idle state so SCREEN_OFF owns parking");
	}
	printf("thermal_test: %d checks, %d failed\n", checks, failures);
	return failures != 0;
}
