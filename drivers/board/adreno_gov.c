/*
 * Gen8 Adreno GPU DVFS and thermal governor (drivers/board/adreno_gov.c).
 *
 * Dynamically scales the Gen8 3D core OPP and DDR bus vote over HFI between its idle floor
 * (default_speed, e.g. 160 MHz) and its active ceiling (adreno_speed or 1000 MHz), capped by
 * thermal=2 / hakios_thermal_guard(), with touch/display boost via hakios_gpu_boost().
 */
#include "adreno_internal.h"

/*
 * Boot-arg gpu_gov=1 (default on Gen8): dynamically scale the Gen8 3D core between its idle floor (default_speed,
 * e.g. 160 MHz) and its active ceiling (adreno_speed or 1000 MHz), capped by thermal=2. gpu_gov=0 keeps the fixed
 * boot speed from adreno_speed.
 */
uint32_t gpu_gov = 1;
uint32_t gpu_gov_max_idx;
volatile uint32_t gpu_gov_stop, gpu_gov_running, gpu_gov_sleeping;
uint32_t gpu_gov_kick;
int gpu_gov_wake;
uint64_t gpu_boost_at;

/* Change Gen8 GX OPP + DDR bus vote at runtime over HFI; returns true on GMU ACK. */
bool
gen8_set_perf_level(uint32_t perf_idx)
{
	uint32_t khz, bw_vote, vote[4];
	bool ok;

	if (adreno_gpu_profile == NULL || perf_idx < 1 || perf_idx >= adreno_gpu_profile->speed_count) {
		return false;
	}
	lck_mtx_lock(&adreno_hfi_lock);
	if (!adreno_gpu_kept || adreno_gpu_gx_lost || !adreno_gmu_talks || !adreno_core_is_on ||
	    os_atomic_load(&gpu_gov_stop, acquire) != 0) {
		lck_mtx_unlock(&adreno_hfi_lock);
		return false;
	}
	if (perf_idx == gen8_active_perf_idx) {
		lck_mtx_unlock(&adreno_hfi_lock);
		return true;
	}
	khz = adreno_gpu_profile->speeds[perf_idx].khz;
	bw_vote = 0xffff0000u | gen8_bw_idx_for_khz(khz);
	vote[0] = 0;
	vote[1] = 1;
	vote[2] = perf_idx;
	vote[3] = bw_vote;
	ok = adreno_hfi_send_quiet(HFI_GX_BW_PERF_VOTE, vote, 4);
	if (ok) {
		gen8_active_perf_idx = perf_idx;
		gen8_active_bw_vote = bw_vote;
		adreno_core_khz = khz;
	}
	lck_mtx_unlock(&adreno_hfi_lock);
	return ok;
}

#define GPU_GOV_MS                16u
#define GPU_GOV_IDLE_MS           250u
#define GPU_GOV_BOOST_MS          120u
#define GPU_GOV_BOOST_KHZ         580000u /* ~578 MHz (idx 10 on SM8850 Bin 1) */
#define GPU_GOV_BOOST_IDX         10u     /* fallback when profile speeds are unavailable */
#define GPU_GOV_WAKE_KHZ          425000u /* ~422 MHz (idx 7 on SM8850 Bin 1) on wake from idle_sleep */
#define GPU_GOV_WAKE_IDX          7u      /* fallback when profile speeds are unavailable */
#define GPU_GOV_DOWN_HYST         4u      /* 4 ticks (~64 ms at 16 ms) before stepping down */
#define GPU_GOV_THERMAL_START     5u      /* ~25% of 20: begin GPU thermal capping alongside CPU braking */
#define GPU_GOV_THERMAL_CRIT      18u     /* critical thermal: allow dropping below active floor */
#define GPU_GOV_THERMAL_FLOOR_KHZ 580000u /* ~578 MHz (idx 10 on SM8850 Bin 1) active floor while th_s < crit */
#define GPU_GOV_THERMAL_FLOOR_IDX 10u     /* fallback when profile speeds are unavailable */

uint32_t
gpu_gov_idx_for_khz(const struct adreno_board_profile *p, uint32_t target_khz, uint32_t fallback_idx)
{
	uint32_t best = 0u;
	bool has_nonzero = false;

	if (p == NULL || p->speed_count <= 1u) {
		return fallback_idx > 0u ? fallback_idx : 1u;
	}
	uint32_t top = p->speed_count - 1u;

	for (uint32_t i = 1u; i <= top; i++) {
		uint32_t khz = p->speeds[i].khz;

		if (khz == 0u) {
			continue;
		}
		has_nonzero = true;
		if (khz <= target_khz) {
			best = i;
		}
	}
	if (!has_nonzero) {
		return MIN(top, MAX(1u, fallback_idx));
	}
	return best != 0u ? best : 1u;
}

void
hakios_gpu_boost(void)
{
	uint64_t now = mach_absolute_time();

	os_atomic_store(&gpu_boost_at, now != 0 ? now : 1ull, release);
	gpu_gov_signal();
}

/*
 * Compute the thermal-capped GPU OPP ceiling. Begin stepping the GPU ceiling down smoothly at ~25%
 * of th_of when th_of >= 20 (step 5 of 20), or ~50% of th_of when narrowed by scmi_max/scmi_prime_max
 * (e.g. step 4 of 7, step 6 of 11), down to an active floor at ~580 MHz (idx 10 = 578 MHz on SM8850 Bin 1)
 * so 120 Hz Liquid Glass compositing is not starved under normal warmth, lifting that floor at critical
 * thermal (step >= 18 when th_of >= 20, or ~90% when th_of < 20).
 */
uint32_t
gpu_gov_compute_cap(uint32_t min_idx, uint32_t max_idx, uint32_t th_s, uint32_t th_of, uint32_t th_g)
{
	uint32_t cap = max_idx;

	if (th_of != 0) {
		uint32_t start = th_of >= 20u ? GPU_GOV_THERMAL_START :
		    MIN(th_of, MAX(1u, (th_of * 50u + 50u) / 100u));
		uint32_t crit = th_of >= 20u ? GPU_GOV_THERMAL_CRIT :
		    MIN(th_of, MAX(start + 1u, (th_of * 90u + 50u) / 100u));

		if (th_s >= start) {
			uint32_t eff_s = MIN(th_s, th_of);
			uint32_t floor_ref = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_THERMAL_FLOOR_KHZ,
			    GPU_GOV_THERMAL_FLOOR_IDX);
			uint32_t floor_idx = th_s >= crit ? min_idx :
			    MIN(max_idx, MAX(min_idx, floor_ref));

			if (th_of >= start) {
				uint32_t num = eff_s - (start - 1u);
				uint32_t den = th_of - (start - 1u);
				uint32_t drop = ((max_idx - min_idx) * num + den / 2u) / den;

				cap = max_idx > min_idx + drop ? max_idx - drop : min_idx;
			} else {
				cap = min_idx;
			}
			if (cap < floor_idx) {
				cap = floor_idx;
			}
		}
	}
	if (th_g != 0) {
		/* Thermal guard / Low Power Mode step (0..9 -> min_idx..max_idx ceiling) */
		uint32_t gdrop = (max_idx - min_idx) * MIN(th_g, 9u) / 9u;
		uint32_t gcap = max_idx > min_idx + gdrop ? max_idx - gdrop : min_idx;

		if (gcap < cap) {
			cap = gcap;
		}
	}
	return cap;
}

uint32_t
gpu_gov_compute_target(uint32_t min_idx, uint32_t cap, uint32_t cur, uint32_t wake_idx, uint32_t boost_idx,
    uint32_t raw_busy, uint32_t ewma_busy, uint32_t dsub, bool active_now, bool idle_expired,
    bool boost_active, bool woke_from_idle, uint32_t *down_ticks, uint32_t *high_ticks)
{
	uint32_t target = cur;
	uint32_t eff_busy = MAX(raw_busy, ewma_busy);

	if (!active_now && dsub == 0 && !boost_active && idle_expired) {
		target = min_idx;
		*down_ticks = 0;
		*high_ticks = 0;
	} else if (woke_from_idle && (active_now || dsub != 0)) {
		uint32_t wake_target = MIN(cap, MAX(min_idx, wake_idx));

		target = MAX(cur, wake_target);
		*down_ticks = 0;
		*high_ticks = 0;
	} else if (raw_busy >= 85u) {
		if (++(*high_ticks) >= 2u) {
			target = cap;
		} else {
			target = MIN(cap, cur + 4u);
		}
		*down_ticks = 0;
	} else if (eff_busy >= 70u) {
		target = MIN(cap, cur + 2u);
		*down_ticks = 0;
		*high_ticks = 0;
	} else if (eff_busy >= 50u) {
		target = MIN(cap, cur + 1u);
		*down_ticks = 0;
		*high_ticks = 0;
	} else if (ewma_busy >= 25u) {
		*down_ticks = 0;
		*high_ticks = 0;
	} else {
		*high_ticks = 0;
		if (!boost_active) {
			if (++(*down_ticks) >= GPU_GOV_DOWN_HYST) {
				uint32_t step_down = ewma_busy < 10u ? 2u : 1u;

				target = cur > min_idx + step_down ? cur - step_down : min_idx;
				*down_ticks = 0;
			}
		} else {
			*down_ticks = 0;
		}
	}
	if (boost_active) {
		uint32_t boost_target = MIN(cap, MAX(min_idx, boost_idx));

		if (target < boost_target) {
			target = boost_target;
		}
		*down_ticks = 0;
	}
	if (target > cap) {
		target = cap;
	}
	if (target < min_idx) {
		target = min_idx;
	}
	return target;
}

static void
gpu_gov_thread(void *arg __unused, wait_result_t wr __unused)
{
	const uint32_t min_idx = adreno_gpu_profile->default_speed;
	const uint32_t max_idx = MAX(min_idx, gpu_gov_max_idx);
	const uint32_t wake_idx = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_WAKE_KHZ, GPU_GOV_WAKE_IDX);
	const uint32_t boost_idx = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_BOOST_KHZ, GPU_GOV_BOOST_IDX);
	uint64_t prev_ticks = os_atomic_load(&adreno_gpu_total_ticks, relaxed);
	uint64_t prev_sample_us = 0, gpu_active_since_us = 0, init_ns = 0;
	uint32_t prev_seq = os_atomic_load(&adreno_gpu_submit_seq, acquire);
	uint32_t down_ticks = 0, high_ticks = 0, ewma_busy = 0, failures = 0;
	bool idle_sleep = false;
	uint32_t idle_kick = 0, idle_seq = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &init_ns);
	prev_sample_us = init_ns / 1000ull;

	while (os_atomic_load(&gpu_gov_stop, acquire) == 0 && adreno_gpu_kept && !adreno_gpu_gx_lost) {
		bool woke_from_idle = false;

		if (idle_sleep) {
			woke_from_idle = true;
			assert_wait(&gpu_gov_wake, THREAD_UNINT);
			os_atomic_store(&gpu_gov_sleeping, 1u, seq_cst);
			if (os_atomic_load(&gpu_gov_stop, seq_cst) != 0 || !adreno_gpu_kept || adreno_gpu_gx_lost ||
			    os_atomic_load(&gpu_gov_kick, seq_cst) != idle_kick ||
			    os_atomic_load(&adreno_gpu_submit_seq, seq_cst) != idle_seq) {
				os_atomic_store(&gpu_gov_sleeping, 0u, seq_cst);
				clear_wait(current_thread(), THREAD_AWAKENED);
				idle_sleep = false;
			} else {
				thread_block(THREAD_CONTINUE_NULL);
				os_atomic_store(&gpu_gov_sleeping, 0u, seq_cst);
				idle_sleep = false;
			}
		} else {
			assert_wait_timeout(&gpu_gov_wake, THREAD_UNINT, GPU_GOV_MS, NSEC_PER_MSEC);
			if (os_atomic_load(&gpu_gov_stop, acquire) != 0 || !adreno_gpu_kept || adreno_gpu_gx_lost) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				break;
			}
			thread_block(THREAD_CONTINUE_NULL);
		}
		if (os_atomic_load(&gpu_gov_stop, acquire) != 0 || !adreno_gpu_kept || adreno_gpu_gx_lost) {
			break;
		}
		uint32_t sample_kick = os_atomic_load(&gpu_gov_kick, acquire);
		uint64_t ticks = os_atomic_load(&adreno_gpu_total_ticks, relaxed);
		uint32_t seq = os_atomic_load(&adreno_gpu_submit_seq, acquire);
		uint64_t last_sub = os_atomic_load(&adreno_gpu_last_submit_at, acquire);
		uint64_t boost_at = os_atomic_load(&gpu_boost_at, acquire);
		uint32_t fence = os_atomic_load(&adreno_gpu_committed_fence, acquire);
		uint64_t now = mach_absolute_time(), now_ns = 0;
		uint64_t dticks = ticks - prev_ticks;
		uint32_t dsub = seq - prev_seq;
		bool active_now = fence != 0 && !hakios_gpu_done(fence);
		bool boost_active = false;
		uint64_t idle_ns = 0, now_us, dt_us, done_us, inflight_us = 0, busy_us;
		uint32_t raw_busy_pct, cur = gen8_active_perf_idx, cap, target;
		uint32_t th_of = 0, th_s = hakios_thermal_step(&th_of);
		uint32_t th_g = hakios_thermal_guard();

		absolutetime_to_nanoseconds(now, &now_ns);
		now_us = now_ns / 1000ull;
		dt_us = now_us > prev_sample_us ? now_us - prev_sample_us : GPU_GOV_MS * 1000ull;
		if (dt_us < 1000ull) {
			dt_us = 1000ull;
		} else if (dt_us > 100000ull) {
			dt_us = 100000ull;
		}
		done_us = dticks * 10ull / 192ull;
		if (active_now) {
			if (gpu_active_since_us == 0) {
				uint64_t sub_us = prev_sample_us;

				if (last_sub != 0) {
					uint64_t sub_ns = 0;

					absolutetime_to_nanoseconds(last_sub, &sub_ns);
					sub_us = sub_ns / 1000ull;
					if (sub_us < prev_sample_us) {
						sub_us = prev_sample_us;
					} else if (sub_us > now_us) {
						sub_us = now_us;
					}
				}
				gpu_active_since_us = sub_us;
			}
			uint64_t inflight_start = MAX(prev_sample_us, gpu_active_since_us);

			if (now_us > inflight_start) {
				inflight_us = now_us - inflight_start;
			}
		} else {
			gpu_active_since_us = 0;
		}
		busy_us = MIN(dt_us, done_us + inflight_us);
		raw_busy_pct = (uint32_t)MIN(100ull, (busy_us * 100ull) / dt_us);
		if (woke_from_idle) {
			ewma_busy = raw_busy_pct;
			down_ticks = 0;
			high_ticks = 0;
		} else {
			ewma_busy = (ewma_busy * 5u + raw_busy_pct * 3u + 4u) / 8u;
		}
		prev_sample_us = now_us;
		prev_ticks = ticks;
		prev_seq = seq;
		if (boost_at != 0) {
			if (now >= boost_at) {
				uint64_t boost_ns = 0;

				absolutetime_to_nanoseconds(now - boost_at, &boost_ns);
				boost_active = boost_ns < (uint64_t)GPU_GOV_BOOST_MS * NSEC_PER_MSEC;
			} else {
				boost_active = true;
			}
		}
		if (!active_now && last_sub != 0 && now > last_sub) {
			absolutetime_to_nanoseconds(now - last_sub, &idle_ns);
		}
		bool idle_expired = last_sub == 0 || idle_ns >= (uint64_t)GPU_GOV_IDLE_MS * NSEC_PER_MSEC;

		cap = gpu_gov_compute_cap(min_idx, max_idx, th_s, th_of, th_g);
		target = gpu_gov_compute_target(min_idx, cap, cur, wake_idx, boost_idx, raw_busy_pct, ewma_busy,
		    dsub, active_now, idle_expired, boost_active, woke_from_idle, &down_ticks, &high_ticks);
		if (target != cur) {
			if (!gen8_set_perf_level(target)) {
				if (++failures >= 3u) {
					printf("adreno: gpu_gov: HFI vote failed %u times; stopping GPU DVFS at %u MHz\n",
					    failures, adreno_core_khz / 1000);
					break;
				}
			} else {
				failures = 0;
			}
		}
		if (!active_now && dsub == 0 && !boost_active && idle_expired &&
		    gen8_active_perf_idx == min_idx) {
			idle_sleep = true;
			idle_kick = sample_kick;
			idle_seq = seq;
			gpu_active_since_us = 0;
			ewma_busy = 0;
		}
	}
	os_atomic_store(&gpu_gov_sleeping, 0u, seq_cst);
	os_atomic_store(&gpu_gov_running, 0, release);
}

void
gpu_gov_start(void)
{
	thread_t thread;

	if (!is_gen8() || gpu_gov == 0 || adreno_gpu_profile == NULL || gpu_gov_max_idx <= adreno_gpu_profile->default_speed) {
		return;
	}
	os_atomic_store(&gpu_gov_stop, 0, release);
	os_atomic_store(&gpu_gov_sleeping, 0, release);
	os_atomic_store(&gpu_gov_running, 1, release);
	if (kernel_thread_start(gpu_gov_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
		printf("adreno: gpu_gov: Gen8 DVFS active (%u..%u MHz, idx %u..%u)\n",
		    adreno_gpu_profile->speeds[adreno_gpu_profile->default_speed].khz / 1000,
		    adreno_gpu_profile->speeds[gpu_gov_max_idx].khz / 1000,
		    adreno_gpu_profile->default_speed, gpu_gov_max_idx);
	} else {
		os_atomic_store(&gpu_gov_running, 0, release);
	}
}

bool
gpu_gov_quiesce(void)
{
	lck_mtx_lock(&adreno_hfi_lock);
	os_atomic_store(&gpu_gov_stop, 1, seq_cst);
	lck_mtx_unlock(&adreno_hfi_lock);
	if (os_atomic_load(&gpu_gov_running, acquire) == 0) {
		return true;
	}
	thread_wakeup(&gpu_gov_wake);
	for (unsigned i = 0; i < 500 && os_atomic_load(&gpu_gov_running, acquire) != 0; i++) {
		if (i > 0 && (i % 50u) == 0) {
			thread_wakeup(&gpu_gov_wake);
		}
		sleep_ms(1);
	}
	return os_atomic_load(&gpu_gov_running, acquire) == 0;
}
