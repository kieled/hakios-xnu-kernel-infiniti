/*
 * hm_m2v_cache.h: per-user shader cache ownership checks and read-only
 * /hakios/share/m2v-seed seeding (zero-copy symlinks for immutable cache blobs,
 * atomic copy for O_RDWR/mmap/flock files) for HakiosMetalCA.m.
 *
 * Pure POSIX C so it can be unit-tested on the host.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef HM_M2V_CACHE_H
#define HM_M2V_CACHE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct hm_seed_stats {
	unsigned files;
	unsigned symlinks;
	unsigned copied;
	uint64_t bytes;
	unsigned seq;
};

/*
 * Whether DIR may hold this process's compiled stages: made 0700 when missing, and taken only when it is a directory
 * (not a link) of this process's user.
 */
bool hm_own_cache_dir(const char *dir);

/*
 * Files opened O_RDWR / mmap(MAP_SHARED) / flock in-place MUST be copied into the writable per-process
 * cache dir; immutable cache blobs can be symlinked into /hakios/share/m2v-seed.
 */
bool hm_seed_needs_copy(const char *name);

/*
 * Seed DST_ROOT from SEED_ROOT (no-op if either directory is missing or unwritable).
 * If OUT_STATS is non-NULL, receives counts of seeded files/symlinks/copied bytes.
 */
void hm_seed_m2v_cache(const char *seed_root, const char *dst_root, struct hm_seed_stats *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* HM_M2V_CACHE_H */
