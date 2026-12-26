/*
 * hm_telemetry.h: metal2vulkan telemetry row filtering, Turnip GMEM/sysmem
 * render-stats lookup and formatting, and stderr log deduplication helpers
 * for HakiosMetalCA.m.
 *
 * Pure C so formatting and filtering rules can be unit-tested on the host.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef HM_TELEMETRY_H
#define HM_TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Whether a metal2vulkan telemetry row should be emitted under m2v_tele=S. */
bool hm_telemetry_row_wanted(const char *row);

/* Caller-owned deduplication state for hm_poll_tu_render_stats() (zero-initialize before first use). */
struct hm_tu_render_stats {
	char prev[512];
};

/* Format a Turnip tu_pandora_render_stats() line into OUT (without trailing newline).
 * Returns false if RAW_BUF is empty or invalid. */
bool hm_format_tu_render_stats(const char *prefix, int seconds, const char *raw_buf, char *out, size_t out_size);

/* Format a Turnip raw stats buffer with caller-owned change deduplication in STATE (optional).
 * When ONLY_CHANGED is true and STATE is non-NULL, returns false if RAW_BUF matches STATE->prev. */
bool hm_telemetry_format_tu_stats(struct hm_tu_render_stats *state, const char *prefix, int seconds,
    bool only_changed, const char *raw_buf, char *out, size_t out_size);

/* Poll Turnip's tu_pandora_render_stats() and format into OUT (without trailing newline).
 * When ONLY_CHANGED is true and STATE is non-NULL, returns false if the raw stats string is unchanged. */
bool hm_poll_tu_render_stats(struct hm_tu_render_stats *state, const char *prefix, int seconds,
    bool only_changed, char *out, size_t out_size);

/* Digit-ignoring FNV-1a hash used to deduplicate Turnip / runtime stderr lines. */
uint32_t hm_stderr_line_hash(const char *line);

/* Whether a stderr line carries a high-signal prefix allowed past the first 40 lines. */
bool hm_stderr_line_is_important(const char *line);

/* Whether a stderr line looks like an error, refusal, or warning (saved as last stderr). */
bool hm_stderr_line_is_error_like(const char *line);

#ifdef __cplusplus
}
#endif

#endif /* HM_TELEMETRY_H */
