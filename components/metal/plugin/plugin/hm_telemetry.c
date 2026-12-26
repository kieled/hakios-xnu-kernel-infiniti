/*
 * hm_telemetry.c: metal2vulkan telemetry row filtering, Turnip GMEM/sysmem
 * render-stats lookup and formatting, and stderr log deduplication helpers
 * for HakiosMetalCA.m.
 *
 * SPDX-License-Identifier: MIT
 */

#include "hm_telemetry.h"

#include <ctype.h>
#include <dlfcn.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

bool
hm_telemetry_row_wanted(const char *row)
{
	static const char *const wanted[] = {
		"MEM ", "PS ", "RM ", "H ", "G ", "J ", "V ",
		"T ", "L ", "N ", "SH ", "ST ", "SC ", "SCb",
	};

	if (row == NULL) {
		return false;
	}
	for (size_t w = 0; w < sizeof(wanted) / sizeof(wanted[0]); w++) {
		if (strncmp(row, wanted[w], strlen(wanted[w])) == 0) {
			return true;
		}
	}
	return false;
}

bool
hm_format_tu_render_stats(const char *prefix, int seconds, const char *raw_buf, char *out, size_t out_size)
{
	unsigned long long gmem = 0, sysmem = 0, total;
	const char *sp;

	if (prefix == NULL || raw_buf == NULL || raw_buf[0] == '\0' || out == NULL || out_size == 0) {
		return false;
	}
	(void)sscanf(raw_buf, "gmem %llu", &gmem);
	sp = strstr(raw_buf, "sysmem ");
	if (sp != NULL) {
		(void)sscanf(sp, "sysmem %llu", &sysmem);
	}
	total = gmem + sysmem;
	if (total > 0) {
		snprintf(out, out_size, "%s %d: TU (gmem %.1f%%) %s", prefix, seconds,
		    (100.0 * (double)gmem) / (double)total, raw_buf);
	} else {
		snprintf(out, out_size, "%s %d: TU %s", prefix, seconds, raw_buf);
	}
	return true;
}

static pthread_once_t hm_tu_stats_once = PTHREAD_ONCE_INIT;
static size_t (*hm_tu_stats_fn_ptr)(char *, size_t);

static void
hm_tu_stats_lookup(void)
{
	hm_tu_stats_fn_ptr = (size_t (*)(char *, size_t))dlsym(RTLD_DEFAULT, "tu_pandora_render_stats");
	if (hm_tu_stats_fn_ptr == NULL) {
		void *h = dlopen("/hakios/lib/libvulkan_freedreno.dylib", RTLD_NOLOAD | RTLD_LAZY);
		if (h != NULL) {
			hm_tu_stats_fn_ptr = (size_t (*)(char *, size_t))dlsym(h, "tu_pandora_render_stats");
			dlclose(h);
		}
	}
}

static size_t (*hm_tu_render_stats_fn(void))(char *, size_t)
{
	(void)pthread_once(&hm_tu_stats_once, hm_tu_stats_lookup);
	return hm_tu_stats_fn_ptr;
}

bool
hm_telemetry_format_tu_stats(struct hm_tu_render_stats *state, const char *prefix, int seconds,
    bool only_changed, const char *raw_buf, char *out, size_t out_size)
{
	size_t len;

	if (raw_buf == NULL || raw_buf[0] == '\0') {
		return false;
	}
	if (state != NULL) {
		if (only_changed && strcmp(raw_buf, state->prev) == 0) {
			return false;
		}
		len = strlen(raw_buf);
		if (len >= sizeof(state->prev)) {
			len = sizeof(state->prev) - 1;
		}
		memcpy(state->prev, raw_buf, len);
		state->prev[len] = '\0';
	}
	return hm_format_tu_render_stats(prefix, seconds, raw_buf, out, out_size);
}

bool
hm_poll_tu_render_stats(struct hm_tu_render_stats *state, const char *prefix, int seconds,
    bool only_changed, char *out, size_t out_size)
{
	size_t (*fn)(char *, size_t) = hm_tu_render_stats_fn();
	char buf[512] = "";

	if (fn == NULL || fn(buf, sizeof(buf)) == 0 || buf[0] == '\0') {
		return false;
	}
	return hm_telemetry_format_tu_stats(state, prefix, seconds, only_changed, buf, out, out_size);
}

uint32_t
hm_stderr_line_hash(const char *line)
{
	uint32_t h = 2166136261u;

	if (line == NULL) {
		return h;
	}
	for (const char *c = line; *c != '\0'; c++) {
		if (*c < '0' || *c > '9') {
			h = (h ^ (uint8_t)*c) * 16777619u;
		}
	}
	return h;
}

bool
hm_stderr_line_is_important(const char *line)
{
	if (line == NULL) {
		return false;
	}
	return strstr(line, "metal2vulkan:") != NULL || strstr(line, "TU: ") != NULL ||
	       strstr(line, "native-metal") != NULL;
}

static bool
hm_contains_ci(const char *haystack, const char *needle)
{
	size_t nlen;

	if (haystack == NULL || needle == NULL || needle[0] == '\0') {
		return false;
	}
	nlen = strlen(needle);
	for (const char *p = haystack; *p != '\0'; p++) {
		size_t i = 0;

		while (i < nlen && p[i] != '\0' &&
		       tolower((unsigned char)p[i]) == tolower((unsigned char)needle[i])) {
			i++;
		}
		if (i == nlen) {
			return true;
		}
	}
	return false;
}

bool
hm_stderr_line_is_error_like(const char *line)
{
	return hm_contains_ci(line, "error") || hm_contains_ci(line, "refus") || hm_contains_ci(line, "warn");
}
