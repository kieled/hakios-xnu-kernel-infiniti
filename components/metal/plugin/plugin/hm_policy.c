/*
 * hm_policy.c: process allowlist, boot-arg parsing, Turnip/m2v runtime policy,
 * and telemetry cadence rules for HakiosMetalCA.m.
 *
 * SPDX-License-Identifier: MIT
 */

#include "hm_policy.h"

#include <stdlib.h>
#include <string.h>

#ifdef __APPLE__
#include <mach-o/dyld.h>
#include <sys/sysctl.h>
#endif

static void
hm_copy_str(char *dst, size_t dst_size, const char *src, size_t src_len)
{
	if (dst == NULL || dst_size == 0) {
		return;
	}
	if (src == NULL) {
		dst[0] = '\0';
		return;
	}
	if (src_len >= dst_size) {
		src_len = dst_size - 1;
	}
	memcpy(dst, src, src_len);
	dst[src_len] = '\0';
}

bool
hm_listed(const char *list, const char *name)
{
	size_t length, word;

	if (list == NULL || name == NULL) {
		return false;
	}
	length = strlen(name);
	for (const char *at = list; *at != '\0' && *at != ' '; at += word + (at[word] == ',')) {
		word = strcspn(at, ", ");
		if (word == length && strncmp(at, name, length) == 0) {
			return true;
		}
	}
	return false;
}

bool
hm_boot_arg_token_present(const char *args, const char *token)
{
	size_t tlen;
	const char *at;

	if (args == NULL || token == NULL || token[0] == '\0') {
		return false;
	}
	tlen = strlen(token);
	for (at = strstr(args, token); at != NULL; at = strstr(at + 1, token)) {
		if ((at == args || at[-1] == ' ') && (at[tlen] == '\0' || at[tlen] == ' ')) {
			return true;
		}
	}
	return false;
}

bool
hm_boot_arg_extract_value(const char *args, const char *key, char *out, size_t out_size)
{
	const char *at;
	size_t klen, vlen;

	if (out != NULL && out_size > 0) {
		out[0] = '\0';
	}
	if (args == NULL || key == NULL) {
		return false;
	}
	at = strstr(args, key);
	if (at == NULL) {
		return false;
	}
	klen = strlen(key);
	at += klen;
	vlen = strcspn(at, " ");
	hm_copy_str(out, out_size, at, vlen);
	return true;
}

bool
hm_policy_should_show(const char *name, const char *bootargs, bool has_m2v, bool is_owner_app, bool *cam_disabled)
{
	const char *args = bootargs != NULL ? bootargs : "";
	const char *at;

	if (cam_disabled != NULL) {
		*cam_disabled = false;
	}
	if (name == NULL) {
		return false;
	}
	if (strcmp(name, "backboardd") == 0) {
		return true;
	}
	if ((at = strstr(args, "metal_not=")) != NULL && hm_listed(at + 10, name)) {
		return false;
	}
	if ((at = strstr(args, "metal_procs=")) != NULL && hm_listed(at + 12, name)) {
		return true;
	}
	if (strcmp(name, "cameracaptured") == 0 && hm_boot_arg_token_present(args, "cam=0")) {
		if (cam_disabled != NULL) {
			*cam_disabled = true;
		}
		return false;
	}
	if (has_m2v && strstr(args, "metal_m2v=1") != NULL && strcmp(name, "iconservicesagent") == 0) {
		return true;
	}
	if (strstr(args, "metal_all=1") != NULL || hm_listed(HM_SHOWN, name)) {
		return true;
	}
	return strstr(args, "metal_apps=0") == NULL && is_owner_app;
}

enum hm_tu_host_mode
hm_policy_tu_host_mode(const char *name, const char *bootargs, bool is_window_server)
{
	const char *args = bootargs != NULL ? bootargs : "";

	if (strstr(args, "tu_host=1") != NULL) {
		return HM_TU_HOST_BOOTARG;
	}
	if (strstr(args, "tu_host=0") == NULL && !is_window_server && name != NULL && hm_listed(HM_HOST_IMPORT, name)) {
		return HM_TU_HOST_LISTED;
	}
	return HM_TU_HOST_OFF;
}

bool
hm_policy_parse_tu_autotune(const char *raw, struct hm_tu_autotune_override *out)
{
	char line[128];
	char *p;
	size_t len;

	if (out == NULL) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	if (raw == NULL) {
		return false;
	}
	len = strcspn(raw, "\r\n");
	hm_copy_str(line, sizeof(line), raw, len);
	p = line;
	while (*p == ' ' || *p == '\t') {
		p++;
	}
	if (*p == '\0') {
		return false;
	}
	if (strcmp(p, "default") == 0) {
		out->kind = HM_TU_OV_DEFAULT;
		return true;
	}
	if (strncmp(p, "debug:", 6) == 0 && p[6] != '\0') {
		out->kind = HM_TU_OV_DEBUG;
		hm_copy_str(out->value, sizeof(out->value), p + 6, strlen(p + 6));
		return true;
	}
	{
		size_t vlen = strcspn(p, " \t");
		char *f = p + vlen;

		out->kind = HM_TU_OV_ALGO;
		hm_copy_str(out->value, sizeof(out->value), p, vlen);
		while (*f == ' ' || *f == '\t') {
			f++;
		}
		if (*f != '\0') {
			hm_copy_str(out->flags, sizeof(out->flags), f, strlen(f));
		}
		return true;
	}
}

void
hm_policy_tele_config(const char *prog, const char *bootargs, bool is_ws, struct hm_tele_policy *out)
{
	const char *args = bootargs != NULL ? bootargs : "";
	const bool is_webkit_gpu = prog != NULL && strstr(prog, "WebKit.GPU") != NULL;
	int tele_secs = 0;
	bool tele_explicit_off = false;
	bool tele_all = false;
	const char *at;

	if (out == NULL) {
		return;
	}
	if ((at = strstr(args, "m2v_tele=")) != NULL) {
		tele_secs = atoi(at + 9);
		if (tele_secs <= 0) {
			tele_explicit_off = true;
			tele_secs = 0;
		}
	}
	tele_all = strstr(args, "m2v_tele_all=1") != NULL;
	/*
	 * m2v_tele=S only increases polling cadence for backboardd, WebKit.GPU (needed by GPU GMEM benches),
	 * or explicit m2v_tele_all=1; all other Metal clients stay at 30 s change-only polling so m2v_tele
	 * never wakes SpringBoard/Widgets/PosterBoard/Preferences every 5 s.
	 */
	out->tele_enabled = tele_secs > 0 && (is_ws || is_webkit_gpu || tele_all);
	out->every = out->tele_enabled ? (tele_secs / 5 > 0 ? tele_secs / 5 : 1) : 0;
	out->tele_explicit_off = tele_explicit_off;
	out->others = !is_ws && !out->tele_enabled;
}

bool
hm_read_bootargs(char *buf, size_t size)
{
	if (buf == NULL || size == 0) {
		return false;
	}
	buf[0] = '\0';
#ifdef __APPLE__
	{
		size_t n = size - 1;

		if (sysctlbyname("kern.bootargs", buf, &n, NULL, 0) == 0) {
			buf[n < size ? n : size - 1] = '\0';
			return true;
		}
	}
#endif
	return false;
}

bool
hm_boot_arg_set(const char *what)
{
	char args[1024];

	if (what == NULL) {
		return false;
	}
	return hm_read_bootargs(args, sizeof(args)) && strstr(args, what) != NULL;
}

bool
hm_window_server(void)
{
	static int is = -1;

	if (is < 0) {
#ifdef __APPLE__
		const char *name = getprogname();

		is = name != NULL && strcmp(name, "backboardd") == 0;
#else
		is = 0;
#endif
	}
	return is != 0;
}

/*
 * Whether this process is an app of the owner's: its executable is in an app bundle container, where the installer puts
 * apps (components/installer) and where Apple's does. Such an app has no other road: one that asks for a device and gets
 * none crashes (X, Spotify and Subway Surfers did on 16.5, each working once it was shown the device). The system's own
 * programs and extensions keep the road they take without one, each shown the device by name once it was seen to work.
 * An extension inside an app (.appex) is left out: a widget's renderer runs while nobody looks at it.
 */
bool
hm_owner_app(void)
{
#ifdef __APPLE__
	char path[1024];
	uint32_t size = sizeof(path);

	return _NSGetExecutablePath(path, &size) == 0 && strstr(path, "/containers/Bundle/Application/") != NULL &&
	       strstr(path, ".appex/") == NULL;
#else
	return false;
#endif
}
