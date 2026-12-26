/*
 * Host unit tests for the SM8850 Apple USB Mode 1 opt-in gate and /dev/hakios-usbmux bridge
 * (drivers/board/hakios_usbmux.c), compiled as it is against fakekernel and a mock QcomXnuUsbDebug
 * hardware backend.
 *
 * Scenarios verified (one scenario per process):
 *   default_off_refuses_eperm            — without usb_apple=1, 0 HW calls, usb_apple=0, EPERM on writes
 *   non_sm8850_board_refused             — board without HAKIOS_HAS_USB_SM8850 never touches HW even with usb_apple=1
 *   opt_in_usb_apple_starts_and_quiesces — usb_apple=1 brings up Apple Mode 1 with OP15 dynamic ECID serial and quiesces cleanly
 *   qualify_refusal_returns_enotsup      — inherited-state / SMMU SID 0x40 qualification refusal returns ENOTSUP
 */
#include <unistd.h>

#include "fakekernel.h"
#include "board/board.h"
#include "board/usbcdc/include/QcomXnuUsbDebug.h"

#ifndef IO_NDELAY
#define IO_NDELAY 0x04
#endif
#ifndef ERESTART
#define ERESTART (-1)
#endif

static size_t
test_strlcpy(char *dst, const char *src, size_t dstsize)
{
	size_t len = strlen(src);

	if (dstsize > 0) {
		size_t copy = len < dstsize - 1 ? len : dstsize - 1;
		memcpy(dst, src, copy);
		dst[copy] = '\0';
	}
	return len;
}
#undef strlcpy
#define strlcpy test_strlcpy

static int
sysctl_io_string(struct sysctl_req *req, char *buf, size_t size, int trunc __unused, int *changed)
{
	if (req->oldptr != NULL) {
		size_t len = strlen(buf) + 1;
		if (len > req->oldlen) {
			len = req->oldlen;
		}
		if (len > 0) {
			memcpy(req->oldptr, buf, len);
			((char *)req->oldptr)[len - 1] = '\0';
		}
		req->oldidx = len;
	}
	if (req->newptr != NULL) {
		size_t n = req->newlen < size - 1 ? req->newlen : size - 1;
		memcpy(buf, req->newptr, n);
		buf[n] = '\0';
		if (changed != NULL) {
			*changed = 1;
		}
	}
	return 0;
}

static int
sysctl_handle_string(struct sysctl_oid *oidp __unused, void *arg1, int arg2, struct sysctl_req *req)
{
	return sysctl_io_string(req, (char *)arg1, (size_t)arg2, 0, NULL);
}

/* Mock board features and /chosen/unique-chip-id DT property */
static uint32_t mock_board_features;
static bool mock_has_ecid;
static uint64_t mock_ecid;

bool
hakios_board_has(uint32_t feature)
{
	return (mock_board_features & feature) == feature;
}

static int
test_dt_get_property(const DTEntry entry, const char *name, void const **value, unsigned int *size)
{
	if (strcmp(name, "unique-chip-id") == 0) {
		if (!mock_has_ecid) {
			return kError;
		}
		*value = &mock_ecid;
		*size = (unsigned int)sizeof(mock_ecid);
		return kSuccess;
	}
	return SecureDTGetProperty(entry, name, value, size);
}
#define SecureDTGetProperty test_dt_get_property

/* Mock QcomXnuUsbDebug + RedwoodUSBMux backend */
static unsigned mock_init_calls;
static unsigned mock_stop_calls;
static unsigned mock_mode_begin_calls;
static unsigned mock_mode_finish_calls;
static uint32_t mock_current_mode = QCOM_USB_MODE_DEBUG;
static unsigned mock_redwood_start_calls;
static unsigned mock_redwood_notify_calls;
static int mock_redwood_notified;
static volatile unsigned mock_poll_calls;
static int mock_init_return = 1;
static struct qcom_usb_debug_status mock_status;
static struct qcom_usb_mux_stats mock_mux_stats;
static char mock_serial[64];

int
qcom_usb_debug_init(void)
{
	mock_init_calls++;
	return mock_init_return;
}

int
qcom_usb_debug_stop(void)
{
	mock_stop_calls++;
	return 1;
}

void
qcom_usb_debug_poll(void)
{
	__atomic_fetch_add(&mock_poll_calls, 1u, __ATOMIC_RELEASE);
}

int
qcom_usb_debug_poll_active(void)
{
	return 0;
}

void
qcom_usb_debug_get_status(struct qcom_usb_debug_status *out)
{
	if (out != NULL) {
		*out = mock_status;
	}
}

void
qcom_usb_mux_set_callbacks(void (*on_io)(void) __unused, void (*on_wake)(void) __unused)
{
}

int
qcom_usb_mux_active(void)
{
	return (int)mock_mux_stats.active;
}

size_t
qcom_usb_mux_rx_pending(void)
{
	return 0;
}

size_t
qcom_usb_mux_tx_pending(void)
{
	return 0;
}

size_t
qcom_usb_mux_read(void *dst __unused, size_t max_len __unused)
{
	return 0;
}

size_t
qcom_usb_mux_write(const void *src __unused, size_t len __unused)
{
	return 0;
}

uint32_t
qcom_usb_mux_max_packet(void)
{
	return 512;
}

void
qcom_usb_mux_request_zlp(void)
{
}

void
qcom_usb_mux_get_stats(struct qcom_usb_mux_stats *out)
{
	if (out != NULL) {
		*out = mock_mux_stats;
	}
}

uint32_t
qcom_usb_get_mode(void)
{
	return mock_current_mode;
}

int
qcom_usb_mode_switch_begin(void)
{
	mock_mode_begin_calls++;
	return 1;
}

int
qcom_usb_mode_switch_finish(uint32_t mode)
{
	mock_mode_finish_calls++;
	mock_current_mode = mode;
	mock_mux_stats.mode = mode;
	mock_mux_stats.apple_mode = (mode == QCOM_USB_MODE_APPLE) ? 1u : 0u;
	return 1;
}

int
qcom_usb_set_apple_serial(const char *serial)
{
	size_t len = 0;

	if (serial == NULL) {
		return -1;
	}
	while (len < 44u && serial[len] != '\0') {
		unsigned char c = (unsigned char)serial[len];
		if (c < 32u || c > 126u) {
			return -1;
		}
		len++;
	}
	if (len == 0u || serial[len] != '\0') {
		return -1;
	}
	test_strlcpy(mock_serial, serial, sizeof(mock_serial));
	return 0;
}

void
RedwoodUSBMuxStart(void)
{
	mock_redwood_start_calls++;
}

void
RedwoodUSBMuxNotifyHost(bool connected)
{
	mock_redwood_notify_calls++;
	mock_redwood_notified = connected ? 1 : 0;
}

int
RedwoodUSBMuxIsHostNotified(void)
{
	return mock_redwood_notified;
}

#include "board/hakios_usbmux.c"

static int failures;
#define CHECK(cond, ...) do { \
	if (!(cond)) { \
		failures++; \
		fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
		fprintf(stderr, __VA_ARGS__); \
		fprintf(stderr, "\n"); \
	} \
} while (0)

static int
try_write_serial(const char *text)
{
	struct sysctl_req req = {
		.newptr = text,
		.newlen = strlen(text),
		.oldptr = NULL,
		.oldlen = 0,
		.oldidx = 0,
	};
	return sysctl_usb_serial(NULL, NULL, 0, &req);
}

static void
default_off_refuses_eperm(void)
{
	mock_board_features = HAKIOS_HAS_USB_SM8850;
	mock_has_ecid = true;
	mock_ecid = 0x0001A2B3C4D5E6F7ULL;
	boot_args = "wifi=1 charge_limit=90";

	hakios_usbmux_init();

	CHECK(mock_init_calls == 0, "default OFF must not touch DWC3 HW (init_calls=%u)", mock_init_calls);
	CHECK(mock_redwood_start_calls == 0, "default OFF must not start RedwoodUSBMux");
	CHECK(get("usb_apple") == 0, "kern.hakios.usb_apple must be 0 by default");
	CHECK(strcmp(get_string("usb_serial"), "000080300001A2B3C4D5E6F7") == 0,
	    "OP15 DT serial mismatch: %s", get_string("usb_serial"));

	CHECK(try_as_root("usb_enable", 2) == EPERM, "usb_enable=2 must return EPERM without usb_apple=1");
	CHECK(try_as_root("usb_enable", 1) == EPERM, "usb_enable=1 must return EPERM without usb_apple=1");
	CHECK(try_as_root("usb_mode", 1) == EPERM, "usb_mode=1 must return EPERM without usb_apple=1");
	CHECK(try_write_serial("00008030DEADBEEF00000001") == EPERM, "usb_serial write must return EPERM without usb_apple=1");
	CHECK(mock_init_calls == 0, "failed EPERM writes must never touch HW");

	hakios_usbmux_quiesce();
	CHECK(mock_stop_calls == 0, "quiesce must be a no-op when driver never started");
}

static void
non_sm8850_board_refused(void)
{
	mock_board_features = 0;
	boot_args = "usb_apple=1";

	hakios_usbmux_init();

	CHECK(mock_init_calls == 0, "non-SM8850 board must never call qcom_usb_debug_init");
	CHECK(get("usb_apple") == 0, "kern.hakios.usb_apple must stay 0 without HAKIOS_HAS_USB_SM8850");
	CHECK(try_as_root("usb_enable", 2) == EPERM, "usb_enable must return EPERM on non-SM8850 board");
}

static void
opt_in_usb_apple_starts_and_quiesces(void)
{
	mock_board_features = HAKIOS_HAS_USB_SM8850;
	mock_has_ecid = true;
	mock_ecid = 0x0001A2B3C4D5E6F7ULL;
	mock_init_return = 1;
	mock_mux_stats.active = 1;
	boot_args = "wifi=1 usb_apple=1 charge_limit=90";

	hakios_usbmux_init();

	CHECK(get("usb_apple") == 1, "kern.hakios.usb_apple must be 1 when usb_apple=1");
	CHECK(mock_init_calls == 1, "qcom_usb_debug_init must run once (got %u)", mock_init_calls);
	CHECK(mock_redwood_start_calls == 1, "RedwoodUSBMuxStart must run once");
	CHECK(strcmp(mock_serial, "000080300001A2B3C4D5E6F7") == 0,
	    "expected OP15 dynamic serial, got '%s'", mock_serial);
	CHECK(mock_mode_begin_calls == 1 && mock_mode_finish_calls == 1 && mock_current_mode == QCOM_USB_MODE_APPLE,
	    "expected Apple Mode 1 switch (begin=%u finish=%u mode=%u)",
	    mock_mode_begin_calls, mock_mode_finish_calls, mock_current_mode);
	CHECK(strstr(get_string("usb_stats"), "opt_in=1 started=1") != NULL,
	    "unexpected usb_stats: %s", get_string("usb_stats"));

	/* Serial >44 chars must be rejected by hardware contract without clobbering stored serial */
	CHECK(try_write_serial("012345678901234567890123456789012345678901234") == EINVAL,
	    "serial >44 chars must return EINVAL");
	CHECK(strcmp(get_string("usb_serial"), "000080300001A2B3C4D5E6F7") == 0,
	    "rejected serial write must not mutate usbmux_serial (got '%s')", get_string("usb_serial"));

	/* Wait for worker thread to poll at least once, then quiesce cleanly */
	for (int i = 0; i < 100 && __atomic_load_n(&mock_poll_calls, __ATOMIC_ACQUIRE) == 0; i++) {
		usleep(1000);
	}
	CHECK(__atomic_load_n(&mock_poll_calls, __ATOMIC_ACQUIRE) >= 1, "worker thread did not poll");

	hakios_usbmux_quiesce();
	CHECK(__atomic_load_n(&usbmux_worker_running, __ATOMIC_ACQUIRE) == 0u,
	    "quiesce must join worker thread before returning");
	CHECK(mock_stop_calls == 1, "first quiesce must call qcom_usb_debug_stop once");
	hakios_usbmux_quiesce();
	CHECK(mock_stop_calls == 1, "second quiesce must be a no-op");
}

static void
qualify_refusal_returns_enotsup(void)
{
	mock_board_features = HAKIOS_HAS_USB_SM8850;
	mock_init_return = 0;
	memset(&mock_status, 0, sizeof(mock_status));
	mock_status.phase = QCOM_USB_DEBUG_REFUSED;
	mock_status.error = QCOM_USB_DEBUG_DMA_REFUSED;
	boot_args = "usb_apple=1";

	hakios_usbmux_init();
	CHECK(mock_init_calls == 1, "init should attempt qualification once");
	CHECK(get("usb_apple") == 1, "boot gate should record opt-in");
	CHECK(strstr(get_string("usb_stats"), "opt_in=1 started=0") != NULL,
	    "refused qualification must leave started=0: %s", get_string("usb_stats"));

	/* Runtime retry via sysctl must cleanly report ENOTSUP */
	CHECK(try_as_root("usb_enable", 2) == ENOTSUP,
	    "refused qualification must return ENOTSUP (got %d)", try_as_root("usb_enable", 2));
	CHECK(mock_stop_calls == 0, "refused init must not call stop");
}

static const struct {
	const char *name;
	void (*fn)(void);
} scenarios[] = {
	{ "default_off_refuses_eperm", default_off_refuses_eperm },
	{ "non_sm8850_board_refused", non_sm8850_board_refused },
	{ "opt_in_usb_apple_starts_and_quiesces", opt_in_usb_apple_starts_and_quiesces },
	{ "qualify_refusal_returns_enotsup", qualify_refusal_returns_enotsup },
};

int
main(int argc, char **argv)
{
	if (argc < 2) {
		for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			puts(scenarios[i].name);
		}
		return 0;
	}
	for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].fn();
			if (failures == 0) {
				printf("  %s: ok\n", scenarios[i].name);
			}
			return failures != 0;
		}
	}
	fprintf(stderr, "unknown scenario: %s\n", argv[1]);
	return 2;
}
