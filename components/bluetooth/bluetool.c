/*
 * bluetool: standalone BlueTool XPC stand-in and bluetoothd kicker (com.hakios.btkick: "bluetool kick").
 *
 * Adapted from melvincarroz/ios-hyper (components/bluetooth/bluetool.c).
 *
 * Two modes:
 *   1. Default (no args): serves XPC Mach service com.apple.BlueTool and answers RunBuiltinScript
 *      ("boot" / "init" / "deepsleep") with result=0 because the kernel (drivers/board/bt_uart.c)
 *      already powered up and loaded WCN7861 Peri+BT firmware.
 *   2. "kick": waits until the kernel publishes IORegistry service "bluetooth" (bt=2 bring-up complete;
 *      exits immediately on bt=0 or failed bring-up via kern.hakios.bt_state), then sends an XPC poke
 *      to com.apple.server.bluetooth.general.xpc so launchd starts bluetoothd if it exited early.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <dispatch/dispatch.h>
#include <fcntl.h>
#include <mach/mach.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

/* Minimal libxpc declarations (iPhoneOS 16.5 SDK omits <xpc/xpc.h>). */
typedef void *xpc_object_t;
typedef void *xpc_connection_t;
typedef const struct _xpc_type_s *xpc_type_t;
typedef void (^xpc_handler_t)(xpc_object_t object);
extern const struct _xpc_type_s _xpc_type_dictionary, _xpc_type_connection;
#define XPC_TYPE_DICTIONARY     (&_xpc_type_dictionary)
#define XPC_TYPE_CONNECTION     (&_xpc_type_connection)
#define XPC_CONNECTION_MACH_SERVICE_LISTENER (1ULL << 0)
extern xpc_type_t xpc_get_type(xpc_object_t object);
extern const char *xpc_dictionary_get_string(xpc_object_t dictionary, const char *key);
extern xpc_object_t xpc_dictionary_get_value(xpc_object_t dictionary, const char *key);
extern xpc_object_t xpc_dictionary_create(const char *const *keys, const xpc_object_t *values, size_t count);
extern xpc_object_t xpc_dictionary_create_reply(xpc_object_t original);
extern xpc_connection_t xpc_dictionary_get_remote_connection(xpc_object_t dictionary);
extern void xpc_dictionary_set_int64(xpc_object_t dictionary, const char *key, int64_t value);
extern void xpc_dictionary_set_string(xpc_object_t dictionary, const char *key, const char *string);
extern void xpc_connection_send_message(xpc_connection_t connection, xpc_object_t message);
extern void xpc_connection_set_event_handler(xpc_connection_t connection, xpc_handler_t handler);
extern void xpc_connection_resume(xpc_connection_t connection);
extern void xpc_connection_cancel(xpc_connection_t connection);
extern void xpc_release(xpc_object_t object);
extern xpc_connection_t mach_service(const char *name, dispatch_queue_t queue, uint64_t flags)
    __asm__("_xpc_connection_create_mach_service");

static void
say(const char *format, ...)
{
	char line[300];
	int n = snprintf(line, sizeof(line), "bluetool[%d]: ", getpid()), fd;
	va_list ap;

	va_start(ap, format);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, format, ap);
	va_end(ap);
	if (n < 0) {
		return;
	}
	if (n > (int)sizeof(line) - 2) {
		n = (int)sizeof(line) - 2;
	}
	line[n++] = '\n';
	if ((fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK)) >= 0) {
		(void)write(fd, line, (size_t)n);
		close(fd);
	}
}

static void
answer(xpc_object_t message)
{
	const char *id = xpc_dictionary_get_string(message, "kMsgId");
	xpc_object_t args = xpc_dictionary_get_value(message, "kMsgArgs"), reply;
	const char *script = args != NULL && xpc_get_type(args) == XPC_TYPE_DICTIONARY ?
	    xpc_dictionary_get_string(args, "script") : NULL;
	xpc_connection_t peer = xpc_dictionary_get_remote_connection(message);

	say("%s, script %s: done (the kernel brought the controller up)",
	    id ? id : "(no id)", script ? script : "(none)");
	if (peer == NULL || (reply = xpc_dictionary_create_reply(message)) == NULL) {
		return;
	}
	xpc_dictionary_set_int64(reply, "result", 0);
	xpc_dictionary_set_int64(reply, "manufacturer", 15);
	xpc_dictionary_set_string(reply, "firmware", "Qualcomm, brought up by the kernel");
	xpc_dictionary_set_string(reply, "output", "");
	xpc_connection_send_message(peer, reply);
	xpc_release(reply);
}

static int
serve(void)
{
	xpc_connection_t listener = mach_service("com.apple.BlueTool", NULL, XPC_CONNECTION_MACH_SERVICE_LISTENER);

	if (listener == NULL) {
		say("no Mach service com.apple.BlueTool");
		return 1;
	}
	xpc_connection_set_event_handler(listener, ^(xpc_object_t peer) {
		if (xpc_get_type(peer) != XPC_TYPE_CONNECTION) {
			return;
		}
		xpc_connection_set_event_handler((xpc_connection_t)peer, ^(xpc_object_t message) {
			if (xpc_get_type(message) == XPC_TYPE_DICTIONARY) {
				answer(message);
			}
		});
		xpc_connection_resume((xpc_connection_t)peer);
	});
	xpc_connection_resume(listener);
	say("serving com.apple.BlueTool");
	dispatch_main();
}

static bool
controller_there(void)
{
	io_service_t service = IOServiceGetMatchingService(MACH_PORT_NULL, IOServiceNameMatching("bluetooth"));

	if (service == IO_OBJECT_NULL) {
		return false;
	}
	IOObjectRelease(service);
	return true;
}

static int
kernel_bt_state(void)
{
	int state = 0;
	size_t len = sizeof(state);

	if (sysctlbyname("kern.hakios.bt_state", &state, &len, NULL, 0) != 0) {
		return 0;
	}
	return state;
}

static int
kick(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments);
	unsigned waited = 0;

	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) != 0 || strstr(arguments, "bt=2") == NULL) {
		return 0;
	}
	while (!controller_there()) {
		int st = kernel_bt_state();

		if (st == -1 || st == 3) {
			say("kick: kernel bt_state=%d: leaving bluetoothd alone", st);
			return 0;
		}
		if (waited >= 180) {
			say("kick: no service \"bluetooth\" within 180 s: leaving bluetoothd alone");
			return 0;
		}
		sleep(1);
		waited++;
	}
	say("kick: controller published (after %u s): poking bluetoothd", waited);
	for (unsigned i = 0; i < 3; i++) {
		xpc_connection_t c = mach_service("com.apple.server.bluetooth.general.xpc", NULL, 0);
		xpc_object_t message = xpc_dictionary_create(NULL, NULL, 0);

		if (c != NULL && message != NULL) {
			xpc_connection_set_event_handler(c, ^(xpc_object_t event) { (void)event; });
			xpc_connection_resume(c);
			xpc_connection_send_message(c, message);
		}
		if (message != NULL) {
			xpc_release(message);
		}
		sleep(15);
		if (c != NULL) {
			xpc_connection_cancel(c);
			xpc_release(c);
		}
	}
	return 0;
}

int
main(int argc, char **argv)
{
	return argc > 1 && strcmp(argv[1], "kick") == 0 ? kick() : serve();
}
