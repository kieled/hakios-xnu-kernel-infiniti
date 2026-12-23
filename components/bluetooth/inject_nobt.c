/*
 * libhakios-nobt.dylib: CoreBluetooth synchronous XPC guard when booting without Bluetooth (bt=0).
 *
 * Adapted from lopro104/hakios_kernel_google_sunfish (components/bluetooth/inject_nobt.c).
 *
 * When booting without a Bluetooth controller (bt=0), bluetoothd exits immediately ("No bluetooth on
 * this device") and synchronous CoreBluetooth XPC requests (-[CBXpcConnection sendSyncMsg:args:]) can
 * block chronod (and SpringBoard waiting on chronod's widget descriptors) or Preferences until watchdog
 * kill (0x8badf00d).
 *
 * Clean no-op when bt=2 has published IORegistry service "bluetooth": once the service is present, all
 * synchronous CoreBluetooth requests pass straight through to the original implementation untouched.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static void
say(const char *format, ...)
{
	char line[300];
	int n, fd;
	va_list ap;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n <= 0) {
		return;
	}
	if (n > (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 1;
	}
	fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
	if (fd >= 0) {
		(void)write(fd, line, (size_t)n);
		close(fd);
	}
}

typedef id (*send_sync_fn)(id, SEL, unsigned short, id);
static send_sync_fn original_send_sync;

/* True when the kernel has published IORegistry service "bluetooth" (bt=2 ready). */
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

static id
send_sync(id self, SEL sel, unsigned short message, id args)
{
	static int told;
	static bool published;
	send_sync_fn orig = __atomic_load_n(&original_send_sync, __ATOMIC_ACQUIRE);

	if (orig != NULL) {
		if (__atomic_load_n(&published, __ATOMIC_RELAXED)) {
			return orig(self, sel, message, args);
		}
		if (controller_there()) {
			__atomic_store_n(&published, true, __ATOMIC_RELAXED);
			return orig(self, sel, message, args);
		}
	}
	if (__atomic_fetch_add(&told, 1, __ATOMIC_RELAXED) < 4) {
		say("nobt[%s]: CoreBluetooth sendSyncMsg:%u answered nil (no bluetooth controller published)\n",
		    getprogname(), (unsigned)message);
	}
	return nil;
}

__attribute__((constructor))
static void
nobt_init(void)
{
	Class connection;
	Method method;
	const char *types;

	/* Fast clean no-op if bt=2 already published "bluetooth" before this process started. */
	if (controller_there()) {
		return;
	}
	(void)dlopen("/System/Library/Frameworks/CoreBluetooth.framework/CoreBluetooth", RTLD_NOW);
	connection = objc_getClass("CBXpcConnection");
	method = connection != Nil ? class_getInstanceMethod(connection, sel_registerName("sendSyncMsg:args:")) : NULL;
	types = method != NULL ? method_getTypeEncoding(method) : NULL;
	if (types == NULL || types[0] != '@') {
		say("nobt[%s]: %s: CoreBluetooth left untouched\n", getprogname(),
		    connection == Nil ? "no CBXpcConnection" :
		    method == NULL ? "CBXpcConnection has no sendSyncMsg:args:" :
		    "sendSyncMsg:args: does not return an object");
		return;
	}
	IMP orig = method_getImplementation(method);
	if (orig == NULL || orig == (IMP)send_sync) {
		return;
	}
	__atomic_store_n(&original_send_sync, (send_sync_fn)orig, __ATOMIC_RELEASE);
	method_setImplementation(method, (IMP)send_sync);
	say("nobt[%s]: CoreBluetooth sendSyncMsg:args: (%s) guarded until \"bluetooth\" publishes\n",
	    getprogname(), types);
}
