/*
 * Control Center Bluetooth button state reconciliation for SpringBoard (libhakios-sb.dylib).
 *
 * Adapted from melvincarroz/ios-hyper (components/bluetooth/sb_bluetooth.c) and verified against
 * Darwin 27.2 (24B119) dyld_shared_cache via tools_local/dyld_re.py:
 *   - ControlCenterUI.framework: CCUIBluetoothModuleViewController
 *       ivar: _bluetoothManager (+0x408)
 *       methods: -_currentState, -_stateWithOverridesApplied:, -buttonViewForCollapsedConnectivityModule
 *   - BluetoothManager.framework: BluetoothManager
 *       methods: +sharedInstance, -available, -bluetoothState, -powerState, -denylistEnabled,
 *                -setDenylistEnabled:, -_attach, -_cleanup:, -_updateBluetoothState
 *
 * Three failure modes can leave Control Center's Bluetooth tile grey while Settings shows Bluetooth On:
 *   1. SpringBoard's BluetoothManager attaches before WCN7861 firmware download completes (when bluetoothd's
 *      services are held by the no-controller XPC stub); once IOKit publishes "bluetooth", we re-attach it.
 *   2. Sticky "off until tomorrow" (denylistEnabled) persisted across reboots is cleared once during boot.
 *   3. If CCUIBluetoothModuleViewController initialized while BluetoothManager was nil, we inject sharedInstance.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <dispatch/dispatch.h>
#include <fcntl.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define SBT_EVERY_S     5
#define SBT_LOOKS       60              /* five minutes */
#define SBT_STATE_ON    3
#define SBT_START_S     600             /* clear sticky denylist only within 10 min of boot */

static void
sbt_say(const char *format, ...)
{
	char line[300];
	int n = snprintf(line, sizeof(line), "sb-bluetooth: "), fd;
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
	fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
	if (fd >= 0) {
		(void)write(fd, line, (size_t)n);
		close(fd);
	}
}

/* True once the kernel publishes IORegistry service "bluetooth" (bt=2 firmware download complete). */
static bool
sbt_controller(void)
{
	io_service_t service = IOServiceGetMatchingService(MACH_PORT_NULL, IOServiceNameMatching("bluetooth"));

	if (service == IO_OBJECT_NULL) {
		return false;
	}
	IOObjectRelease(service);
	return true;
}

static int
sbt_int(id object, const char *name)
{
	return ((int (*)(id, SEL))objc_msgSend)(object, sel_registerName(name));
}

static bool
sbt_bool(id object, const char *name)
{
	return ((BOOL (*)(id, SEL))objc_msgSend)(object, sel_registerName(name)) != NO;
}

/*
 * Supply CCUIBluetoothModuleViewController._bluetoothManager if it was nil at SpringBoard startup.
 */
static int (*button_state_was)(id, SEL);

static int
button_state(id button, SEL name)
{
	static int told, last = -1;
	Ivar place = class_getInstanceVariable(object_getClass(button), "_bluetoothManager");
	id manager = place != NULL ? object_getIvar(button, place) : nil;
	bool had = manager != nil;
	int state;

	if (place != NULL && !had) {
		Class bm_cls = objc_getClass("BluetoothManager");

		if (bm_cls != Nil) {
			manager = ((id (*)(id, SEL))objc_msgSend)((id)bm_cls, sel_registerName("sharedInstance"));
			if (manager != nil) {
				object_setIvarWithStrongDefault(button, place, manager);
			}
		}
	}
	state = button_state_was(button, name);
	if ((state != last || !had) && told++ < 20) {
		last = state;
		sbt_say("the button: %s, state %d, shown as %d",
		    had ? "has its manager" : manager != nil ? "had no manager, given one" : "no manager to be had",
		    state,
		    ((int (*)(id, SEL, int))objc_msgSend)(button, sel_registerName("_stateWithOverridesApplied:"), state));
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 2 * (int64_t)NSEC_PER_SEC), dispatch_get_main_queue(), ^{
			id round = ((id (*)(id, SEL))objc_msgSend)(button,
			    sel_registerName("buttonViewForCollapsedConnectivityModule"));

			sbt_say("the button: drawn %p, selected %d, enabled %d", round,
			    round != nil && sbt_bool(round, "isSelected"),
			    round != nil && sbt_bool(round, "isEnabled"));
		});
	}
	return state;
}

static bool
sbt_take_button(void)
{
	Class cls = objc_getClass("CCUIBluetoothModuleViewController");
	Method method = cls != Nil ? class_getInstanceMethod(cls, sel_registerName("_currentState")) : NULL;

	if (button_state_was != NULL) {
		return true;
	}
	if (method == NULL || class_getInstanceVariable(cls, "_bluetoothManager") == NULL ||
	    class_getInstanceMethod(cls, sel_registerName("_stateWithOverridesApplied:")) == NULL ||
	    class_getInstanceMethod(cls, sel_registerName("buttonViewForCollapsedConnectivityModule")) == NULL) {
		return false;
	}
	button_state_was = (int (*)(id, SEL))method_getImplementation(method);
	(void)method_setImplementation(method, (IMP)button_state);
	sbt_say("Control Center's button looked after");
	return true;
}

/* Returns true once BluetoothManager is healthy (or incompatible), ending the periodic timer. */
static bool
sbt_look(void)
{
	static const char *const needed[] = {
		"available", "bluetoothState", "powerState", "denylistEnabled", "setDenylistEnabled:",
		"_attach", "_cleanup:", "_updateBluetoothState",
	};
	static int last_state = -1, last_available = -1, unavailable;
	static bool ended;
	Class cls = objc_getClass("BluetoothManager");
	id manager;
	int state, available;

	if (cls == Nil || !sbt_controller()) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(needed) / sizeof(needed[0]); i++) {
		if (class_getInstanceMethod(cls, sel_registerName(needed[i])) == NULL) {
			sbt_say("BluetoothManager has no -%s: left alone", needed[i]);
			return true;
		}
	}
	manager = ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("sharedInstance"));
	if (manager == nil) {
		return false;
	}
	available = sbt_bool(manager, "available");
	state = sbt_int(manager, "bluetoothState");
	if (state != last_state || available != last_available) {
		sbt_say("available %d, state %d", available, state);
		last_state = state;
		last_available = available;
	}
	if (!available) {
		if (++unavailable % 3 == 0) {
			((void (*)(id, SEL, BOOL))objc_msgSend)(manager, sel_registerName("_cleanup:"), YES);
			sbt_say("not connected to bluetoothd: connected again (%d)", sbt_bool(manager, "_attach"));
		}
		return false;
	}
	if (state == SBT_STATE_ON) {
		return true;
	}
	if (sbt_int(manager, "powerState") != 1) {
		return false;
	}
	if (sbt_bool(manager, "denylistEnabled")) {
		if (ended || clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) / NSEC_PER_SEC > SBT_START_S) {
			return true;
		}
		ended = true;
		sbt_say("\"until tomorrow\" from before this start: ended");
		((void (*)(id, SEL, BOOL))objc_msgSend)(manager, sel_registerName("setDenylistEnabled:"), NO);
		return false;
	}
	sbt_say("powered, but state %d: looked at again", state);
	((void (*)(id, SEL))objc_msgSend)(manager, sel_registerName("_updateBluetoothState"));
	return false;
}

__attribute__((constructor))
static void
hakios_sb_bluetooth_init(void)
{
	static dispatch_source_t timer;
	static int looks;

	if (strcmp(getprogname(), "SpringBoard") != 0) {
		return;
	}
	timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
	dispatch_source_set_timer(timer, dispatch_time(DISPATCH_TIME_NOW, 15 * (int64_t)NSEC_PER_SEC),
	    SBT_EVERY_S * (uint64_t)NSEC_PER_SEC, NSEC_PER_SEC);
	dispatch_source_set_event_handler(timer, ^{
		bool taken = sbt_take_button();
		bool good = sbt_look();

		if ((taken && good) || ++looks >= SBT_LOOKS) {
			sbt_say("done after %d looks", looks);
			dispatch_source_cancel(timer);
		}
	});
	dispatch_resume(timer);
}
