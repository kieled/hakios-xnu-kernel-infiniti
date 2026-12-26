/*
 * inject_bt.m (libhakios-bt.dylib): "NO CONTROLLER" XPC deadlock stub for bluetoothd.
 *
 * Adapted from melvincarroz/ios-hyper (components/bluetooth/inject_bt.m, section 3 only).
 * NOTE: Deliberately omits ios-hyper's 115200-baud mono SBC bitpool=8 hack, DisableAAC overrides,
 * and 24A437-specific H4 binary offsets; our WCN7861 UART runs at 3.2 Mbps with H4BC (transport-encoding=3).
 *
 * When bluetoothd starts before WCN7861 firmware download completes (or on bt=0 boots, or after >5
 * controller crashes within 3 minutes), holding bluetoothd's MachServices and returning kCBMsgArgResult=1
 * prevents Settings, SpringBoard, and CoreBluetooth clients from deadlocking on synchronous XPC.
 * Once IORegistry publishes service "bluetooth", the stub exits with status 1 so launchd (KeepAlive:
 * SuccessfulExit=false) immediately respawns real bluetoothd against the live controller.
 */
#import <CoreFoundation/CoreFoundation.h>
#import <Foundation/Foundation.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach/mach.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

/* Minimal libxpc declarations (iPhoneOS 16.5 SDK omits <xpc/xpc.h>). */
typedef void *bt_xpc_t;
extern const struct _xpc_type_s _xpc_type_dictionary, _xpc_type_connection;
extern const struct _xpc_type_s *xpc_get_type(bt_xpc_t object);
extern bt_xpc_t xpc_dictionary_create_reply(bt_xpc_t original);
extern bt_xpc_t xpc_dictionary_get_remote_connection(bt_xpc_t dictionary);
extern void xpc_dictionary_set_uint64(bt_xpc_t dictionary, const char *key, uint64_t value);
extern void xpc_connection_send_message(bt_xpc_t connection, bt_xpc_t message);
extern void xpc_connection_set_event_handler(bt_xpc_t connection, void (^handler)(bt_xpc_t object));
extern void xpc_connection_resume(bt_xpc_t connection);
extern bt_xpc_t xpc_retain(bt_xpc_t object);
extern void xpc_release(bt_xpc_t object);
extern bt_xpc_t bt_mach_service(const char *name, dispatch_queue_t queue, uint64_t flags)
    __asm__("_xpc_connection_create_mach_service");

#define BT_LISTENER     (1ULL << 0)     /* XPC_CONNECTION_MACH_SERVICE_LISTENER */
#define BT_ANSWER_MS    20

/* com.apple.bluetoothd's MachServices verified against Darwin 27.2 (24B119) LaunchDaemons plist. */
static const char *const bt_services[] = {
	"com.apple.server.bluetooth",
	"com.apple.server.bluetooth.le.att.xpc",
	"com.apple.server.bluetooth.le.pipe.xpc",
	"com.apple.server.bluetooth.classic.xpc",
	"com.apple.server.bluetooth.general.xpc",
	"com.apple.server.bluetooth.bbprovider.xpc",
	"com.apple.bluetooth.xpc",
	"com.apple.bluetooth.cloudkit.xpc",
	"com.apple.BTAudioHALPlugin.xpc",
	"com.apple.wirelessproxd",
	"com.apple.ExposureNotification",
	"com.apple.ULLAConcierge.xpc.diagnostics",
	"com.apple.bluetooth.BTPacketLogger",
	"com.apple.bluetooth.BTPacketLogger.ios",
	"com.apple.usernotifications.delegate.com.apple.ExposureNotification.UserNotification",
};

static void
say(const char *format, ...)
{
	char line[300];
	int n = snprintf(line, sizeof(line), "hakios-bt[%d]: ", getpid()), fd;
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

/* True once the kernel has published IORegistry service "bluetooth" (board_bt_publish). */
static bool
controller_there(void)
{
	static CFMutableDictionaryRef (*named)(const char *);
	static mach_port_t (*matching)(mach_port_t, CFDictionaryRef);
	mach_port_t service;

	if (matching == NULL) {
		named = (CFMutableDictionaryRef (*)(const char *))dlsym(RTLD_DEFAULT, "IOServiceNameMatching");
		matching = (mach_port_t (*)(mach_port_t, CFDictionaryRef))dlsym(RTLD_DEFAULT, "IOServiceGetMatchingService");
	}
	if (named == NULL || matching == NULL) {
		return true;
	}
	service = matching(MACH_PORT_NULL, named("bluetooth"));
	if (service == MACH_PORT_NULL) {
		return false;
	}
	mach_port_deallocate(mach_task_self(), service);
	return true;
}

static void
answer_without_controller(bt_xpc_t message, dispatch_queue_t queue)
{
	bt_xpc_t peer = xpc_dictionary_get_remote_connection(message), reply;

	if (peer == NULL || (reply = xpc_dictionary_create_reply(message)) == NULL) {
		return;
	}
	xpc_dictionary_set_uint64(reply, "kCBMsgArgResult", 1);
	xpc_retain(peer);
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, BT_ANSWER_MS * (int64_t)NSEC_PER_MSEC), queue, ^{
		xpc_connection_send_message(peer, reply);
		xpc_release(reply);
		xpc_release(peer);
	});
}

/* Crash-loop guard: more than 5 bluetoothd starts with a live controller within 3 minutes -> cool down. */
static bool
too_many_starts(void)
{
	CFStringRef domain = CFSTR("com.apple.MobileBluetooth.debug"), key = CFSTR("HakiosStarts");
	char boot[64] = "";
	size_t size = sizeof(boot);
	NSNumber *now = @(clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) / NSEC_PER_SEC);
	NSMutableArray *times = [NSMutableArray array];
	NSDictionary *kept;

	if (sysctlbyname("kern.bootsessionuuid", boot, &size, NULL, 0) != 0 || boot[0] == 0) {
		return false;
	}
	boot[sizeof(boot) - 1] = 0;
	NSString *boot_id = [NSString stringWithUTF8String:boot];
	if (boot_id == nil) {
		return false;
	}
	kept = CFBridgingRelease(CFPreferencesCopyAppValue(key, domain));
	if ([kept isKindOfClass:[NSDictionary class]] && [kept[@"boot"] isEqual:boot_id] &&
	    [kept[@"at"] isKindOfClass:[NSArray class]]) {
		for (NSNumber *then in kept[@"at"]) {
			if ([then isKindOfClass:[NSNumber class]] &&
			    now.unsignedLongLongValue < then.unsignedLongLongValue + 180) {
				[times addObject:then];
			}
		}
	}
	[times addObject:now];
	CFPreferencesSetAppValue(key, (__bridge CFPropertyListRef)@{ @"boot": boot_id, @"at": times }, domain);
	(void)CFPreferencesAppSynchronize(domain);
	say("start %u with a controller within three minutes", (unsigned)times.count);
	return times.count > 5;
}

static void
without_controller(void)
{
	dispatch_queue_t queue;
	bool failing = false;

	if (controller_there() && !(failing = too_many_starts())) {
		return;
	}
	queue = dispatch_queue_create("hakios-bt.none", DISPATCH_QUEUE_SERIAL);
	for (unsigned i = 0; i < sizeof(bt_services) / sizeof(bt_services[0]); i++) {
		bt_xpc_t listener = bt_mach_service(bt_services[i], queue, BT_LISTENER);

		if (listener == NULL) {
			continue;
		}
		xpc_connection_set_event_handler(listener, ^(bt_xpc_t peer) {
			if (xpc_get_type(peer) != &_xpc_type_connection) {
				return;
			}
			xpc_connection_set_event_handler(peer, ^(bt_xpc_t message) {
				if (xpc_get_type(message) == &_xpc_type_dictionary) {
					answer_without_controller(message, queue);
				}
			});
			xpc_connection_resume(peer);
		});
		xpc_connection_resume(listener);
	}
	if (failing) {
		say("bluetoothd failed with a controller >5 times in 3 min: holding %u Mach services for 10 min",
		    (unsigned)(sizeof(bt_services) / sizeof(bt_services[0])));
		sleep(600);
	} else {
		say("no controller (no service \"bluetooth\"): holding %u Mach services until controller publishes",
		    (unsigned)(sizeof(bt_services) / sizeof(bt_services[0])));
		while (!controller_there()) {
			sleep(2);
		}
	}
	say("controller published: exiting stub so launchd respawns real bluetoothd");
	_exit(1);
}

static uint32_t
line_speed(void)
{
	uint32_t baud = 0;
	size_t size = sizeof(baud);

	if (sysctlbyname("kern.hakios.bt_baud", &baud, &size, NULL, 0) != 0 || size != sizeof(baud)) {
		return 0;
	}
	return baud;
}

/* On a fast UART line (>115200 baud, e.g. WCN7861 at 3.2 or 8 Mbps), stock stereo A2DP (AAC-LC / SBC)
 * has >10x headroom: strip only known low-baud/mono/AAC-disabling override keys from com.apple.MobileBluetooth.debug
 * A2DP preferences, preserving any unrelated user/vendor A2DP debug keys. */
static void
settings_fast(void)
{
	CFStringRef domain = CFSTR("com.apple.MobileBluetooth.debug");
	CFStringRef key = CFSTR("A2DP");
	id old = CFBridgingRelease(CFPreferencesCopyAppValue(key, domain));

	if (old == nil) {
		say("fast-baud stereo active: no stale A2DP overrides");
		return;
	}
	if (![old isKindOfClass:[NSDictionary class]]) {
		say("fast-baud stereo active: leaving non-dictionary A2DP preference untouched");
		return;
	}
	NSMutableDictionary *copy = [(NSDictionary *)old mutableCopy];
	static NSString *const stale_keys[] = {
		@"DisableAAC",
		@"Bitpool",
		@"MaxBitpool",
		@"ChannelMode",
		@"Mono",
	};
	BOOL changed = NO;
	for (unsigned i = 0; i < sizeof(stale_keys) / sizeof(stale_keys[0]); i++) {
		if (copy[stale_keys[i]] != nil) {
			[copy removeObjectForKey:stale_keys[i]];
			changed = YES;
		}
	}
	if ([copy[@"EnableAAC"] isKindOfClass:[NSNumber class]] && [copy[@"EnableAAC"] intValue] == 0) {
		[copy removeObjectForKey:@"EnableAAC"];
		changed = YES;
	}
	if (!changed) {
		say("fast-baud stereo active: A2DP dictionary has no low-baud overrides; preserved");
		return;
	}
	CFPreferencesSetAppValue(key, copy.count > 0 ? (__bridge CFPropertyListRef)copy : NULL, domain);
	bool ok = CFPreferencesAppSynchronize(domain);
	say("fast-baud stereo active: cleared stale low-baud A2DP overrides (%s, %lu keys kept)",
	    ok ? "done" : "sync failed", (unsigned long)copy.count);
}

__attribute__((constructor))
static void
hakios_inject_bt_init(void)
{
	if (strcmp(getprogname(), "bluetoothd") != 0) {
		return;
	}
	@autoreleasepool {
		without_controller();
		uint32_t baud = line_speed();
		say("the controller's line: %u baud", baud);
		if (baud > 115200u) {
			settings_fast();
		}
	}
}
