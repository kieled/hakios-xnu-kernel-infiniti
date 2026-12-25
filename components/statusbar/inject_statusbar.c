/*
 * Shift the status bar's leading region by the signed points the board's file gives
 * (screen { } statusbar_leading_shift; nothing is done on a board that gives 0):
 *   > 0: move the leading clock right, past a top-left hole-punch camera.
 *   < 0: move the leading clock outward (left) for symmetric bezel padding on wide/centered-punch panels,
 *        while keeping trailingCenteringEdgeInset unshifted so the right ear (Wi-Fi + battery) stays put.
 * Darwin 27's live status bar uses STUIStatusBarVisualProvider (SystemStatusUI.framework, which UIKitCore
 * soft-links lazily in apps via SystemStatusUILibrary), not UIKit's retained _UIStatusBarVisualProvider
 * classes. Both use +leadingCenteringOffset and -trailingCenteringEdgeInset.
 * Keep native layout and apply the offset once across superclass calls.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "user_boards.h"      /* generated from arch/arm64/boot/dts/NAME/board.dts by tools/boards.py gen */

static const char *const providers[] = {
	"_UIStatusBarVisualProvider_Split", "_UIStatusBarVisualProvider_Split828", "_UIStatusBarVisualProvider_Split1080",
	"_UIStatusBarVisualProvider_Split1080_Wide", "_UIStatusBarVisualProvider_Split1125",
	"_UIStatusBarVisualProvider_Split1170", "_UIStatusBarVisualProvider_Split1170_Wide",
	"_UIStatusBarVisualProvider_Split1242", "_UIStatusBarVisualProvider_Split1284",
	"_UIStatusBarVisualProvider_Split1284_Wide", "_UIStatusBarVisualProvider_FixedSplit",
	"_UIStatusBarVisualProvider_CustomSplit",
	"STUIStatusBarVisualProvider_FixedSplit", "STUIStatusBarVisualProvider_Split1125",
	"STUIStatusBarVisualProvider_Split1080", "STUIStatusBarVisualProvider_Split1080_Wide",
	"STUIStatusBarVisualProvider_Split1170", "STUIStatusBarVisualProvider_Split1170_Wide",
	"STUIStatusBarVisualProvider_Split1242", "STUIStatusBarVisualProvider_Split828",
	"STUIStatusBarVisualProvider_Split1284", "STUIStatusBarVisualProvider_Split1284_Wide",
};

#define N_PROVIDERS (sizeof(providers) / sizeof(providers[0]))

static __thread int depth;      /* > 0 inside a hooked metric or preserved trailing call: do not apply shift */
static double g_shift;
static uint8_t hooked_leading[N_PROVIDERS];
static uint8_t hooked_trailing[N_PROVIDERS];
static pthread_mutex_t hook_lock = PTHREAD_MUTEX_INITIALIZER;

/* The signed points this board's status bar is shifted by: its row of the generated table, by the name the
 * loader put in /chosen/darwin-board. 0 for a board that is not there or asks for none. */
static double
leading_shift(void)
{
	double points = 0;
	io_registry_entry_t chosen = IORegistryEntryFromPath(MACH_PORT_NULL, "IODeviceTree:/chosen");

	if (chosen) {
		CFTypeRef board = IORegistryEntryCreateCFProperty(chosen, CFSTR("darwin-board"), kCFAllocatorDefault, 0);
		if (board && CFGetTypeID(board) == CFDataGetTypeID()) {
			CFIndex n = CFDataGetLength((CFDataRef)board);
			const UInt8 *p = CFDataGetBytePtr((CFDataRef)board);

			if (n > 0 && p[n - 1] == 0) n--;        /* (the property is a string with its end) */
			for (size_t i = 0; i < sizeof(hakios_user_boards) / sizeof(hakios_user_boards[0]); i++) {
				const char *name = hakios_user_boards[i].name;

				if (strlen(name) == (size_t)n && memcmp(p, name, (size_t)n) == 0) {
					points = hakios_user_boards[i].statusbar_leading_shift;
				}
			}
		}
		if (board) CFRelease(board);
		IOObjectRelease(chosen);
	}
	return points;
}

/* Ignore inherited methods: changing one must not hook its superclass twice. */
static Method
own_class_method(Class cls, SEL sel)
{
	Method method = class_getClassMethod(cls, sel);
	Class parent = class_getSuperclass(cls);
	return method && (!parent || method != class_getClassMethod(parent, sel)) ? method : NULL;
}

static Method
own_instance_method(Class cls, SEL sel)
{
	Method method = class_getInstanceMethod(cls, sel);
	Class parent = class_getSuperclass(cls);
	return method && (!parent || method != class_getInstanceMethod(parent, sel)) ? method : NULL;
}

static void
hook_providers(const char *tag)
{
	SEL sel = sel_registerName("leadingCenteringOffset");
	SEL trailing_sel = sel_registerName("trailingCenteringEdgeInset");
	const double shift = g_shift;
	unsigned hooked = 0;
	unsigned trailing_kept = 0;

	pthread_mutex_lock(&hook_lock);
	for (size_t i = 0; i < N_PROVIDERS; i++) {
		Class cls = objc_getClass(providers[i]);
		if (!cls) continue;

		if (!hooked_leading[i]) {
			Method method = own_class_method(cls, sel);
			const char *types = method ? method_getTypeEncoding(method) : NULL;

			if (types != NULL && strcmp(types, "d16@0:8") == 0) {
				double (*original)(id, SEL) = (double (*)(id, SEL))method_getImplementation(method);
				double (^shifted)(id) = ^double (id self) {
					depth++;
					double offset = original(self, sel);
					depth--;
					return depth == 0 ? offset + shift : offset;
				};
				method_setImplementation(method, imp_implementationWithBlock((id)(void *)shifted));
				hooked_leading[i] = 1;
				hooked++;
			}
		}

		/*
		 * For negative shifts (moving the leading ear outward toward the left bezel), FixedSplit's
		 * -trailingCenteringEdgeInset delegates to [self leadingCenteringEdgeInset] + trailingCenteringOffset.
		 * Suppress the shift during -trailingCenteringEdgeInset so the right ear stays at its native
		 * bezel inset while positive corner-punch boards retain their original behavior unchanged.
		 */
		if (shift < 0 && !hooked_trailing[i]) {
			Method method = own_instance_method(cls, trailing_sel);
			const char *types = method ? method_getTypeEncoding(method) : NULL;

			if (types != NULL && strcmp(types, "d16@0:8") == 0) {
				double (*original)(id, SEL) = (double (*)(id, SEL))method_getImplementation(method);
				double (^unshifted)(id) = ^double (id self) {
					depth++;
					double inset = original(self, trailing_sel);
					depth--;
					return inset;
				};
				method_setImplementation(method, imp_implementationWithBlock((id)(void *)unshifted));
				hooked_trailing[i] = 1;
				trailing_kept++;
			}
		}
	}
	pthread_mutex_unlock(&hook_lock);

	if (hooked == 0 && trailing_kept == 0) return;
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		if (trailing_kept > 0) {
			dprintf(fd, "hakios: statusbar %s[%d]: leading metric %+.0f pt in %u UIKit/StatusKitUI providers (trailing kept in %u%s)\n",
			    getprogname(), getpid(), shift, hooked, trailing_kept, tag);
		} else {
			dprintf(fd, "hakios: statusbar %s[%d]: leading metric %+.0f pt in %u UIKit/StatusKitUI providers%s\n",
			    getprogname(), getpid(), shift, hooked, tag);
		}
		close(fd);
	}
}

static void
on_image_added(const struct mach_header *mh, intptr_t slide)
{
	Dl_info info;

	(void)slide;
	if (dladdr(mh, &info) == 0 || info.dli_fname == NULL) return;
	if (strstr(info.dli_fname, "/SystemStatusUI.framework/SystemStatusUI") != NULL) {
		hook_providers(", late SystemStatusUI");
	}
}

__attribute__((constructor))
static void
statusbar26_init(void)
{
	g_shift = leading_shift();
	if (g_shift == 0) return;

	hook_providers("");
	if (objc_getClass("STUIStatusBarVisualProvider_FixedSplit") == NULL) {
		_dyld_register_func_for_add_image(on_image_added);
	}
}
