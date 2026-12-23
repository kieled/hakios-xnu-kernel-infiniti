/*
 * libhakios-brightness.dylib: Darwin's brightness slider and its automatic brightness switch, to the kernel's
 * backlight (hw.backlight.*: drivers/board/backlight.c).
 *
 * Darwin 27 fixes (CFDictionaryRef DisplayBrightness, CBBrightnessControlAvailable, BrightnessSystemInternal
 * + CBDisplayBrightnessClient slider sync, _AXSAutoBrightnessEnabled bridge) ported from
 * lopro104/hakios_kernel_google_sunfish (components/brightness/inject_brightness.c).
 *
 * On an iPhone the slider of Control Center and of Settings, and the switch of Auto-Brightness, are
 * properties of CoreBrightness: a process sets "DisplayBrightness" (0.0 to 1.0, or a dictionary on Darwin 27)
 * or "DisplayBrightnessAuto" on a BrightnessSystemClient, which hands it to the BrightnessSystem in
 * backboardd, which sets the panel. Here CoreBrightness has no panel it knows (there is no Apple display
 * driver), so the value goes nowhere.
 *
 * This library is put into the processes that set those properties and into backboardd (root26-darwin.sh's
 * inject.conf), and replaces -setProperty:forKey: and -copyPropertyForKey: of both classes, whichever of
 * them the process has:
 *
 *   set DisplayBrightness          hw.backlight.level = value x 1000, then CoreBrightness's own as before
 *   set DisplayBrightnessAuto      hw.backlight.auto
 *   copy DisplayBrightness         the light on the panel now (it moves when the brightness is automatic)
 *   copy CBBrightnessControlAvailable  kCFBooleanTrue (Darwin 27 checks before enabling the slider)
 *   copy DisplayBrightnessAuto     the kernel's switch
 *
 * so the kernel decides, and every process sees the same values. Nothing else is touched. A method that is
 * not there, or whose types are not the expected ones, is left alone and said so on standard error. A class
 * whose framework is loaded later (a Control Center module's) is looked for again once an image is loaded, on the
 * main queue: the Objective-C runtime tells of a new image with its own lock held, and looking a class up takes it.
 *
 * Boot-arg bl_trace=1: every key set or asked for through these methods, with its value, on standard error
 * (to find the keys of a newer Darwin).
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <objc/runtime.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

/*
 * When included directly by workbench/brightness_slider_test.c against empty host stub headers
 * (where real CoreFoundation.h did not define __COREFOUNDATION_COREFOUNDATION__), compile only the
 * CoreBrightness property hooks supported by the host test stubs.
 */
#if !defined(BRIGHTNESS_KEYS_ONLY) && !defined(__COREFOUNDATION_COREFOUNDATION__)
#define BRIGHTNESS_KEYS_ONLY 1
#define BRIGHTNESS_HOST_STUB 1
#endif

#ifndef BRIGHTNESS_HOST_STUB
#include <dlfcn.h>
#include <objc/message.h>
#endif

typedef signed char (*set_fn)(id, SEL, id, id);
typedef id (*copy_fn)(id, SEL, id);

/* the two classes: client (any process) and server (backboardd) */
enum { CLIENT, SERVER, CLASSES };
static const char *const class_names[CLASSES] = { "BrightnessSystemClient", "BrightnessSystem" };
static set_fn original_set[CLASSES];
static copy_fn original_copy[CLASSES];
static bool trace;
static char process[64] = "?";

static void
say(const char *text)
{
	write(2, text, strlen(text));
}

static bool
read_value(const char *name, int *value)
{
	size_t size = sizeof(*value);

	return sysctlbyname(name, value, &size, NULL, 0) == 0;
}

static bool
write_value(const char *name, int value)
{
	return sysctlbyname(name, NULL, NULL, &value, sizeof(value)) == 0;
}

#ifndef BRIGHTNESS_HOST_STUB
/* (a dictionary's first number, for number_of) */
static void
first_number(const void *key __attribute__((unused)), const void *value, void *context)
{
	double *found = context;

	if (found[1] == 0 && value != NULL && CFGetTypeID(value) == CFNumberGetTypeID() &&
	    CFNumberGetValue((CFNumberRef)value, kCFNumberDoubleType, &found[0])) {
		found[1] = 1;
	}
}
#endif

/* a number, boolean, or Darwin 27 DisplayBrightness dictionary, as a double; false if none */
static bool
number_of(CFTypeRef value, double *out)
{
	if (value == NULL) {
		return false;
	}
#ifndef BRIGHTNESS_HOST_STUB
	/*
	 * Darwin 27 sets DisplayBrightness as a dictionary (the slider's value with what moved it): its "Brightness", or
	 * else the first number in it.
	 */
	if (CFGetTypeID(value) == CFDictionaryGetTypeID()) {
		CFTypeRef named = CFDictionaryGetValue((CFDictionaryRef)value, CFSTR("Brightness"));
		double found[2] = { 0, 0 };

		if (named != NULL && CFGetTypeID(named) == CFNumberGetTypeID()) {
			return CFNumberGetValue((CFNumberRef)named, kCFNumberDoubleType, out);
		}
		CFDictionaryApplyFunction((CFDictionaryRef)value, first_number, found);
		if (found[1] != 0) {
			*out = found[0];
			return true;
		}
		return false;
	}
#endif
	if (CFGetTypeID(value) == CFBooleanGetTypeID()) {
		*out = CFBooleanGetValue((CFBooleanRef)value) ? 1.0 : 0.0;
		return true;
	}
	if (CFGetTypeID(value) == CFNumberGetTypeID()) {
		return CFNumberGetValue((CFNumberRef)value, kCFNumberDoubleType, out);
	}
	return false;
}

static bool
key_is(CFTypeRef key, CFStringRef name)
{
	return key != NULL && CFGetTypeID(key) == CFStringGetTypeID() && CFEqual(key, name);
}

static void
trace_key(const char *what, int which, CFTypeRef key, CFTypeRef value)
{
	char k[96] = "?", line[640];
	double number = 0;

	if (!trace) {
		return;
	}
	if (key != NULL && CFGetTypeID(key) == CFStringGetTypeID()) {
		CFStringGetCString((CFStringRef)key, k, sizeof(k), kCFStringEncodingUTF8);
	}
#ifndef BRIGHTNESS_HOST_STUB
	if (value != NULL && !number_of(value, &number)) {
		/* not a number: what it is (its class) and what it says, on one line */
		CFStringRef d = CFCopyDescription(value);
		char text[400] = "?";

		if (d != NULL) {
			CFStringGetCString(d, text, sizeof(text), kCFStringEncodingUTF8);
			CFRelease(d);
		}
		for (char *c = text; *c; c++) {
			if (*c == '\n') {
				*c = ' ';
			}
		}
		snprintf(line, sizeof(line), "hakios-brightness: %s: %s %s %s = <%s> %s\n", process, class_names[which], what, k,
		    object_getClassName((id)value), text);
	} else
#endif
	if (number_of(value, &number)) {
		snprintf(line, sizeof(line), "hakios-brightness: %s: %s %s %s = %g\n", process, class_names[which], what, k, number);
	} else {
		snprintf(line, sizeof(line), "hakios-brightness: %s: %s %s %s%s\n", process, class_names[which], what, k,
		    value != NULL ? " (not a number)" : "");
	}
	say(line);
}

/* What the kernel is told, for a property of ours (any other is not looked at). */
static void
to_kernel(CFTypeRef key, CFTypeRef value)
{
	double number;

	if (!number_of(value, &number)) {
		return;
	}
	if (key_is(key, CFSTR("DisplayBrightness"))) {
		/*
		 * (kept to 0..1 as a double, before it is made an integer: one out of an int's range does not convert,
		 * and a NaN, which no comparison keeps out, became level 0 -- a dark panel -- on this processor)
		 */
		if (!(number == number)) {
			return;
		}
		number = number < 0.0 ? 0.0 : number > 1.0 ? 1.0 : number;
		write_value("hw.backlight.level", (int)(number * 1000.0 + 0.5));
	} else if (key_is(key, CFSTR("DisplayBrightnessAuto"))) {
		write_value("hw.backlight.auto", number != 0.0);
	}
}

/* The kernel's answer for one of ours, retained (a copy); NULL for any other key. */
static CFTypeRef
from_kernel(CFTypeRef key)
{
	int value;

	if (key_is(key, CFSTR("DisplayBrightness"))) {
		int automatic = 0;
		float level;

		if (!read_value(read_value("hw.backlight.auto", &automatic) && automatic ? "hw.backlight.shown" : "hw.backlight.level",
		    &value)) {
			return NULL;
		}
		level = (float)value / 1000.0f;
		return CFNumberCreate(kCFAllocatorDefault, kCFNumberFloatType, &level);
	}
	if (key_is(key, CFSTR("CBBrightnessControlAvailable"))) {
		/* Darwin 27 asks before it lets the slider move: the kernel's backlight is the control (none: not hooked) */
		return CFRetain(kCFBooleanTrue);
	}
	if (key_is(key, CFSTR("DisplayBrightnessAuto"))) {
		if (!read_value("hw.backlight.auto", &value)) {
			return NULL;
		}
		return CFRetain(value ? kCFBooleanTrue : kCFBooleanFalse);
	}
	return NULL;
}

static signed char
set_property(int which, id self, SEL selector, id value, id key)
{
	trace_key("set", which, (CFTypeRef)key, (CFTypeRef)value);
	to_kernel((CFTypeRef)key, (CFTypeRef)value);
	return original_set[which](self, selector, value, key);
}

static id
copy_property(int which, id self, SEL selector, id key)
{
	CFTypeRef ours = from_kernel((CFTypeRef)key);
	id theirs;

	if (ours != NULL) {
		trace_key("copy (ours)", which, (CFTypeRef)key, ours);
		return (id)ours;
	}
	theirs = original_copy[which](self, selector, key);
	trace_key("copy", which, (CFTypeRef)key, (CFTypeRef)theirs);
	return theirs;
}

static signed char client_set(id s, SEL c, id v, id k) { return set_property(CLIENT, s, c, v, k); }
static signed char server_set(id s, SEL c, id v, id k) { return set_property(SERVER, s, c, v, k); }
static id client_copy(id s, SEL c, id k) { return copy_property(CLIENT, s, c, k); }
static id server_copy(id s, SEL c, id k) { return copy_property(SERVER, s, c, k); }
static const IMP set_imps[CLASSES] = { (IMP)client_set, (IMP)server_set };
static const IMP copy_imps[CLASSES] = { (IMP)client_copy, (IMP)server_copy };

/* a method's type encoding without the offsets ("B32@0:8@16@24" -> "B@:@@") */
static bool
types_of(Method m, char *out, size_t size)
{
	const char *t = method_getTypeEncoding(m);
	size_t n = 0;

	if (t == NULL) {
		return false;
	}
	for (; *t != '\0' && n + 1 < size; t++) {
		if (*t < '0' || *t > '9') {
			out[n++] = *t;
		}
	}
	out[n] = '\0';
	return true;
}

static bool looked[CLASSES];           /* (written on the main queue, or in the constructor before anything else runs) */

static void
hook(int which)
{
	Class cls = __atomic_load_n(&looked[which], __ATOMIC_ACQUIRE) ? NULL : objc_getClass(class_names[which]);
	Method set = cls ? class_getInstanceMethod(cls, sel_registerName("setProperty:forKey:")) : NULL;
	Method copy = cls ? class_getInstanceMethod(cls, sel_registerName("copyPropertyForKey:")) : NULL;
	char set_types[32] = "?", copy_types[32] = "?", line[256];

	if (cls == NULL) {
		return;                 /* (this process has not got that half, or not yet) */
	}
	__atomic_store_n(&looked[which], true, __ATOMIC_RELEASE);
	if (set != NULL && types_of(set, set_types, sizeof(set_types)) &&
	    (strcmp(set_types, "B@:@@") == 0 || strcmp(set_types, "c@:@@") == 0)) {
		/* (the original kept before ours is in: another thread may call it the moment it is) */
		original_set[which] = (set_fn)method_getImplementation(set);
		method_setImplementation(set, set_imps[which]);
	}
	if (copy != NULL && types_of(copy, copy_types, sizeof(copy_types)) && strcmp(copy_types, "@@:@") == 0) {
		original_copy[which] = (copy_fn)method_getImplementation(copy);
		method_setImplementation(copy, copy_imps[which]);
	}
	snprintf(line, sizeof(line), "hakios-brightness: %s: %s: setProperty:forKey: %s (%s), copyPropertyForKey: %s (%s)\n",
	    process, class_names[which], original_set[which] ? "ours" : "LEFT ALONE", set_types,
	    original_copy[which] ? "ours" : "LEFT ALONE", copy_types);
	say(line);
}

static bool hook_queued;                /* a look on the main queue is asked for and has not begun */

static void
hook_late(void *context __attribute__((unused)))
{
	__atomic_store_n(&hook_queued, false, __ATOMIC_SEQ_CST);
	for (int which = 0; which < CLASSES; which++) {
		hook(which);
	}
}

/*
 * (the Objective-C runtime has read an image's classes: those of a framework loaded only now). It calls this with
 * its lock held, and objc_getClass and the method functions take that lock again, which aborts the process: so
 * here only whether a class is still to be found is asked, and the looking is done on the main queue, outside it.
 */
static void
image_loaded(const struct mach_header *header __attribute__((unused)))
{
	bool wanted = false;

	for (int which = 0; which < CLASSES; which++) {
		wanted = wanted || !__atomic_load_n(&looked[which], __ATOMIC_ACQUIRE);
	}
	if (wanted && !__atomic_exchange_n(&hook_queued, true, __ATOMIC_SEQ_CST)) {
		dispatch_async_f(dispatch_get_main_queue(), NULL, hook_late);
	}
}

/* True only when the kernel reports a real ambient light sensor (not "virtual", not absent). */
static bool
als_is_hardware(void)
{
	char als[64] = "";
	size_t als_size = sizeof(als) - 1;

	if (sysctlbyname("hw.backlight.als", als, &als_size, NULL, 0) != 0) {
		return false;
	}
	als[als_size < sizeof(als) ? als_size : sizeof(als) - 1] = '\0';
	return als[0] != '\0' && strcmp(als, "virtual") != 0;
}

#ifndef BRIGHTNESS_KEYS_ONLY           /* (workbench/brightness_slider_test.c: the keys above, without what follows) */
/*
 * The slider follows automatic brightness (backboardd only). On an iPhone BrightnessSystemInternal, the server half
 * in backboardd, tells every client (Control Center's slider, Settings') when automatic brightness moves the panel:
 * -notifyClientsForProperty:key:origin: with "DisplayBrightness". Here the kernel moves the panel (backlight.c follows
 * hw.backlight.lux), so nobody told them and the slider stood still while the screen changed.
 * The instance is kept from its -init; every SLIDER_LOOK_MS, while hw.backlight.auto is 1, a move of hw.backlight.shown
 * by SLIDER_STEP (of 1000) or more is told to the clients as CoreBrightness would.
 */
#define SLIDER_LOOK_MS  500
#define SLIDER_IDLE_MS  2000
#define SLIDER_STEP     5

typedef id (*init_fn)(id, SEL);
static init_fn original_internal_init;
static id brightness_internal;          /* (the one BrightnessSystemInternal of backboardd; never released: it lives as long) */
static dispatch_source_t slider_timer;
static bool slider_fast;

static void
slider_set_pace(dispatch_source_t timer, bool *fast, bool want_fast)
{
	if (timer == NULL || *fast == want_fast) {
		return;
	}
	*fast = want_fast;
	dispatch_source_set_timer(timer,
	    dispatch_time(DISPATCH_TIME_NOW, (int64_t)(want_fast ? SLIDER_LOOK_MS : SLIDER_IDLE_MS) * NSEC_PER_MSEC),
	    (uint64_t)(want_fast ? SLIDER_LOOK_MS : SLIDER_IDLE_MS) * NSEC_PER_MSEC,
	    (uint64_t)(want_fast ? 100 : 500) * NSEC_PER_MSEC);
}

static id
internal_init(id self, SEL selector)
{
	id made = original_internal_init(self, selector);

	if (made != nil && brightness_internal == nil) {
		brightness_internal = made;
		say("hakios-brightness: backboardd: BrightnessSystemInternal kept: the slider follows automatic brightness\n");
	}
	return made;
}

static void
slider_look(void *context __attribute__((unused)))
{
	static int told = -1;
	int automatic = 0, shown = 0;
	SEL notify = sel_registerName("notifyClientsForProperty:key:origin:");

	static int looks;
	bool have_auto = read_value("hw.backlight.auto", &automatic);
	bool want_fast = brightness_internal != nil && have_auto && automatic != 0;
	bool have_shown = want_fast && read_value("hw.backlight.shown", &shown);

	slider_set_pace(slider_timer, &slider_fast, want_fast);
	if (looks++ % 100 == 0) {
		char line[200];

		snprintf(line, sizeof(line), "hakios-brightness: slider look %d: internal %p auto %d (%s) shown %d (%s) told %d\n", looks,
		    (void *)brightness_internal, automatic, have_auto ? "read" : "NOT READ", shown, have_shown ? "read" : "NOT READ", told);
		say(line);
	}
	if (!want_fast || !have_shown) {
		told = -1;
		return;
	}
	if (told >= 0 && abs(shown - told) < SLIDER_STEP) {
		return;
	}
	told = shown;
	if (!class_respondsToSelector(object_getClass(brightness_internal), notify)) {
		return;
	}
	CFNumberRef value = CFNumberCreate(NULL, kCFNumberFloatType, &(float){ (float)shown / 1000.0f });
	((void (*)(id, SEL, id, id, id))objc_msgSend)(brightness_internal, notify, (id)value, (id)CFSTR("DisplayBrightness"), nil);
	{
		static int said;

		if (said++ < 10) {
			char line[120];

			snprintf(line, sizeof(line), "hakios-brightness: the clients told DisplayBrightness %.3f\n", (double)shown / 1000.0);
			say(line);
		}
	}
	CFRelease(value);
}

static void
slider_follow_start(void)
{
	Class internal;
	Method init;
	dispatch_source_t timer;

	if (!als_is_hardware()) {
		say("hakios-brightness: backboardd: virtual/no ALS: auto-brightness slider polling disabled\n");
		return;
	}
	internal = objc_getClass("BrightnessSystemInternal");
	init = internal != Nil ? class_getInstanceMethod(internal, sel_registerName("init")) : NULL;
	if (init == NULL) {
		say("hakios-brightness: backboardd: no -[BrightnessSystemInternal init]: the slider does not follow\n");
		return;
	}
	original_internal_init = (init_fn)method_getImplementation(init);
	method_setImplementation(init, (IMP)internal_init);
	timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
	slider_timer = timer;
	slider_fast = false;
	dispatch_source_set_timer(timer, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), SLIDER_IDLE_MS * NSEC_PER_MSEC,
	    500 * NSEC_PER_MSEC);
	dispatch_source_set_event_handler_f(timer, slider_look);
	dispatch_resume(timer);
}

/*
 * ... and in the processes with a slider (SpringBoard's Control Center, Settings): Darwin 27's slider is fed by
 * CoreBrightness's newer CBDisplayBrightnessClient, whose -_updateBrightnessObserverForKey:withValue: turns a
 * "DisplayBrightness" change into its observers' -brightnessUpdate: (SBScreenBrightnessDisplayClient's). The older
 * channel above (BrightnessSystemInternal's clients) does not reach it. The clients are kept (weakly) from their
 * -initWithClientObj:andHandle:, and told every SLIDER_LOOK_MS move of hw.backlight.shown while hw.backlight.auto is 1.
 */
#define CB_CLIENTS      8
typedef id (*cb_init_fn)(id, SEL, id, id);
static cb_init_fn original_cb_init;
static id cb_clients[CB_CLIENTS];       /* weak references (objc_initWeak) */
static unsigned cb_count;
static dispatch_source_t cb_slider_timer;
static bool cb_slider_fast;
extern id objc_initWeak(id *location, id value);
extern id objc_loadWeakRetained(id *location);
extern void objc_release(id value);

static id
cb_client_init(id self, SEL selector, id client, id handle)
{
	id made = original_cb_init(self, selector, client, handle);

	if (made != nil) {
		dispatch_async(dispatch_get_main_queue(), ^{
			if (cb_count < CB_CLIENTS) {
				objc_initWeak(&cb_clients[cb_count++], made);
			}
		});
	}
	return made;
}

static void
cb_slider_look(void *context __attribute__((unused)))
{
	static int told = -1, said;
	int automatic = 0, shown = 0;
	SEL update = sel_registerName("_updateBrightnessObserverForKey:withValue:");
	bool want_fast = cb_count != 0 && read_value("hw.backlight.auto", &automatic) && automatic != 0;

	slider_set_pace(cb_slider_timer, &cb_slider_fast, want_fast);
	if (!want_fast || !read_value("hw.backlight.shown", &shown)) {
		told = -1;
		return;
	}
	if (told >= 0 && abs(shown - told) < SLIDER_STEP) {
		return;
	}
	told = shown;
	CFNumberRef value = CFNumberCreate(NULL, kCFNumberFloatType, &(float){ (float)shown / 1000.0f });
	unsigned reached = 0;

	for (unsigned i = 0; i < cb_count; i++) {
		id c = objc_loadWeakRetained(&cb_clients[i]);

		if (c != nil && class_respondsToSelector(object_getClass(c), update)) {
			((void (*)(id, SEL, id, id))objc_msgSend)(c, update, (id)CFSTR("DisplayBrightness"), (id)value);
			reached++;
		}
		if (c != nil) {
			objc_release(c);
		}
	}
	CFRelease(value);
	if (said++ < 5) {
		char line[160];

		snprintf(line, sizeof(line), "hakios-brightness: %s: the slider told %.3f (%u of %u clients)\n", process,
		    (double)shown / 1000.0, reached, cb_count);
		say(line);
	}
}

static void
cb_slider_start(void)
{
	Class cls;
	Method init;
	dispatch_source_t timer;

	if (!als_is_hardware()) {
		char line[160];

		snprintf(line, sizeof(line),
		    "hakios-brightness: %s: virtual/no ALS: auto-brightness slider polling disabled\n", process);
		say(line);
		return;
	}
	cls = objc_getClass("CBDisplayBrightnessClient");
	init = cls != Nil ? class_getInstanceMethod(cls, sel_registerName("initWithClientObj:andHandle:")) : NULL;
	if (init == NULL) {
		char line[128];

		snprintf(line, sizeof(line), "hakios-brightness: %s: no CBDisplayBrightnessClient: the slider does not follow\n", process);
		say(line);
		return;
	}
	original_cb_init = (cb_init_fn)method_getImplementation(init);
	method_setImplementation(init, (IMP)cb_client_init);
	timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
	cb_slider_timer = timer;
	cb_slider_fast = false;
	dispatch_source_set_timer(timer, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), SLIDER_IDLE_MS * NSEC_PER_MSEC,
	    500 * NSEC_PER_MSEC);
	dispatch_source_set_event_handler_f(timer, cb_slider_look);
	dispatch_resume(timer);
}

/*
 * Settings' Auto-Brightness switch (Accessibility > Display & Text Size) is libAccessibility's _AXSAutoBrightnessEnabled,
 * not CoreBrightness's DisplayBrightnessAuto (which does not follow it): with the switch on, hw.backlight.auto stayed 0
 * and the panel did not follow the light. SpringBoard reads it at start, on its change notification and every 3 s, into
 * hw.backlight.auto.
 */
typedef unsigned char (*ax_get_fn)(void);
static ax_get_fn ax_auto_get;

static void
ax_auto_push(void *context __attribute__((unused)))
{
	static int last = -1;
	int on = ax_auto_get() != 0;

	if (on != last) {
		char line[120];

		snprintf(line, sizeof(line), "hakios-brightness: SpringBoard: Settings' Auto-Brightness %s: hw.backlight.auto\n", on ? "on" : "off");
		say(line);
		last = on;
		write_value("hw.backlight.auto", on);
		if (on && cb_slider_timer != NULL) {
			cb_slider_look(NULL);
		}
	}
}

static void
ax_auto_changed(CFNotificationCenterRef center __attribute__((unused)), void *observer __attribute__((unused)),
    CFNotificationName name __attribute__((unused)), const void *object __attribute__((unused)),
    CFDictionaryRef info __attribute__((unused)))
{
	dispatch_async_f(dispatch_get_main_queue(), NULL, ax_auto_push);
}

static void
ax_auto_bridge_start(void)
{
	void *ax = dlopen("/usr/lib/libAccessibility.dylib", RTLD_NOW);
	CFStringRef *changed = ax != NULL ? (CFStringRef *)dlsym(ax, "kAXSAutoBrightnessChangedNotification") : NULL;
	dispatch_source_t timer;

	ax_auto_get = ax != NULL ? (ax_get_fn)dlsym(ax, "_AXSAutoBrightnessEnabled") : NULL;
	if (ax_auto_get == NULL) {
		say("hakios-brightness: SpringBoard: no _AXSAutoBrightnessEnabled: Settings' switch does not reach the kernel\n");
		return;
	}
	if (changed != NULL && *changed != NULL) {
		CFNotificationCenterAddObserver(CFNotificationCenterGetDarwinNotifyCenter(), NULL, ax_auto_changed, *changed, NULL,
		    CFNotificationSuspensionBehaviorDeliverImmediately);
	}
	timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
	{
		uint64_t period = (changed != NULL && *changed != NULL) ? 15 * NSEC_PER_SEC : 3 * NSEC_PER_SEC;
		uint64_t leeway = (changed != NULL && *changed != NULL) ? 2 * NSEC_PER_SEC : NSEC_PER_SEC / 2;

		dispatch_source_set_timer(timer, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), period, leeway);
	}
	dispatch_source_set_event_handler_f(timer, ax_auto_push);
	dispatch_resume(timer);
}

#endif

__attribute__((constructor)) static void
brightness_init(void)
{
	char arguments[1024];
	size_t size = sizeof(arguments);
	int backend_ok;
	char backend[16] = "?";
	size_t backend_size = sizeof(backend);

	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0) {
		arguments[sizeof(arguments) - 1] = '\0';
		trace = strstr(arguments, "bl_trace=1") != NULL;
	}
	{
		const char *name = getprogname();

		if (name != NULL) {
			strlcpy(process, name, sizeof(process));
		}
	}
	backend_ok = sysctlbyname("hw.backlight.backend", backend, &backend_size, NULL, 0) == 0;
	if (!backend_ok || strcmp(backend, "none") == 0) {
		char line[160];

		snprintf(line, sizeof(line), "hakios-brightness: %s: the kernel has no backlight (%s): CoreBrightness left alone\n",
		    process, backend_ok ? backend : "no hw.backlight");
		say(line);
		return;
	}
	for (int which = 0; which < CLASSES; which++) {
		hook(which);
	}
	objc_addLoadImageFunc(image_loaded);
#ifndef BRIGHTNESS_KEYS_ONLY
	if (strcmp(process, "backboardd") == 0) {
		slider_follow_start();
	} else {
		if (strcmp(process, "SpringBoard") == 0) {
			ax_auto_bridge_start();
		}
		cb_slider_start();
	}
#endif
}
