/*
 * libhakios-poster.dylib: inside PosterBoard, a first wallpaper that can be drawn here.
 *
 * A new device gets the "hero" poster as its first lock screen and home screen wallpaper. PosterBoard
 * picks it in _defaultLockScreenWallpaperExtensionIdentifier(): on two product types the WallpaperKit
 * collections poster (com.apple.WallpaperKit.CollectionsPoster) showing the device's default wallpaper
 * ([[PBFWallpaperKitBridge defaultBridge] defaultWallpaperIdentifier], which the image builder makes
 * Stripe, drawn by CoreAnimation: darwin/tools/mkimage26.py default_wallpaper()); on every other one
 * com.apple.MercuryPoster, whose 3D scene is drawn with Metal: black without the GPU's Metal, and with it (metal=1)
 * left alone, as below.
 * (Without the hero poster PosterBoard makes a legacy poster from the wallpaper of an older Darwin, and on a
 * new device there is none: black as well.)
 *
 * That function is plain C, called from inside the shared cache, and cannot be replaced from here. What
 * it chose goes on through ObjC, inside +[PBFInitialPosterHelper initialPosterConfigurationsWithModelCoordinatorProvider:role:]:
 * the extension's store coordinator (-[PBFPosterExtensionDataStore pbf_posterExtensionStoreCoordinatorForProviderIdentifier:error:]),
 * then the descriptor's (-[PBFPosterExtensionStoreCoordinator staticDescriptorStoreCoordinatorForIdentifier:],
 * dynamic..., createDynamic...:role:error:) for the poster's template, then the descriptor identifier in
 * the userInfo of +[PBFInitialPosterHelper incomingPosterConfigurationForRole:templatePath:userInfo:].
 * During that setup, and only then, where Mercury was asked for the collections poster with the default
 * wallpaper is, as on those two product types. (The provider is an object, not a block: 24B119's
 * method makes a block of its own that asks it.)
 *
 * Methods are found by name and checked by their type encoding; a build where they differ is left
 * alone and says so.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <errno.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/lock.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

#define MERCURY     CFSTR("com.apple.MercuryPoster")
#define COLLECTIONS CFSTR("com.apple.WallpaperKit.CollectionsPoster")

typedef id (*passthrough_fn)(id, SEL, id, id);
typedef id (*incoming_fn)(id, SEL, id, id, id);
typedef id (*coordinator_fn)(id, SEL, id, id *);
typedef id (*descriptor_fn)(id, SEL, id);
typedef id (*create_descriptor_fn)(id, SEL, id, id, id *);

static passthrough_fn original_initial;
static incoming_fn original_incoming;
static coordinator_fn original_coordinator;
static descriptor_fn original_static_descriptor, original_dynamic_descriptor;
static create_descriptor_fn original_create_descriptor;

static _Thread_local unsigned setting_up; /* > 0 inside +initialPosterConfigurationsWithModelCoordinatorProvider:role: on this thread */
static _Thread_local bool replacing;      /* Mercury was asked for on this thread: its descriptor is next */
static id mercury_descriptor;             /* the descriptor identifier Mercury came with (published via atomic CAS) */
static id default_wallpaper;              /* what the collections poster shows instead (published via atomic CAS) */

static id
cache_once_cf(id *slot, id value)
{
	id existing = __atomic_load_n(slot, __ATOMIC_ACQUIRE);

	if (existing != nil) {
		return existing;
	}
	id retained = (id)CFRetain((CFTypeRef)value);
	id expected = nil;

	if (__atomic_compare_exchange_n(slot, &expected, retained, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		return retained;
	}
	CFRelease((CFTypeRef)retained);
	return expected;
}

static void
say(const char *text)
{
	write(2, text, strlen(text));
}

static bool
same(id object, CFTypeRef value)
{
	return object != nil && value != NULL && CFEqual((CFTypeRef)object, value);
}

/* nil where the receiver has not got the method in this build: an unrecognized selector would end PosterBoard */
static id
send(id receiver, const char *selector)
{
	SEL sel = sel_registerName(selector);

	if (receiver == nil || !class_respondsToSelector(object_getClass(receiver), sel)) {
		return nil;
	}
	return ((id (*)(id, SEL))objc_msgSend)(receiver, sel);
}

/* +[PBFInitialPosterHelper initialPosterConfigurationsWithModelCoordinatorProvider:role:] executes
 * synchronously on the calling thread through coordinator/descriptor lookup, so _Thread_local state
 * isolates concurrent requests without locking or deadlock risk (and preserves nesting). */
static id
initial_posters(id self, SEL selector, id provider, id role)
{
	bool was_replacing = replacing;
	id result;

	setting_up++;
	replacing = false;
	result = __atomic_load_n(&original_initial, __ATOMIC_ACQUIRE)(self, selector, provider, role);
	setting_up--;
	replacing = was_replacing;
	return result;
}

/* -[PBFPosterExtensionDataStore pbf_posterExtensionStoreCoordinatorForProviderIdentifier:error:] */
static id
coordinator_for(id self, SEL selector, id extension, id *error)
{
	if (setting_up > 0 && same(extension, MERCURY)) {
		id bridge = send((id)objc_getClass("PBFWallpaperKitBridge"), "defaultBridge");
		id wallpaper = bridge ? send(bridge, "defaultWallpaperIdentifier") : nil;

		if (wallpaper != nil) {
			(void)cache_once_cf(&default_wallpaper, wallpaper);
			replacing = true;
			extension = (id)COLLECTIONS;
			say("hakios: PosterBoard: the collections poster with the default wallpaper, not Mercury (Metal)\n");
		} else {
			say("hakios: PosterBoard: no default wallpaper identifier; Mercury left as it was\n");
		}
	}
	return __atomic_load_n(&original_coordinator, __ATOMIC_ACQUIRE)(self, selector, extension, error);
}

/* Mercury's descriptor identifier, met right after its coordinator was asked for: the default wallpaper's */
static id
replaced_descriptor(id descriptor)
{
	id wallpaper = __atomic_load_n(&default_wallpaper, __ATOMIC_ACQUIRE);

	if (!replacing || descriptor == nil || wallpaper == nil || same(descriptor, (CFTypeRef)wallpaper)) {
		return descriptor;
	}
	id mercury = cache_once_cf(&mercury_descriptor, descriptor);
	return same(descriptor, (CFTypeRef)mercury) ? wallpaper : descriptor;
}

static id
static_descriptor(id self, SEL selector, id descriptor)
{
	return __atomic_load_n(&original_static_descriptor, __ATOMIC_ACQUIRE)(self, selector, replaced_descriptor(descriptor));
}

static id
dynamic_descriptor(id self, SEL selector, id descriptor)
{
	return __atomic_load_n(&original_dynamic_descriptor, __ATOMIC_ACQUIRE)(self, selector, replaced_descriptor(descriptor));
}

static id
create_descriptor(id self, SEL selector, id descriptor, id role, id *error)
{
	return __atomic_load_n(&original_create_descriptor, __ATOMIC_ACQUIRE)(self, selector, replaced_descriptor(descriptor), role, error);
}

/* +[PBFInitialPosterHelper incomingPosterConfigurationForRole:templatePath:userInfo:]: the wallpaper it represents */
static id
incoming_poster(id self, SEL selector, id role, id template_path, id user_info)
{
	CFStringRef *key = (CFStringRef *)dlsym(RTLD_DEFAULT, "PBFWallpaperKitBridgeWallpaperRepresentingIdentifierUserInfoKey");
	id mercury = __atomic_load_n(&mercury_descriptor, __ATOMIC_ACQUIRE);
	id wallpaper = __atomic_load_n(&default_wallpaper, __ATOMIC_ACQUIRE);
	incoming_fn orig = __atomic_load_n(&original_incoming, __ATOMIC_ACQUIRE);

	if (mercury != nil && wallpaper != nil && key != NULL && *key != NULL && user_info != nil &&
	    CFGetTypeID((CFTypeRef)user_info) == CFDictionaryGetTypeID() &&
	    same((id)CFDictionaryGetValue((CFDictionaryRef)user_info, *key), (CFTypeRef)mercury)) {
		CFMutableDictionaryRef info = CFDictionaryCreateMutableCopy(NULL, 0, (CFDictionaryRef)user_info);

		if (info != NULL) {
			id result;

			CFDictionarySetValue(info, *key, (CFTypeRef)wallpaper);
			result = orig(self, selector, role, template_path, (id)info);
			CFRelease(info);
			return result;
		}
	}
	return orig(self, selector, role, template_path, user_info);
}

/*
 * a method's type encoding without the offsets and the type qualifiers ("@32@0:8@16o^@24" -> "@@:@^@");
 * simple types only
 */
static bool
types_of(Method m, char *out, size_t size)
{
	const char *t = m ? method_getTypeEncoding(m) : NULL;
	size_t n = 0;

	if (t == NULL) {
		return false;
	}
	for (; *t != '\0' && n + 1 < size; t++) {
		if ((*t < '0' || *t > '9') && strchr("rnNoORV", *t) == NULL) {
			out[n++] = *t;
		}
	}
	out[n] = '\0';
	return true;
}

static Method
method_of(const char *class_name, bool class_method, const char *selector, const char *types)
{
	Class cls = objc_getClass(class_name);
	SEL sel = sel_registerName(selector);
	Method m = cls == NULL ? NULL : class_method ? class_getClassMethod(cls, sel) : class_getInstanceMethod(cls, sel);
	char found[48] = "?", line[300];

	if (!types_of(m, found, sizeof(found)) || strcmp(found, types) != 0) {
		snprintf(line, sizeof(line), "hakios: PosterBoard: %c[%s %s] is %s, not %s\n", class_method ? '+' : '-',
		    class_name, selector, found, types);
		say(line);
		return NULL;
	}
	return m;
}

/*
 * THE POSTER EXTENSION'S WATCHDOG, under an emulator. PosterBoard runs the wallpaper in an extension process
 * and gives its scene a few seconds to be made ("Provision violated for watchdog scene-create"); with Metal
 * on the processor (boot-arg rwa_software=1, QEMU) the collections poster takes longer than that to draw
 * its first frame, and PosterBoard killed it and started another, eleven times in a minute, so no wallpaper
 * was ever shown. There the termination a watchdog asks of its delegate
 * (-watchdog:requestsTerminationOf:forReason:, in whichever class implements it) is said and not done.
 * On the phone, without that boot-arg, nothing here changes.
 */
static unsigned watchdog_spared;

static void
spare_from_watchdog(id self, SEL selector, id watchdog, id process, id reason)
{
	char line[200];

	(void)self, (void)selector, (void)watchdog, (void)reason;
	if (watchdog_spared++ < 20) {
		snprintf(line, sizeof(line), "hakios: PosterBoard: a watchdog asked for %s to be ended; under the "
		    "emulator it is left running\n", process != nil ? object_getClassName(process) : "a process");
		say(line);
	}
}

static bool
software_metal(void)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1;

	return sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0 && strstr(args, "rwa_software=1") != NULL;
}

/* boot-arg WORD (NAME=VALUE) given, as a whole word */
static bool
boot_arg_given(const char *word)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1, n = strlen(word);

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) {
		return false;
	}
	for (const char *p = args; (p = strstr(p, word)) != NULL; p += n) {
		if ((p == args || p[-1] == ' ') && (p[n] == ' ' || p[n] == 0)) {
			return true;
		}
	}
	return false;
}

/* the classes FrontBoard makes a watchdog's delegate, looked at first: asking the runtime for every class
 * realizes all of them, tens of thousands, which under the emulator is time of its own */
static const char *const watchdog_delegates[] = {
	"FBProcess", "FBApplicationProcess", "FBExtensionProcess", "FBProcessManager", "FBWorkspace",
	"FBSceneManager", "FBProcessWatchdog",
};

static unsigned
spare_in(Class *classes, unsigned count, SEL sel)
{
	unsigned spared = 0;
	char line[200], types[48] = "?";

	for (unsigned i = 0; classes != NULL && i < count; i++) {
		if (classes[i] == Nil) {
			continue;
		}
		unsigned n = 0;
		Method *methods = class_copyMethodList(classes[i], &n);

		for (unsigned k = 0; k < n; k++) {
			if (method_getName(methods[k]) != sel) {
				continue;
			}
			if (!types_of(methods[k], types, sizeof(types)) || strcmp(types, "v@:@@@") != 0) {
				snprintf(line, sizeof(line), "hakios: PosterBoard: -[%s %s] is %s, left alone\n",
				    class_getName(classes[i]), sel_getName(sel), types);
				say(line);
				continue;
			}
			method_setImplementation(methods[k], (IMP)spare_from_watchdog);
			snprintf(line, sizeof(line), "hakios: PosterBoard: -[%s watchdog:requestsTerminationOf:forReason:] "
			    "says and does not end (rwa_software=1)\n", class_getName(classes[i]));
			say(line);
			spared++;
		}
		free(methods);
	}
	return spared;
}

/* ... and the policy a provider of them answers (FBProcessWatchdogProviding's
 * -watchdogPolicyForProcess:eventContext:): none, so that no watchdog is made at all */
static id
no_watchdog_policy(id self, SEL selector, id process, id context)
{
	(void)self, (void)selector, (void)process, (void)context;
	if (watchdog_spared++ < 20) {
		say("hakios: PosterBoard: no watchdog policy for a process (rwa_software=1)\n");
	}
	return nil;
}

static unsigned
policies_off(void)
{
	Protocol *providing = objc_getProtocol("FBProcessWatchdogProviding");
	SEL sel = sel_registerName("watchdogPolicyForProcess:eventContext:");
	unsigned count = 0, spared = 0;
	Class *classes = providing != NULL ? objc_copyClassList(&count) : NULL;
	char line[200], types[48] = "?";

	for (unsigned i = 0; classes != NULL && i < count; i++) {
		if (!class_conformsToProtocol(classes[i], providing)) {
			continue;
		}
		Method m = class_getInstanceMethod(classes[i], sel);
		if (m == NULL || !types_of(m, types, sizeof(types)) || strcmp(types, "@@:@@") != 0) {
			snprintf(line, sizeof(line), "hakios: PosterBoard: %s provides watchdogs, its policy method %s\n",
			    class_getName(classes[i]), m == NULL ? "not found" : types);
			say(line);
			continue;
		}
		method_setImplementation(m, (IMP)no_watchdog_policy);
		snprintf(line, sizeof(line), "hakios: PosterBoard: -[%s watchdogPolicyForProcess:eventContext:] answers "
		    "none (rwa_software=1)\n", class_getName(classes[i]));
		say(line);
		spared++;
	}
	free(classes);
	return spared;
}

static void
watchdogs_off(void)
{
	SEL sel = sel_registerName("watchdog:requestsTerminationOf:forReason:");
	Class first[sizeof(watchdog_delegates) / sizeof(watchdog_delegates[0])];
	unsigned n = sizeof(first) / sizeof(first[0]);

	for (unsigned i = 0; i < n; i++) {
		first[i] = objc_getClass(watchdog_delegates[i]);
	}
	unsigned spared = spare_in(first, n, sel);
	if (spared == 0) {
		unsigned count = 0;
		Class *classes = objc_copyClassList(&count);

		spared = spare_in(classes, count, sel);
		free(classes);
	}
	spared += policies_off();
	if (spared == 0) {
		say("hakios: PosterBoard: no watchdog delegate or policy found to leave the poster extension running\n");
	}
}

/*
 * The snapshots PosterBoard asks of a poster extension -- the lock screen's own among them -- are
 * given a capture time and a request time (-initWithMaximumConcurrentSnapshotters:captureTimeoutInterval:
 * requestTimeoutInterval:), and the extension is ended when they run out ("timeout hit"). With Metal on
 * the processor under the emulator the collections poster draws a frame in minutes, so every snapshot
 * timed out, the extension was ended and started again, and backboardd composited a lock screen with no
 * wallpaper in it: all black. Under rwa_software=1 both times are made SNAPSHOT_STRETCH times longer.
 */
#define SNAPSHOT_STRETCH 60.0

typedef id (*snapshotters_init_fn)(id, SEL, unsigned long, double, double);
static snapshotters_init_fn original_snapshotters_init;
static Class snapshotters_class;

static id
snapshotters_init_longer(id self, SEL selector, unsigned long most, double capture, double request)
{
	char line[200];

	snprintf(line, sizeof(line), "hakios: PosterBoard: snapshotters (%lu at a time) given %.0f s to capture "
	    "and %.0f s a request instead of %.1f and %.1f (rwa_software=1)\n", most, capture * SNAPSHOT_STRETCH,
	    request * SNAPSHOT_STRETCH, capture, request);
	say(line);
	return __atomic_load_n(&original_snapshotters_init, __ATOMIC_ACQUIRE)(self, selector, most, capture * SNAPSHOT_STRETCH,
	    request * SNAPSHOT_STRETCH);
}

static void
snapshot_timeouts_longer(void)
{
	SEL sel = sel_registerName("initWithMaximumConcurrentSnapshotters:captureTimeoutInterval:requestTimeoutInterval:");
	unsigned count = 0;
	Class *classes;
	char line[200], types[48];

	if (original_snapshotters_init != NULL) {
		return;
	}
	classes = objc_copyClassList(&count);
	for (unsigned i = 0; classes != NULL && i < count; i++) {
		unsigned n = 0;
		Method *methods = class_copyMethodList(classes[i], &n);

		for (unsigned k = 0; k < n; k++) {
			if (method_getName(methods[k]) != sel) {
				continue;
			}
			if (!types_of(methods[k], types, sizeof(types)) ||
			    (strcmp(types, "@@:Qdd") != 0 && strcmp(types, "@@:qdd") != 0)) {
				snprintf(line, sizeof(line), "hakios: PosterBoard: -[%s %s] is %s, left alone\n",
				    class_getName(classes[i]), sel_getName(sel), types);
				say(line);
				continue;
			}
			if (original_snapshotters_init != NULL) {
				snprintf(line, sizeof(line), "hakios: PosterBoard: a second class with snapshot timeouts, %s, "
				    "left alone (%s has them longer)\n", class_getName(classes[i]), class_getName(snapshotters_class));
				say(line);
				continue;
			}
			/* (the original stored before the method is replaced: from then on another thread may call it) */
			IMP was = method_getImplementation(methods[k]);
			if (was == (IMP)snapshotters_init_longer) {
				continue;
			}
			snapshotters_class = classes[i];
			__atomic_store_n(&original_snapshotters_init, (snapshotters_init_fn)was, __ATOMIC_RELEASE);
			method_setImplementation(methods[k], (IMP)snapshotters_init_longer);
			snprintf(line, sizeof(line), "hakios: PosterBoard: -[%s %s] stretches its timeouts (rwa_software=1)\n",
			    class_getName(classes[i]), sel_getName(sel));
			say(line);
		}
		free(methods);
	}
	free(classes);
	if (original_snapshotters_init == NULL) {
		say("hakios: PosterBoard: no class takes snapshot timeouts yet\n");
	}
}

/*
 * The throttle policy above is made once, before this library can reach it, and the time that runs out
 * is not only its own: PosterUIFoundation asks its render sessions for -pui_renderSessionTimeoutInterval,
 * and its snapshot classes carry more. Every getter of a time-out (a selector with "TimeoutInterval" in
 * or "imeout" in it, returning a double) of a PUI, PBF or PR class, and pui_renderSessionTimeoutInterval wherever it
 * is, answers SNAPSHOT_STRETCH times what it would have. Each replaced method gets a getter of its own
 * that holds its own original: one shared getter looking its original up by the object's class found the
 * subclass's again when that called its superclass's, and called it forever. The table only keeps a
 * method from being replaced twice.
 */
#define STRETCHED_MAX 48

static struct {
	Class cls;
	SEL sel;
	IMP getter;             /* ours, which the method has now */
} stretched[STRETCHED_MAX];
static unsigned stretched_count;

static __thread unsigned stretching;    /* > 0 inside a stretched getter: one that it calls is not stretched again */

static IMP
timeout_longer(SEL sel, double (*original)(id, SEL))
{
	double (^longer)(id) = ^double (id self) {
		stretching++;
		double t = original(self, sel);
		stretching--;
		return stretching == 0 ? t * SNAPSHOT_STRETCH : t;
	};
	return imp_implementationWithBlock((id)(void *)longer);
}

static bool
timeout_getter(const char *class_name, const char *selector)
{
	if (strcmp(selector, "pui_renderSessionTimeoutInterval") == 0) {
		return true;
	}
	return (strstr(selector, "imeout") != NULL || strstr(selector, "Timeout") != NULL) &&
	    strchr(selector, ':') == NULL &&
	    (strncmp(class_name, "PUI", 3) == 0 || strncmp(class_name, "PBF", 3) == 0 ||
	     strncmp(class_name, "PR", 2) == 0);
}

static void
stretch_in(Class cls, bool meta)
{
	unsigned n = 0;
	Method *methods = class_copyMethodList(cls, &n);
	const char *name = class_getName(cls);
	char line[200], types[48];

	for (unsigned k = 0; k < n && stretched_count < STRETCHED_MAX; k++) {
		SEL sel = method_getName(methods[k]);
		IMP was = method_getImplementation(methods[k]);
		bool done = false;

		if (!timeout_getter(name, sel_getName(sel)) || !types_of(methods[k], types, sizeof(types)) ||
		    strcmp(types, "d@:") != 0) {
			continue;
		}
		for (unsigned i = 0; i < stretched_count; i++) {
			done |= (stretched[i].cls == cls && stretched[i].sel == sel) || stretched[i].getter == was;
		}
		if (done) {
			continue;
		}
		/* (the getter holds the original before the method has it: another thread may call it at once) */
		stretched[stretched_count].cls = cls;
		stretched[stretched_count].sel = sel;
		stretched[stretched_count].getter = timeout_longer(sel, (double (*)(id, SEL))was);
		method_setImplementation(methods[k], stretched[stretched_count].getter);
		stretched_count++;
		snprintf(line, sizeof(line), "hakios: PosterBoard: %c[%s %s] answers %.0f times longer (rwa_software=1)\n",
		    meta ? '+' : '-', name, sel_getName(sel), SNAPSHOT_STRETCH);
		say(line);
	}
	free(methods);
}

/*
 * The time a snapshot request runs out after is also handed to it whole -- -[PUIPosterSnapshotRequest
 * initWithPath:sceneSettingsApplicator:priority:snapshotDescriptor:retryCount:timeout:] and
 * -[PUIPosterSnapshotHostConfigurationDescriptor copyWithCaptureTimeoutInterval:] -- and kept where a
 * getter of ours does not see it read (-[PUIPosterSceneSnapshotter _activateTimeoutTimer]): those
 * arguments are stretched too.
 */
typedef id (*request_init_fn)(id, SEL, id, id, long, id, unsigned long, double);
typedef id (*copy_with_time_fn)(id, SEL, double);
static request_init_fn original_request_init;
static copy_with_time_fn original_copy_with_time;

static id
request_init_longer(id self, SEL selector, id path, id applicator, long priority, id descriptor,
    unsigned long retries, double timeout)
{
	return __atomic_load_n(&original_request_init, __ATOMIC_ACQUIRE)(self, selector, path, applicator, priority,
	    descriptor, retries, timeout * SNAPSHOT_STRETCH);
}

static id
copy_with_time_longer(id self, SEL selector, double timeout)
{
	return __atomic_load_n(&original_copy_with_time, __ATOMIC_ACQUIRE)(self, selector, timeout * SNAPSHOT_STRETCH);
}

/* (each original stored before its method is replaced, as for the snapshotters above, and a method that
 * is ours already left as it is) */
static void
stretch_arguments(void)
{
	Method m;
	char types[48];

	if (original_request_init == NULL) {
		m = class_getInstanceMethod(objc_getClass("PUIPosterSnapshotRequest"),
		    sel_registerName("initWithPath:sceneSettingsApplicator:priority:snapshotDescriptor:retryCount:timeout:"));
		if (m != NULL && method_getImplementation(m) != (IMP)request_init_longer &&
		    types_of(m, types, sizeof(types)) && strcmp(types, "@@:@@?q@Qd") == 0) {
			__atomic_store_n(&original_request_init, (request_init_fn)method_getImplementation(m), __ATOMIC_RELEASE);
			method_setImplementation(m, (IMP)request_init_longer);
			say("hakios: PosterBoard: a snapshot request's timeout argument is stretched (rwa_software=1)\n");
		}
	}
	if (original_copy_with_time == NULL) {
		m = class_getInstanceMethod(objc_getClass("PUIPosterSnapshotHostConfigurationDescriptor"),
		    sel_registerName("copyWithCaptureTimeoutInterval:"));
		if (m != NULL && method_getImplementation(m) != (IMP)copy_with_time_longer &&
		    types_of(m, types, sizeof(types)) && strcmp(types, "@@:d") == 0) {
			__atomic_store_n(&original_copy_with_time, (copy_with_time_fn)method_getImplementation(m), __ATOMIC_RELEASE);
			method_setImplementation(m, (IMP)copy_with_time_longer);
			say("hakios: PosterBoard: a capture timeout handed to a copy is stretched (rwa_software=1)\n");
		}
	}
}

/* once: every selector with "ime" in it of PosterUIFoundation's snapshot classes, for finding which time
 * it is that runs out */
static void
say_snapshot_times(Class *classes, unsigned count)
{
	static bool said;
	char line[200], types[48];

	if (said) {
		return;
	}
	for (unsigned i = 0; classes != NULL && i < count; i++) {
		const char *name = class_getName(classes[i]);

		if (strncmp(name, "PUIPoster", 9) != 0 || strstr(name, "Snapshot") == NULL) {
			continue;
		}
		said = true;
		for (int meta = 0; meta < 2; meta++) {
			unsigned n = 0;
			Method *methods = class_copyMethodList(meta ? object_getClass((id)classes[i]) : classes[i], &n);

			for (unsigned k = 0; k < n; k++) {
				const char *sel = sel_getName(method_getName(methods[k]));

				if (strstr(sel, "ime") == NULL && strstr(sel, "Time") == NULL) {
					continue;
				}
				types_of(methods[k], types, sizeof(types));
				snprintf(line, sizeof(line), "hakios: PosterBoard: %c[%s %s] %s\n", meta ? '+' : '-', name, sel, types);
				say(line);
			}
			free(methods);
		}
	}
}

static void
render_timeouts_longer(void)
{
	unsigned count = 0;
	Class *classes = objc_copyClassList(&count);

	for (unsigned i = 0; classes != NULL && i < count; i++) {
		stretch_in(classes[i], false);
		stretch_in(object_getClass((id)classes[i]), true);
	}
	say_snapshot_times(classes, count);
	free(classes);
	stretch_arguments();
}

/* FrontBoard's classes are not all there when this library is loaded: looked for again once
 * PosterBoard is running, and once more later, off its main thread (realizing every class is slow under
 * the emulator; a method that is ours already is left as it is). Both on one serial queue: a pass that
 * took longer than the time between them would otherwise run beside the next, and both could replace
 * the same method, the second taking the first's hook for the original. */
static void
watchdogs_off_later(void *context)
{
	(void)context;
	watchdogs_off();
	snapshot_timeouts_longer();
	render_timeouts_longer();
}

/*
 * Generic PosterKit extension 3-second idle-pause + occlusion & 120 Hz scroll suspend.
 *
 * Dynamic iOS 27 PosterKit wallpapers (Mercury Liquid Glass, Astronomy/Aegir, Weather,
 * Kaleidoscope, Pride, Unity, Emoji, Gradient, etc.) render continuously on GPU Ring 1
 * even on an untouched Home Screen (burning 450-800 mW idle) and compete with backboardd
 * during 120 Hz App Library / Control Center scrolling (causing Gen8 Ring-1 preemptions).
 *
 * Using purely generic Apple framework hooks (CADisplayLink, UIScreen, CALayer,
 * CAMetalLayer, MTKView, and PRRenderer — zero wallpaper-specific class names), this
 * subsystem pauses rendering when:
 *   1. PRRenderer scene is occluded / resigned / backgrounded (immediate pause),
 *   2. User has not touched the screen for > 3000 ms (after initial wake window), or
 *   3. Sustained high-rate UI scrolling is active (kern.hakios.frame_age_ms < 40 ms
 *      immediately, or < 120 ms for >= 2 ticks), resuming cleanly once scrolling settles.
 *
 * Freshly launched extensions (including Wallpaper snapshot mode) always complete their
 * initial POSTER_MIN_INITIAL_DRAWS Metal frames (bounded by POSTER_METAL_INIT_MAX_MS,
 * or POSTER_NON_METAL_GRACE_MS for non-Metal posters) before idle-3s or scroll-suspend
 * suppresses them.
 *
 * Opt-out for A/B testing: boot-arg poster_idle_pause=0 or env POSTER_IDLE_PAUSE=0.
 */
#define POSTER_MAX_LINKS               16u
#define POSTER_MIN_INITIAL_DRAWS       4u
#define POSTER_NON_METAL_GRACE_MS      4000u
#define POSTER_METAL_INIT_MAX_MS       20000u
#define POSTER_IDLE_PAUSE_MS           3000u
#define POSTER_SCROLL_AGE_MS           120u
#define POSTER_SCROLL_INSTANT_AGE_MS   40u
#define POSTER_SCROLL_RESUME_MS        1500u
#define POSTER_POLL_FAST_MS            100u   /* while unpaused: detect scroll within ~100-200 ms */
#define POSTER_POLL_SLOW_MS            250u   /* while paused: low-overhead wake/idle check */
#define HAKIOS_PARAM_ACTIVITY_AGES     0x484b0001u
#define HAKIOS_GPU_SEL_GET_PARAM       0x40u

extern id objc_storeWeak(id *location, id obj);
extern id objc_loadWeakRetained(id *location);
extern void objc_destroyWeak(id *location);
extern void objc_release(id obj);

struct poster_link_entry {
	id link;                /* ObjC runtime weak reference via objc_storeWeak/objc_loadWeakRetained */
	bool app_paused;        /* what the extension itself requested via -setPaused: */
	uint64_t link_gen;      /* incremented on every poster_dl_set_paused() call */
};

struct poster_release_buf {
	id objs[POSTER_MAX_LINKS * 3u];
	unsigned count;
};

static os_unfair_lock poster_lock = OS_UNFAIR_LOCK_INIT;
static os_unfair_lock poster_gpu_lock = OS_UNFAIR_LOCK_INIT;
static os_unfair_lock poster_timer_lock = OS_UNFAIR_LOCK_INIT;
static struct poster_link_entry poster_links[POSTER_MAX_LINKS];
static unsigned poster_link_count;
static bool poster_occluded;
static bool poster_paused_by_us;
static uint64_t poster_pause_gen;
static bool poster_saw_metal_layer;
static uint32_t poster_draws_done;
static uint32_t poster_draw_skips;
static uint64_t poster_init_ms;
static uint64_t poster_wake_ms;
static bool poster_first_dl_seen;
static uint32_t poster_prev_touch_age_ms = 0xffffffffu;
static unsigned poster_scroll_streak;
static bool poster_scroll_suspended;
static dispatch_source_t poster_timer;
static bool poster_timer_fast;
static bool poster_diag_claimed;
static bool poster_diag_ready;
static bool poster_diag_logged;
static char poster_diag_line[192];
static uint32_t poster_transition_logs;
static Class poster_metal_layer_cls;

typedef id (*poster_dl_create_fn)(id, SEL, id, SEL);
typedef void (*poster_dl_add_fn)(id, SEL, id, id);
typedef bool (*poster_dl_is_paused_fn)(id, SEL);
typedef void (*poster_dl_set_paused_fn)(id, SEL, bool);
typedef void (*poster_void_fn)(id, SEL);
typedef id (*poster_id_fn)(id, SEL);
typedef void (*poster_set_id_fn)(id, SEL, id);
typedef void (*poster_scene_fn)(id, SEL, id);

static poster_dl_create_fn orig_dl_create;
static poster_dl_create_fn orig_screen_dl_create;
static poster_dl_add_fn orig_dl_add;
static poster_dl_is_paused_fn orig_dl_is_paused;
static poster_dl_set_paused_fn orig_dl_set_paused;
static poster_void_fn orig_dl_invalidate;
static poster_set_id_fn orig_metal_set_device;
static poster_id_fn orig_next_drawable;
static poster_void_fn orig_layer_display;
static poster_void_fn orig_metal_layer_display;
static poster_void_fn orig_mtk_draw;
static poster_scene_fn orig_pr_became_active;
static poster_scene_fn orig_pr_resign_active;
static poster_scene_fn orig_pr_enter_bg;
static poster_scene_fn orig_pr_enter_fg;

static const char *
poster_prog_name(void)
{
	const char *p = getprogname();

	return (p != NULL && p[0] != '\0') ? p : "unknown";
}

static bool
poster_is_kind_of(id obj, Class target)
{
	if (obj == nil || target == Nil) {
		return false;
	}
	for (Class c = object_getClass(obj); c != Nil; c = class_getSuperclass(c)) {
		if (c == target) {
			return true;
		}
	}
	return false;
}

static void
poster_release_defer(struct poster_release_buf *buf, id obj)
{
	if (obj == nil) {
		return;
	}
	if (buf != NULL && buf->count < (POSTER_MAX_LINKS * 3u)) {
		buf->objs[buf->count++] = obj;
		return;
	}
	/* Should be unreachable given POSTER_MAX_LINKS bound; fall back safely. */
	objc_release(obj);
}

static void
poster_release_flush(struct poster_release_buf *buf)
{
	for (unsigned i = 0; i < buf->count; i++) {
		objc_release(buf->objs[i]);
	}
	buf->count = 0;
}

static uint64_t
poster_now_ms(void)
{
	static dispatch_once_t once;
	static mach_timebase_info_data_t tb;

	dispatch_once(&once, ^{
		if (mach_timebase_info(&tb) != KERN_SUCCESS || tb.denom == 0) {
			tb.numer = 1;
			tb.denom = 1;
		}
	});
	uint64_t t = mach_absolute_time();
	return (t / 1000000ULL) * tb.numer / tb.denom;
}

static bool
poster_initial_ready(uint64_t now)
{
	if (__atomic_load_n(&poster_draws_done, __ATOMIC_ACQUIRE) >= POSTER_MIN_INITIAL_DRAWS) {
		return true;
	}
	uint64_t grace = __atomic_load_n(&poster_saw_metal_layer, __ATOMIC_ACQUIRE) ?
	    POSTER_METAL_INIT_MAX_MS : POSTER_NON_METAL_GRACE_MS;
	uint64_t start = __atomic_load_n(&poster_init_ms, __ATOMIC_ACQUIRE);
	return now >= start && (now - start) >= grace;
}

static void
poster_log_once_suppress(const char *hook_name)
{
	char line[192];

	snprintf(line, sizeof(line), "hakios: PosterIdle[%s]: suppressed %s while paused\n",
	    poster_prog_name(), hook_name);
	say(line);
}

static bool
poster_read_sysctl_u32(const char *name, uint32_t *out, int *err_out)
{
	uint32_t val = 0;
	size_t len = sizeof(val);

	errno = 0;
	if (out == NULL || sysctlbyname(name, &val, &len, NULL, 0) != 0 || len != sizeof(val)) {
		if (err_out != NULL) {
			*err_out = errno;
		}
		return false;
	}
	*out = val;
	return true;
}

struct hakios_msm_param {
	uint32_t pipe, param;
	uint64_t value;
	uint32_t len, pad;
};

typedef CFMutableDictionaryRef (*io_service_matching_fn)(const char *);
typedef mach_port_t (*io_service_get_matching_fn)(mach_port_t, CFDictionaryRef);
typedef kern_return_t (*io_service_open_fn)(mach_port_t, task_port_t, uint32_t, mach_port_t *);
typedef kern_return_t (*io_connect_struct_fn)(mach_port_t, uint32_t, const void *, size_t, void *, size_t *);
typedef kern_return_t (*io_object_release_fn)(mach_port_t);
typedef kern_return_t (*io_service_close_fn)(mach_port_t);

static bool
poster_read_gpu_activity_ages(uint32_t *touch_age, uint32_t *frame_age)
{
	static bool iokit_probed;
	static io_service_matching_fn fn_matching;
	static io_service_get_matching_fn fn_get_matching;
	static io_service_open_fn fn_open;
	static io_connect_struct_fn fn_call_struct;
	static io_object_release_fn fn_release;
	static io_service_close_fn fn_close;
	static mach_port_t gpu_conn;
	struct hakios_msm_param in, out;
	size_t out_size = sizeof(out);
	kern_return_t kr;

	os_unfair_lock_lock(&poster_gpu_lock);
	if (!iokit_probed) {
		iokit_probed = true;
		void *h = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_LAZY);
		if (h != NULL) {
			fn_matching = (io_service_matching_fn)dlsym(h, "IOServiceMatching");
			fn_get_matching = (io_service_get_matching_fn)dlsym(h, "IOServiceGetMatchingService");
			fn_open = (io_service_open_fn)dlsym(h, "IOServiceOpen");
			fn_call_struct = (io_connect_struct_fn)dlsym(h, "IOConnectCallStructMethod");
			fn_release = (io_object_release_fn)dlsym(h, "IOObjectRelease");
			fn_close = (io_service_close_fn)dlsym(h, "IOServiceClose");
		}
	}
	if (fn_matching == NULL || fn_get_matching == NULL || fn_open == NULL ||
	    fn_call_struct == NULL || fn_release == NULL) {
		os_unfair_lock_unlock(&poster_gpu_lock);
		return false;
	}
	if (gpu_conn == MACH_PORT_NULL) {
		CFDictionaryRef match = (CFDictionaryRef)fn_matching("HakiosGPU");
		if (match != NULL) {
			mach_port_t svc = fn_get_matching(0, match);
			if (svc != MACH_PORT_NULL) {
				if (fn_open(svc, mach_task_self(), 0, &gpu_conn) != KERN_SUCCESS) {
					gpu_conn = MACH_PORT_NULL;
				}
				fn_release(svc);
			}
		}
	}
	if (gpu_conn == MACH_PORT_NULL) {
		os_unfair_lock_unlock(&poster_gpu_lock);
		return false;
	}
	memset(&in, 0, sizeof(in));
	memset(&out, 0, sizeof(out));
	in.param = HAKIOS_PARAM_ACTIVITY_AGES;
	kr = fn_call_struct(gpu_conn, HAKIOS_GPU_SEL_GET_PARAM, &in, sizeof(in), &out, &out_size);
	if (kr != KERN_SUCCESS || out_size < sizeof(out)) {
		if (fn_close != NULL) {
			fn_close(gpu_conn);
		}
		gpu_conn = MACH_PORT_NULL;
		os_unfair_lock_unlock(&poster_gpu_lock);
		return false;
	}
	os_unfair_lock_unlock(&poster_gpu_lock);
	if (touch_age != NULL) {
		*touch_age = (uint32_t)(out.value >> 32);
	}
	if (frame_age != NULL) {
		*frame_age = (uint32_t)(out.value & 0xffffffffu);
	}
	return true;
}

static void
poster_read_activity_ages(uint32_t *touch_age, uint32_t *frame_age, bool *touch_ok, bool *frame_ok, bool log_diag)
{
	uint32_t t = 0xffffffffu, f = 0xffffffffu;
	int t_err = 0, f_err = 0;
	bool tok = poster_read_sysctl_u32("kern.hakios.touch_age_ms", &t, &t_err);
	bool fok = poster_read_sysctl_u32("kern.hakios.frame_age_ms", &f, &f_err);
	const char *source = "sysctl";

	if (!tok || !fok) {
		uint32_t gt = 0xffffffffu, gf = 0xffffffffu;
		if (poster_read_gpu_activity_ages(&gt, &gf)) {
			if (!tok) {
				t = gt;
				tok = true;
			}
			if (!fok) {
				f = gf;
				fok = true;
			}
			source = "gpu-param";
		} else {
			source = (tok || fok) ? "sysctl-partial" : "failed";
		}
	}
	if (touch_age != NULL) {
		*touch_age = t;
	}
	if (frame_age != NULL) {
		*frame_age = f;
	}
	if (touch_ok != NULL) {
		*touch_ok = tok;
	}
	if (frame_ok != NULL) {
		*frame_ok = fok;
	}
	if (log_diag && !__atomic_exchange_n(&poster_diag_claimed, true, __ATOMIC_ACQ_REL)) {
		snprintf(poster_diag_line, sizeof(poster_diag_line),
		    "hakios: PosterIdle[%s]: activity source=%s touch_age=%u frame_age=%u (sysctl_errno=%d/%d)\n",
		    poster_prog_name(), source, t, f, t_err, f_err);
		__atomic_store_n(&poster_diag_ready, true, __ATOMIC_RELEASE);
	}
}

/* Move weak slot src into dst without bitwise copying a registered libobjc weak pointer. */
static void
poster_move_slot_locked(unsigned dst, unsigned src, struct poster_release_buf *rel)
{
	if (dst == src) {
		return;
	}
	id live = objc_loadWeakRetained(&poster_links[src].link);
	bool app_paused = poster_links[src].app_paused;
	uint64_t link_gen = poster_links[src].link_gen;

	objc_destroyWeak(&poster_links[src].link);
	poster_links[src].app_paused = false;
	poster_links[src].link_gen = 0;
	objc_storeWeak(&poster_links[dst].link, live);
	poster_links[dst].app_paused = app_paused;
	poster_links[dst].link_gen = link_gen;
	poster_release_defer(rel, live);
}

/* Prune dead (deallocated) weak slots; caller holds poster_lock and flushes rel after unlock. */
static void
poster_prune_links_locked(struct poster_release_buf *rel)
{
	unsigned i = 0;

	while (i < poster_link_count) {
		id live = objc_loadWeakRetained(&poster_links[i].link);
		if (live == nil) {
			unsigned last = --poster_link_count;
			if (i < last) {
				poster_move_slot_locked(i, last, rel);
			} else {
				objc_destroyWeak(&poster_links[i].link);
				poster_links[i].app_paused = false;
				poster_links[i].link_gen = 0;
			}
			continue;
		}
		poster_release_defer(rel, live);
		i++;
	}
}

/*
 * Track a CADisplayLink via a libobjc weak slot (zero retain cycles, zero UAF on dealloc).
 * When update_existing is false (e.g. -addToRunLoop:forMode:), an already-tracked link keeps
 * its recorded app_paused state rather than overwriting it. When bump_gen is true
 * (poster_dl_set_paused()), increments link_gen so any in-flight async pause batch is fenced.
 */
static void
poster_track_link_locked(id link, bool app_paused, bool update_existing, bool bump_gen,
    struct poster_release_buf *rel)
{
	if (link == nil) {
		return;
	}
	poster_prune_links_locked(rel);
	for (unsigned i = 0; i < poster_link_count; i++) {
		id live = objc_loadWeakRetained(&poster_links[i].link);
		bool match = (live == link);
		poster_release_defer(rel, live);
		if (match) {
			if (update_existing) {
				poster_links[i].app_paused = app_paused;
			}
			if (bump_gen) {
				poster_links[i].link_gen++;
			}
			return;
		}
	}
	if (poster_link_count < POSTER_MAX_LINKS) {
		unsigned idx = poster_link_count++;
		poster_links[idx].link = nil;
		objc_storeWeak(&poster_links[idx].link, link);
		poster_links[idx].app_paused = app_paused;
		poster_links[idx].link_gen = bump_gen ? 1u : 0u;
	}
}

static void
poster_untrack_link_locked(id link, struct poster_release_buf *rel)
{
	unsigned i = 0;

	while (i < poster_link_count) {
		id live = objc_loadWeakRetained(&poster_links[i].link);
		bool remove = (live == nil || live == link);
		poster_release_defer(rel, live);
		if (remove) {
			unsigned last = --poster_link_count;
			if (i < last) {
				poster_move_slot_locked(i, last, rel);
			} else {
				objc_destroyWeak(&poster_links[i].link);
				poster_links[i].app_paused = false;
				poster_links[i].link_gen = 0;
			}
			if (live == link) {
				return;
			}
			continue;
		}
		i++;
	}
}

static void
poster_update_timer_cadence(bool paused)
{
	bool want_fast = !paused;

	os_unfair_lock_lock(&poster_timer_lock);
	if (poster_timer == NULL || poster_timer_fast == want_fast) {
		os_unfair_lock_unlock(&poster_timer_lock);
		return;
	}
	poster_timer_fast = want_fast;
	uint64_t interval_ms = want_fast ? POSTER_POLL_FAST_MS : POSTER_POLL_SLOW_MS;
	uint64_t leeway_ms = want_fast ? 15u : 25u;
	dispatch_source_set_timer(poster_timer,
	    dispatch_time(DISPATCH_TIME_NOW, (int64_t)(interval_ms * NSEC_PER_MSEC)),
	    interval_ms * NSEC_PER_MSEC, leeway_ms * NSEC_PER_MSEC);
	os_unfair_lock_unlock(&poster_timer_lock);
}

struct poster_pause_batch {
	poster_dl_set_paused_fn set_paused;
	uint64_t gen;
	id targets[POSTER_MAX_LINKS];
	uint64_t link_gens[POSTER_MAX_LINKS];
	bool states[POSTER_MAX_LINKS];
	unsigned count;
};

static void
poster_apply_pause_main(void *ctx)
{
	struct poster_pause_batch *batch = (struct poster_pause_batch *)ctx;
	SEL sel = sel_registerName("setPaused:");
	bool eligible[POSTER_MAX_LINKS];
	struct poster_release_buf rel = { .count = 0 };
	id live_links[POSTER_MAX_LINKS];
	bool live_app_paused[POSTER_MAX_LINKS];
	uint64_t live_gens[POSTER_MAX_LINKS];
	unsigned live_count = 0;

	memset(eligible, 0, sizeof(eligible));

	os_unfair_lock_lock(&poster_lock);
	if (batch->gen == __atomic_load_n(&poster_pause_gen, __ATOMIC_ACQUIRE)) {
		for (unsigned j = 0; j < poster_link_count && j < POSTER_MAX_LINKS; j++) {
			id live = objc_loadWeakRetained(&poster_links[j].link);
			if (live != nil) {
				live_links[live_count] = live;
				live_app_paused[live_count] = poster_links[j].app_paused;
				live_gens[live_count] = poster_links[j].link_gen;
				live_count++;
				poster_release_defer(&rel, live);
			}
		}
		for (unsigned i = 0; i < batch->count && i < POSTER_MAX_LINKS; i++) {
			for (unsigned j = 0; j < live_count; j++) {
				if (live_links[j] == batch->targets[i]) {
					if (live_gens[j] == batch->link_gens[i] &&
					    (batch->states[i] || !live_app_paused[j])) {
						eligible[i] = true;
					}
					break;
				}
			}
		}
	}
	os_unfair_lock_unlock(&poster_lock);
	poster_release_flush(&rel);

	for (unsigned i = 0; i < batch->count && i < POSTER_MAX_LINKS; i++) {
		if (eligible[i]) {
			batch->set_paused(batch->targets[i], sel, batch->states[i]);
		}
		objc_release(batch->targets[i]);
	}
	free(batch);
}

static void
poster_apply_pause(bool should_pause, const char *reason)
{
	poster_dl_set_paused_fn set_paused = __atomic_load_n(&orig_dl_set_paused, __ATOMIC_ACQUIRE);
	struct poster_pause_batch *batch = NULL;
	struct poster_release_buf rel = { .count = 0 };
	unsigned n = 0, total_links = 0;
	bool changed = false;

	if (set_paused != NULL) {
		batch = (struct poster_pause_batch *)calloc(1, sizeof(*batch));
		if (batch == NULL) {
			return;
		}
		batch->set_paused = set_paused;
	}

	os_unfair_lock_lock(&poster_lock);
	poster_prune_links_locked(&rel);
	total_links = poster_link_count;
	if (should_pause != __atomic_load_n(&poster_paused_by_us, __ATOMIC_RELAXED)) {
		__atomic_store_n(&poster_paused_by_us, should_pause, __ATOMIC_RELEASE);
		uint64_t gen = __atomic_add_fetch(&poster_pause_gen, 1u, __ATOMIC_RELEASE);
		changed = true;
		if (batch != NULL) {
			batch->gen = gen;
			for (unsigned i = 0; i < poster_link_count && n < POSTER_MAX_LINKS; i++) {
				if (!should_pause && poster_links[i].app_paused) {
					continue;
				}
				id live = objc_loadWeakRetained(&poster_links[i].link);
				if (live != nil) {
					batch->targets[n] = live;
					batch->link_gens[n] = poster_links[i].link_gen;
					batch->states[n] = should_pause;
					n++;
				}
			}
			batch->count = n;
		}
	}
	os_unfair_lock_unlock(&poster_lock);
	poster_release_flush(&rel);

	if (changed) {
		poster_update_timer_cadence(should_pause);
		if (__atomic_load_n(&poster_diag_ready, __ATOMIC_ACQUIRE) &&
		    !__atomic_exchange_n(&poster_diag_logged, true, __ATOMIC_ACQ_REL)) {
			say(poster_diag_line);
		}
		if (reason != NULL &&
		    __atomic_fetch_add(&poster_transition_logs, 1u, __ATOMIC_RELAXED) < 16u) {
			char line[192];
			snprintf(line, sizeof(line),
			    "hakios: PosterIdle[%s]: %s %u/%u CADisplayLink(s) (%s, draws=%u, skips=%u)\n",
			    poster_prog_name(), should_pause ? "paused" : "resumed", n, total_links, reason,
			    __atomic_load_n(&poster_draws_done, __ATOMIC_RELAXED),
			    __atomic_load_n(&poster_draw_skips, __ATOMIC_RELAXED));
			say(line);
		}
	}
	if (batch != NULL) {
		if (changed && n > 0) {
			dispatch_async_f(dispatch_get_main_queue(), batch, poster_apply_pause_main);
		} else {
			for (unsigned i = 0; i < n; i++) {
				objc_release(batch->targets[i]);
			}
			free(batch);
		}
	}
}

static id
poster_dl_create(id self, SEL selector, id target, SEL sel)
{
	id link = __atomic_load_n(&orig_dl_create, __ATOMIC_ACQUIRE)(self, selector, target, sel);

	if (link != nil) {
		struct poster_release_buf rel = { .count = 0 };
		os_unfair_lock_lock(&poster_lock);
		if (!poster_first_dl_seen) {
			poster_first_dl_seen = true;
			if (__atomic_load_n(&poster_draws_done, __ATOMIC_ACQUIRE) == 0) {
				poster_wake_ms = poster_now_ms();
			}
		}
		poster_track_link_locked(link, false, true, false, &rel);
		os_unfair_lock_unlock(&poster_lock);
		poster_release_flush(&rel);
	}
	return link;
}

static id
poster_screen_dl_create(id self, SEL selector, id target, SEL sel)
{
	id link = __atomic_load_n(&orig_screen_dl_create, __ATOMIC_ACQUIRE)(self, selector, target, sel);

	if (link != nil) {
		struct poster_release_buf rel = { .count = 0 };
		os_unfair_lock_lock(&poster_lock);
		if (!poster_first_dl_seen) {
			poster_first_dl_seen = true;
			if (__atomic_load_n(&poster_draws_done, __ATOMIC_ACQUIRE) == 0) {
				poster_wake_ms = poster_now_ms();
			}
		}
		poster_track_link_locked(link, false, true, false, &rel);
		os_unfair_lock_unlock(&poster_lock);
		poster_release_flush(&rel);
	}
	return link;
}

/*
 * Generic -[CAMetalLayer setDevice:] hook:
 * Marks this extension as a Metal poster when a non-nil MTLDevice is configured on its
 * CAMetalLayer, before initial cold shader compilation delays the first -nextDrawable /
 * -display (bounded by POSTER_METAL_INIT_MAX_MS in poster_initial_ready()).
 */
static void
poster_metal_set_device(id self, SEL selector, id device)
{
	if (device != nil) {
		__atomic_store_n(&poster_saw_metal_layer, true, __ATOMIC_RELEASE);
	}
	__atomic_load_n(&orig_metal_set_device, __ATOMIC_ACQUIRE)(self, selector, device);
}

/*
 * Generic -[CAMetalLayer nextDrawable] gate:
 * Tracks completion of the initial POSTER_MIN_INITIAL_DRAWS Metal frames and cleanly returns
 * nil while paused (standard Apple nullable contract tolerated by Swift guard-let, MTKView,
 * and CLKUIMetalQuadView without crashing), keeping the last IOSurface visually intact.
 */
static id
poster_next_drawable(id self, SEL selector)
{
	__atomic_store_n(&poster_saw_metal_layer, true, __ATOMIC_RELEASE);
	uint32_t done = __atomic_load_n(&poster_draws_done, __ATOMIC_ACQUIRE);

	if (done >= POSTER_MIN_INITIAL_DRAWS &&
	    __atomic_load_n(&poster_paused_by_us, __ATOMIC_ACQUIRE)) {
		uint32_t skips = __atomic_add_fetch(&poster_draw_skips, 1u, __ATOMIC_RELAXED);
		if (skips == 1u) {
			poster_log_once_suppress("CAMetalLayer nextDrawable");
		}
		return nil;
	}
	id drawable = __atomic_load_n(&orig_next_drawable, __ATOMIC_ACQUIRE)(self, selector);
	if (drawable != nil && done < POSTER_MIN_INITIAL_DRAWS) {
		__atomic_add_fetch(&poster_draws_done, 1u, __ATOMIC_RELEASE);
	}
	return drawable;
}

/*
 * Generic -[CALayer display] gate for CAMetalLayer instances:
 * Intercepts setNeedsDisplay -> -[CALayer display] BEFORE delegate -[... displayLayer:] runs,
 * eliminating per-frame CPU setup (e.g. parallax/environment timer updates) and GPU submits
 * while preserving the existing CAMetalLayer IOSurface visually intact.
 */
static void
poster_layer_display(id self, SEL selector)
{
	Class metal_cls = __atomic_load_n(&poster_metal_layer_cls, __ATOMIC_ACQUIRE);

	if (metal_cls != Nil && poster_is_kind_of(self, metal_cls)) {
		__atomic_store_n(&poster_saw_metal_layer, true, __ATOMIC_RELEASE);
		if (__atomic_load_n(&poster_draws_done, __ATOMIC_ACQUIRE) >= POSTER_MIN_INITIAL_DRAWS &&
		    __atomic_load_n(&poster_paused_by_us, __ATOMIC_ACQUIRE)) {
			uint32_t skips = __atomic_add_fetch(&poster_draw_skips, 1u, __ATOMIC_RELAXED);
			if (skips == 1u) {
				poster_log_once_suppress("CALayer display");
			}
			return;
		}
	}
	__atomic_load_n(&orig_layer_display, __ATOMIC_ACQUIRE)(self, selector);
}

static void
poster_metal_layer_display(id self, SEL selector)
{
	__atomic_store_n(&poster_saw_metal_layer, true, __ATOMIC_RELEASE);
	if (__atomic_load_n(&poster_draws_done, __ATOMIC_ACQUIRE) >= POSTER_MIN_INITIAL_DRAWS &&
	    __atomic_load_n(&poster_paused_by_us, __ATOMIC_ACQUIRE)) {
		uint32_t skips = __atomic_add_fetch(&poster_draw_skips, 1u, __ATOMIC_RELAXED);
		if (skips == 1u) {
			poster_log_once_suppress("CAMetalLayer display");
		}
		return;
	}
	__atomic_load_n(&orig_metal_layer_display, __ATOMIC_ACQUIRE)(self, selector);
}

/* Generic -[MTKView draw] gate when MetalKit is loaded in the poster extension. */
static void
poster_mtk_draw(id self, SEL selector)
{
	__atomic_store_n(&poster_saw_metal_layer, true, __ATOMIC_RELEASE);
	if (__atomic_load_n(&poster_draws_done, __ATOMIC_ACQUIRE) >= POSTER_MIN_INITIAL_DRAWS &&
	    __atomic_load_n(&poster_paused_by_us, __ATOMIC_ACQUIRE)) {
		uint32_t skips = __atomic_add_fetch(&poster_draw_skips, 1u, __ATOMIC_RELAXED);
		if (skips == 1u) {
			poster_log_once_suppress("MTKView draw");
		}
		return;
	}
	__atomic_load_n(&orig_mtk_draw, __ATOMIC_ACQUIRE)(self, selector);
}

static void
poster_dl_add(id self, SEL selector, id runloop, id mode)
{
	poster_dl_is_paused_fn is_paused_fn = __atomic_load_n(&orig_dl_is_paused, __ATOMIC_ACQUIRE);
	bool cur_paused = (is_paused_fn != NULL) ? is_paused_fn(self, sel_registerName("isPaused")) : false;
	bool already_paused = false;
	struct poster_release_buf rel = { .count = 0 };

	os_unfair_lock_lock(&poster_lock);
	poster_track_link_locked(self, cur_paused, false, false, &rel);
	already_paused = __atomic_load_n(&poster_paused_by_us, __ATOMIC_RELAXED);
	os_unfair_lock_unlock(&poster_lock);
	poster_release_flush(&rel);

	__atomic_load_n(&orig_dl_add, __ATOMIC_ACQUIRE)(self, selector, runloop, mode);
	if (already_paused && !cur_paused && poster_initial_ready(poster_now_ms())) {
		poster_dl_set_paused_fn set_paused = __atomic_load_n(&orig_dl_set_paused, __ATOMIC_ACQUIRE);
		if (set_paused != NULL) {
			set_paused(self, sel_registerName("setPaused:"), true);
		}
	}
}

static void
poster_dl_set_paused(id self, SEL selector, bool paused)
{
	bool effective = paused;
	struct poster_release_buf rel = { .count = 0 };

	os_unfair_lock_lock(&poster_lock);
	poster_track_link_locked(self, paused, true, true, &rel);
	/* NEVER reset poster_wake_ms here: extensions call [link setPaused:NO] while running,
	 * which would starve idle-3s indefinitely. */
	if (!paused &&
	    (poster_occluded ||
	     ((poster_scroll_suspended || __atomic_load_n(&poster_paused_by_us, __ATOMIC_RELAXED)) &&
	      poster_initial_ready(poster_now_ms())))) {
		effective = true;
	}
	os_unfair_lock_unlock(&poster_lock);
	poster_release_flush(&rel);
	__atomic_load_n(&orig_dl_set_paused, __ATOMIC_ACQUIRE)(self, selector, effective);
}

static void
poster_dl_invalidate(id self, SEL selector)
{
	struct poster_release_buf rel = { .count = 0 };

	os_unfair_lock_lock(&poster_lock);
	poster_untrack_link_locked(self, &rel);
	os_unfair_lock_unlock(&poster_lock);
	poster_release_flush(&rel);
	__atomic_load_n(&orig_dl_invalidate, __ATOMIC_ACQUIRE)(self, selector);
}

static void
poster_scene_activate(const char *reason)
{
	uint64_t now = poster_now_ms();
	uint32_t touch_age = 0xffffffffu, frame_age = 0xffffffffu;
	bool touch_ok = false, frame_ok = false;

	poster_read_activity_ages(&touch_age, &frame_age, &touch_ok, &frame_ok, false);
	bool scrolling_now = frame_ok && (frame_age < POSTER_SCROLL_AGE_MS);
	bool ready = poster_initial_ready(now);

	os_unfair_lock_lock(&poster_lock);
	poster_occluded = false;
	poster_wake_ms = now;
	if (scrolling_now) {
		/* Do not let scene-foreground/active override an active scroll burst. */
		poster_scroll_suspended = true;
		if (poster_scroll_streak < 2) {
			poster_scroll_streak = 2;
		}
	} else {
		poster_scroll_suspended = false;
		poster_scroll_streak = 0;
	}
	os_unfair_lock_unlock(&poster_lock);
	if (scrolling_now && ready) {
		poster_apply_pause(true, "scroll-suspend");
	} else {
		poster_apply_pause(false, reason);
	}
}

static void
poster_pr_became_active(id self, SEL selector, id scene)
{
	poster_scene_activate("scene-active");
	__atomic_load_n(&orig_pr_became_active, __ATOMIC_ACQUIRE)(self, selector, scene);
}

static void
poster_pr_enter_fg(id self, SEL selector, id scene)
{
	poster_scene_activate("scene-foreground");
	__atomic_load_n(&orig_pr_enter_fg, __ATOMIC_ACQUIRE)(self, selector, scene);
}

static void
poster_pr_resign_active(id self, SEL selector, id scene)
{
	os_unfair_lock_lock(&poster_lock);
	poster_occluded = true;
	os_unfair_lock_unlock(&poster_lock);
	poster_apply_pause(true, "scene-resign");
	__atomic_load_n(&orig_pr_resign_active, __ATOMIC_ACQUIRE)(self, selector, scene);
}

static void
poster_pr_enter_bg(id self, SEL selector, id scene)
{
	os_unfair_lock_lock(&poster_lock);
	poster_occluded = true;
	os_unfair_lock_unlock(&poster_lock);
	poster_apply_pause(true, "scene-background");
	__atomic_load_n(&orig_pr_enter_bg, __ATOMIC_ACQUIRE)(self, selector, scene);
}

static void
poster_poll_tick(void)
{
	uint64_t now = poster_now_ms();
	uint32_t touch_age = 0xffffffffu, frame_age = 0xffffffffu;
	bool touch_ok = false, frame_ok = false;
	bool occluded, has_links, scroll_susp;
	uint64_t since_wake;
	struct poster_release_buf rel = { .count = 0 };

	poster_read_activity_ages(&touch_age, &frame_age, &touch_ok, &frame_ok, true);

	os_unfair_lock_lock(&poster_lock);
	poster_prune_links_locked(&rel);
	has_links = poster_link_count > 0;
	occluded = poster_occluded;
	if (touch_ok) {
		/* Advance wake timestamp ONLY on a fresh user touch transition (>= 1000 ms -> < 500 ms). */
		if (poster_prev_touch_age_ms >= 1000u && touch_age < 500u) {
			poster_wake_ms = now;
		}
		poster_prev_touch_age_ms = touch_age;
	}
	since_wake = now >= poster_wake_ms ? now - poster_wake_ms : 0;

	if (!occluded && frame_ok) {
		if (frame_age < POSTER_SCROLL_INSTANT_AGE_MS) {
			poster_scroll_streak = 2;
			poster_scroll_suspended = true;
		} else if (frame_age < POSTER_SCROLL_AGE_MS) {
			if (poster_scroll_streak < 4) {
				poster_scroll_streak++;
			}
			if (poster_scroll_streak >= 2) {
				poster_scroll_suspended = true;
			}
		} else if (frame_age >= POSTER_SCROLL_RESUME_MS) {
			poster_scroll_streak = 0;
			poster_scroll_suspended = false;
		}
	} else {
		poster_scroll_streak = 0;
		poster_scroll_suspended = false;
	}
	scroll_susp = poster_scroll_suspended;
	os_unfair_lock_unlock(&poster_lock);
	poster_release_flush(&rel);

	uint32_t draws_done = __atomic_load_n(&poster_draws_done, __ATOMIC_ACQUIRE);
	if (!has_links && draws_done == 0) {
		return;
	}
	if (occluded) {
		poster_apply_pause(true, "occluded");
		return;
	}
	/* Allow freshly launched extensions (including Wallpaper snapshots) to complete initial
	 * Metal draws (bounded by POSTER_METAL_INIT_MAX_MS, or POSTER_NON_METAL_GRACE_MS for
	 * non-Metal posters) before suppressing. */
	if (!poster_initial_ready(now)) {
		return;
	}
	if (scroll_susp) {
		poster_apply_pause(true, "scroll-suspend");
		return;
	}
	if (touch_ok && since_wake >= POSTER_IDLE_PAUSE_MS && touch_age >= POSTER_IDLE_PAUSE_MS) {
		poster_apply_pause(true, "idle-3s");
		return;
	}
	poster_apply_pause(false, "active");
}

static void
poster_hook_pr_method(Class pr_cls, const char *sel_name, poster_scene_fn *orig_out, IMP replacement)
{
	if (pr_cls == Nil) {
		return;
	}
	Method m = class_getInstanceMethod(pr_cls, sel_registerName(sel_name));
	char types[48] = "";

	if (m == NULL || !types_of(m, types, sizeof(types)) || strcmp(types, "v@:@") != 0) {
		return;
	}
	__atomic_store_n(orig_out, (poster_scene_fn)method_getImplementation(m), __ATOMIC_RELEASE);
	method_setImplementation(m, replacement);
}

static void
poster_idle_pause_init(void)
{
	const char *env = getenv("POSTER_IDLE_PAUSE");
	const char *prog = poster_prog_name();
	char line[256];

	if (boot_arg_given("poster_idle_pause=0") || (env != NULL && strcmp(env, "0") == 0)) {
		snprintf(line, sizeof(line), "hakios: PosterIdle[%s]: idle-pause disabled (poster_idle_pause=0)\n", prog);
		say(line);
		return;
	}

	Class dl = objc_getClass("CADisplayLink");
	Class metal_cls = objc_getClass("CAMetalLayer");
	Class layer_cls = objc_getClass("CALayer");
	Class mtk_cls = objc_getClass("MTKView");

	if (dl == Nil && metal_cls == Nil) {
		snprintf(line, sizeof(line),
		    "hakios: PosterIdle[%s]: CADisplayLink and CAMetalLayer absent; idle-pause skipped\n", prog);
		say(line);
		return;
	}

	uint64_t now = poster_now_ms();
	__atomic_store_n(&poster_init_ms, now, __ATOMIC_RELEASE);
	poster_wake_ms = now;

	bool hooked_dl = false;
	bool hooked_metal = false;
	bool hooked_display = false;
	bool hooked_mtk = false;
	char types[48];

	if (dl != Nil) {
		Method m_create = class_getClassMethod(dl, sel_registerName("displayLinkWithTarget:selector:"));
		Method m_add = class_getInstanceMethod(dl, sel_registerName("addToRunLoop:forMode:"));
		Method m_is_paused = class_getInstanceMethod(dl, sel_registerName("isPaused"));
		Method m_pause = class_getInstanceMethod(dl, sel_registerName("setPaused:"));
		Method m_inv = class_getInstanceMethod(dl, sel_registerName("invalidate"));

		if (m_pause != NULL && m_inv != NULL &&
		    types_of(m_pause, types, sizeof(types)) && (strcmp(types, "v@:B") == 0 || strcmp(types, "v@:c") == 0) &&
		    types_of(m_inv, types, sizeof(types)) && strcmp(types, "v@:") == 0) {
			if (m_is_paused != NULL && types_of(m_is_paused, types, sizeof(types)) &&
			    (strcmp(types, "B@:") == 0 || strcmp(types, "c@:") == 0)) {
				__atomic_store_n(&orig_dl_is_paused,
				    (poster_dl_is_paused_fn)method_getImplementation(m_is_paused), __ATOMIC_RELEASE);
			}
			__atomic_store_n(&orig_dl_set_paused, (poster_dl_set_paused_fn)method_getImplementation(m_pause), __ATOMIC_RELEASE);
			__atomic_store_n(&orig_dl_invalidate, (poster_void_fn)method_getImplementation(m_inv), __ATOMIC_RELEASE);
			method_setImplementation(m_pause, (IMP)poster_dl_set_paused);
			method_setImplementation(m_inv, (IMP)poster_dl_invalidate);
			hooked_dl = true;

			if (m_create != NULL && types_of(m_create, types, sizeof(types)) && strcmp(types, "@@:@:") == 0) {
				__atomic_store_n(&orig_dl_create, (poster_dl_create_fn)method_getImplementation(m_create), __ATOMIC_RELEASE);
				method_setImplementation(m_create, (IMP)poster_dl_create);
			}
			if (m_add != NULL && types_of(m_add, types, sizeof(types)) && strcmp(types, "v@:@@") == 0) {
				__atomic_store_n(&orig_dl_add, (poster_dl_add_fn)method_getImplementation(m_add), __ATOMIC_RELEASE);
				method_setImplementation(m_add, (IMP)poster_dl_add);
			}
		}
	}

	Class screen_cls = objc_getClass("UIScreen");
	if (screen_cls != Nil) {
		Method m_scr_dl = class_getInstanceMethod(screen_cls, sel_registerName("displayLinkWithTarget:selector:"));
		if (m_scr_dl != NULL && types_of(m_scr_dl, types, sizeof(types)) && strcmp(types, "@@:@:") == 0) {
			__atomic_store_n(&orig_screen_dl_create, (poster_dl_create_fn)method_getImplementation(m_scr_dl), __ATOMIC_RELEASE);
			method_setImplementation(m_scr_dl, (IMP)poster_screen_dl_create);
		}
	}

	if (metal_cls != Nil) {
		__atomic_store_n(&poster_metal_layer_cls, metal_cls, __ATOMIC_RELEASE);
		Method m_dev = class_getInstanceMethod(metal_cls, sel_registerName("setDevice:"));
		if (m_dev != NULL && types_of(m_dev, types, sizeof(types)) && strcmp(types, "v@:@") == 0) {
			__atomic_store_n(&orig_metal_set_device, (poster_set_id_fn)method_getImplementation(m_dev), __ATOMIC_RELEASE);
			method_setImplementation(m_dev, (IMP)poster_metal_set_device);
		}
		Method m_nd = class_getInstanceMethod(metal_cls, sel_registerName("nextDrawable"));
		if (m_nd != NULL && types_of(m_nd, types, sizeof(types)) && strcmp(types, "@@:") == 0) {
			__atomic_store_n(&orig_next_drawable, (poster_id_fn)method_getImplementation(m_nd), __ATOMIC_RELEASE);
			method_setImplementation(m_nd, (IMP)poster_next_drawable);
			hooked_metal = true;
		}
		Method m_layer_disp = (layer_cls != Nil) ? class_getInstanceMethod(layer_cls, sel_registerName("display")) : NULL;
		if (m_layer_disp != NULL && types_of(m_layer_disp, types, sizeof(types)) && strcmp(types, "v@:") == 0) {
			__atomic_store_n(&orig_layer_display, (poster_void_fn)method_getImplementation(m_layer_disp), __ATOMIC_RELEASE);
			method_setImplementation(m_layer_disp, (IMP)poster_layer_display);
			hooked_display = true;
		}
		Method m_metal_disp = class_getInstanceMethod(metal_cls, sel_registerName("display"));
		if (m_metal_disp != NULL && m_metal_disp != m_layer_disp &&
		    types_of(m_metal_disp, types, sizeof(types)) && strcmp(types, "v@:") == 0) {
			__atomic_store_n(&orig_metal_layer_display, (poster_void_fn)method_getImplementation(m_metal_disp), __ATOMIC_RELEASE);
			method_setImplementation(m_metal_disp, (IMP)poster_metal_layer_display);
			hooked_display = true;
		}
	}

	if (mtk_cls != Nil) {
		Method m_draw = class_getInstanceMethod(mtk_cls, sel_registerName("draw"));
		if (m_draw != NULL && types_of(m_draw, types, sizeof(types)) && strcmp(types, "v@:") == 0) {
			__atomic_store_n(&orig_mtk_draw, (poster_void_fn)method_getImplementation(m_draw), __ATOMIC_RELEASE);
			method_setImplementation(m_draw, (IMP)poster_mtk_draw);
			hooked_mtk = true;
		}
	}

	if (!hooked_dl && !hooked_metal && !hooked_display && !hooked_mtk) {
		snprintf(line, sizeof(line),
		    "hakios: PosterIdle[%s]: no CADisplayLink/Metal hooks matched; idle-pause skipped\n", prog);
		say(line);
		return;
	}

	Class pr = objc_getClass("PRRenderer");
	poster_hook_pr_method(pr, "sceneDidBecomeActive:", &orig_pr_became_active, (IMP)poster_pr_became_active);
	poster_hook_pr_method(pr, "sceneWillResignActive:", &orig_pr_resign_active, (IMP)poster_pr_resign_active);
	poster_hook_pr_method(pr, "sceneDidEnterBackground:", &orig_pr_enter_bg, (IMP)poster_pr_enter_bg);
	poster_hook_pr_method(pr, "sceneWillEnterForeground:", &orig_pr_enter_fg, (IMP)poster_pr_enter_fg);

	dispatch_queue_t q = dispatch_queue_create("hakios.poster.idle",
	    dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_UTILITY, 0));
	os_unfair_lock_lock(&poster_timer_lock);
	poster_timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, q);
	poster_timer_fast = true;
	dispatch_source_set_timer(poster_timer, dispatch_time(DISPATCH_TIME_NOW, POSTER_POLL_FAST_MS * NSEC_PER_MSEC),
	    POSTER_POLL_FAST_MS * NSEC_PER_MSEC, 15 * NSEC_PER_MSEC);
	dispatch_source_set_event_handler(poster_timer, ^{ poster_poll_tick(); });
	dispatch_resume(poster_timer);
	os_unfair_lock_unlock(&poster_timer_lock);

	snprintf(line, sizeof(line),
	    "hakios: PosterIdle[%s]: 3s idle-pause + occlusion/scroll suspend active (dl=%d metal=%d display=%d mtk=%d; poster_idle_pause=0 to disable)\n",
	    prog, (int)hooked_dl, (int)hooked_metal, (int)hooked_display, (int)hooked_mtk);
	say(line);
}

__attribute__((constructor)) static void
poster_init(void)
{
	const char *prog = getprogname();

	if (prog != NULL && strcmp(prog, "PosterBoard") != 0) {
		if (objc_getClass("PRRenderer") != Nil) {
			poster_idle_pause_init();
		}
		return;
	}
	if (software_metal()) {
		watchdogs_off();
		snapshot_timeouts_longer();
		render_timeouts_longer();
		dispatch_queue_t later = dispatch_queue_create("poster timeouts",
		    dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_UTILITY, 0));
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 3 * NSEC_PER_SEC), later, NULL, watchdogs_off_later);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 30 * NSEC_PER_SEC), later, NULL, watchdogs_off_later);
	}

	/*
	 * With the GPU's Metal (metal=1) Mercury draws: the hero poster stays what iOS 27 gives this device, its own
	 * first wallpaper. poster_collections=1 keeps the collections poster with the default wallpaper instead.
	 */
	if (boot_arg_given("metal=1") && !boot_arg_given("poster_collections=1")) {
		say("hakios: PosterBoard: Metal is here: the hero poster left as iOS 27 has it (poster_collections=1: not)\n");
		return;
	}

	Method initial = method_of("PBFInitialPosterHelper", true, "initialPosterConfigurationsWithModelCoordinatorProvider:role:", "@@:@@");
	Method incoming = method_of("PBFInitialPosterHelper", true, "incomingPosterConfigurationForRole:templatePath:userInfo:", "@@:@@@");
	Method coordinator = method_of("PBFPosterExtensionDataStore", false, "pbf_posterExtensionStoreCoordinatorForProviderIdentifier:error:", "@@:@^@");
	Method static_d = method_of("PBFPosterExtensionStoreCoordinator", false, "staticDescriptorStoreCoordinatorForIdentifier:", "@@:@");
	Method dynamic_d = method_of("PBFPosterExtensionStoreCoordinator", false, "dynamicDescriptorStoreCoordinatorForIdentifier:", "@@:@");
	Method create_d = method_of("PBFPosterExtensionStoreCoordinator", false, "createDynamicDescriptorStoreCoordinatorForIdentifier:role:error:", "@@:@@^@");

	if (!initial || !incoming || !coordinator || !static_d || !dynamic_d || !create_d) {
		say("hakios: PosterBoard: initial poster left alone\n");
		return;
	}
	/* Publish each original IMP with release ordering BEFORE installing the hook so a concurrent caller
	 * entering the hook can never read a NULL original pointer. */
	__atomic_store_n(&original_initial, (passthrough_fn)method_getImplementation(initial), __ATOMIC_RELEASE);
	__atomic_store_n(&original_incoming, (incoming_fn)method_getImplementation(incoming), __ATOMIC_RELEASE);
	__atomic_store_n(&original_coordinator, (coordinator_fn)method_getImplementation(coordinator), __ATOMIC_RELEASE);
	__atomic_store_n(&original_static_descriptor, (descriptor_fn)method_getImplementation(static_d), __ATOMIC_RELEASE);
	__atomic_store_n(&original_dynamic_descriptor, (descriptor_fn)method_getImplementation(dynamic_d), __ATOMIC_RELEASE);
	__atomic_store_n(&original_create_descriptor, (create_descriptor_fn)method_getImplementation(create_d), __ATOMIC_RELEASE);

	method_setImplementation(initial, (IMP)initial_posters);
	method_setImplementation(incoming, (IMP)incoming_poster);
	method_setImplementation(coordinator, (IMP)coordinator_for);
	method_setImplementation(static_d, (IMP)static_descriptor);
	method_setImplementation(dynamic_d, (IMP)dynamic_descriptor);
	method_setImplementation(create_d, (IMP)create_descriptor);
	say("hakios: PosterBoard: a hero poster asked of Mercury becomes the collections poster\n");
}

/*
 * HEIC written as PNG. Ported from lopro104/hakios_kernel_google_sunfish (components/wallpaper/inject_poster.c).
 *
 * PosterBoard saves some of its snapshots as HEIC; this phone has no HEVC encoder
 * (CMPhotoCompressionSessionAddImage: kCMBaseObjectError_UnsupportedOperation, codec 'hvc1'), the write fails, and
 * Settings > Wallpaper showed a grey card. An image destination asked for HEIC/HEIF is made a PNG one instead:
 * CGImageSource finds the format from the bytes, whatever the file is called.
 */
typedef struct CGImageDestination *CGImageDestinationRef;
typedef struct CGDataConsumer *CGDataConsumerRef;
extern CGImageDestinationRef CGImageDestinationCreateWithURL(CFURLRef url, CFStringRef type, size_t count, CFDictionaryRef options);
extern CGImageDestinationRef CGImageDestinationCreateWithData(CFMutableDataRef data, CFStringRef type, size_t count, CFDictionaryRef options);
extern CGImageDestinationRef CGImageDestinationCreateWithDataConsumer(CGDataConsumerRef consumer, CFStringRef type, size_t count,
    CFDictionaryRef options);

static CFStringRef
no_heic(CFStringRef type)
{
	static int said;

	if (type != NULL && (CFEqual(type, CFSTR("public.heic")) || CFEqual(type, CFSTR("public.heics")) ||
	    CFEqual(type, CFSTR("public.heif")) || CFEqual(type, CFSTR("public.avci")))) {
		if (said++ < 4) {
			say("hakios: PosterBoard: a HEIC image written as PNG (no HEVC encoder)\n");
		}
		return CFSTR("public.png");
	}
	return type;
}

static CGImageDestinationRef
png_with_url(CFURLRef url, CFStringRef type, size_t count, CFDictionaryRef options)
{
	return CGImageDestinationCreateWithURL(url, no_heic(type), count, options);
}

static CGImageDestinationRef
png_with_data(CFMutableDataRef data, CFStringRef type, size_t count, CFDictionaryRef options)
{
	return CGImageDestinationCreateWithData(data, no_heic(type), count, options);
}

static CGImageDestinationRef
png_with_consumer(CGDataConsumerRef consumer, CFStringRef type, size_t count, CFDictionaryRef options)
{
	return CGImageDestinationCreateWithDataConsumer(consumer, no_heic(type), count, options);
}

__attribute__((used)) static struct {
	const void *ours, *theirs;
} interposed[] __attribute__((section("__DATA,__interpose"))) = {
	{ (const void *)png_with_url, (const void *)CGImageDestinationCreateWithURL },
	{ (const void *)png_with_data, (const void *)CGImageDestinationCreateWithData },
	{ (const void *)png_with_consumer, (const void *)CGImageDestinationCreateWithDataConsumer },
};
