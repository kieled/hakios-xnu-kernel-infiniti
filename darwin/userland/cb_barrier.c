/*
 * CoreBluetooth / BluetoothManager / ExposureNotification guard (linked into libhakios-statusbar.dylib, which
 * etc/inject.conf gives every application).
 *
 * 1) Active BT controller (kern.hakios.bt_state == 1 or 2):
 *    -[CBXpcConnection _sendBarrier] is bounded to 100 ms so a stalled bluetoothd cannot freeze an app's main thread
 *    going to the background. All other hooked methods forward directly to Apple's original IMPs.
 *
 * 2) Inactive BT controller (kern.hakios.bt_state == 0, 3, -1, or absent):
 *    bluetoothd exits 0 when no "bluetooth" IOService exists, while launchd keeps its 15 MachServices registered and
 *    delivers XPC_ERROR_CONNECTION_INTERRUPTED, triggering infinite respawn storms and Settings -> Bluetooth spinner
 *    hangs across four frameworks:
 *      - CBXpcConnection: _sendBarrier, sendMsg:args:, _checkIn -> no-op; sendSyncMsg:args: -> nil.
 *      - CBController: _activateXPCStart: -> set _bluetoothState = 4 (PoweredOff), fire _activateCompletion(nil) and
 *        _bluetoothStateChangedHandler() without creating XPC; _interrupted -> no-op.
 *      - BluetoothManager: _attach -> return YES (matching MGGetBoolAnswer(@"bluetooth") == NO, so BTSDevicesController
 *        clears PSControlIsLoadingKey and renders Bluetooth Off with zero spinner).
 *      - ENManager: activateWithCompletionHandler: -> dispatch completion(nil) without touching com.apple.ExposureNotification.
 *
 * Boot-arg cb_barrier=1 disables all hooks.
 */
#include <Block.h>
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <errno.h>
#include <fcntl.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

extern id objc_retain(id obj);
extern void objc_release(id obj);
extern int objc_sync_enter(id obj);
extern int objc_sync_exit(id obj);

#define CB_BARRIER_MS 100
#define CB_STATE_POWERED_OFF 4LL

static _Atomic(IMP) orig_send_barrier, orig_send_msg, orig_send_sync_msg, orig_check_in;
static _Atomic(IMP) orig_ctrl_activate, orig_ctrl_interrupted;
static _Atomic(IMP) orig_bm_attach;
static _Atomic(IMP) orig_en_activate;
static _Atomic(IMP) orig_bundle_load, orig_bundle_load_err;

static atomic_bool hooked_send_barrier, hooked_send_msg, hooked_send_sync_msg, hooked_check_in;
static atomic_bool hooked_ctrl_activate, hooked_ctrl_interrupted;
static atomic_bool hooked_bm_attach;
static atomic_bool hooked_en_activate;
static atomic_bool hooked_bundle_load, hooked_bundle_load_err;
static atomic_bool cb_hook_queued;
/* Serializes cb_hook_all() so -[NSBundle load] never returns while a concurrent hook install is mid-flight.
 * Never acquired inside cb_image_added() (which runs under libobjc's runtimeLock). */
static pthread_mutex_t cb_hook_lock = PTHREAD_MUTEX_INITIALIZER;

static atomic_bool cb_stuck;
static atomic_uint cb_cut, cb_inactive_logged;
static atomic_int bt_active_cache = -1; /* -1 unknown/recheck, 0 inactive, 1 active */

static void
cb_say(const char *what)
{
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);

	if (fd >= 0) {
		dprintf(fd, "hakios: corebluetooth %s[%d]: %s\n", getprogname(), getpid(), what);
		close(fd);
	}
}

static bool
boot_arg_given(const char *word)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1;
	size_t n = strlen(word);

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) {
		return false;
	}
	args[size] = '\0';
	for (const char *p = args; (p = strstr(p, word)) != NULL; p += n) {
		if ((p == args || p[-1] == ' ') && (p[n] == ' ' || p[n] == '\0')) {
			return true;
		}
	}
	return false;
}

/* Active iff kern.hakios.bt_state is 1 (bringing up) or 2 (Darwin's).
 * Only terminal states (2 -> 1; 0, 3, -1, ENOENT -> 0) are cached; transient sysctl errors and state == 1 recheck. */
static bool
bt_active(void)
{
	int cached = atomic_load_explicit(&bt_active_cache, memory_order_acquire);
	int state = 0;
	size_t size = sizeof(state);

	if (cached >= 0) {
		return cached != 0;
	}
	if (sysctlbyname("kern.hakios.bt_state", &state, &size, NULL, 0) != 0) {
		if (errno == ENOENT) {
			atomic_store_explicit(&bt_active_cache, 0, memory_order_release);
		}
		return false;
	}
	if (state == 1) {
		return true;
	}
	if (state == 2) {
		atomic_store_explicit(&bt_active_cache, 1, memory_order_release);
		return true;
	}
	if (state == 0 || state == 3 || state == -1) {
		atomic_store_explicit(&bt_active_cache, 0, memory_order_release);
	}
	return false;
}

static void
cb_note_inactive(void)
{
	if (atomic_fetch_add_explicit(&cb_inactive_logged, 1, memory_order_relaxed) == 0) {
		cb_say("Bluetooth controller inactive (kern.hakios.bt_state != 2): short-circuiting XPC");
	}
}

/* ---- CBXpcConnection ---- */

static void
cb_barrier_bounded(id self, SEL sel)
{
	void (*orig)(id, SEL) = (void (*)(id, SEL))atomic_load_explicit(&orig_send_barrier, memory_order_acquire);
	dispatch_semaphore_t done;

	if (!bt_active()) {
		cb_note_inactive();
		return;
	}
	if (atomic_load(&cb_stuck)) {
		return;         /* (the last one still waits: bluetoothd is not answering) */
	}
	done = dispatch_semaphore_create(0);
	if (done == NULL) {
		return;
	}
	atomic_store(&cb_stuck, true);
	CFRetain((CFTypeRef)self);     /* (the connection kept for the queue's call, which may outlive the caller's wait) */
	dispatch_retain(done);
	dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
		orig(self, sel);
		CFRelease((CFTypeRef)self);
		atomic_store(&cb_stuck, false);
		dispatch_semaphore_signal(done);
		dispatch_release(done);
	});
	if (dispatch_semaphore_wait(done, dispatch_time(DISPATCH_TIME_NOW, CB_BARRIER_MS * NSEC_PER_MSEC)) != 0 &&
	    atomic_fetch_add(&cb_cut, 1) == 0) {
		cb_say("a barrier not done in 100 ms, gone on without it (bluetoothd does not answer)");
	}
	dispatch_release(done);
}

static void
cb_send_msg(id self, SEL sel, unsigned short msg, id args)
{
	void (*orig)(id, SEL, unsigned short, id) =
	    (void (*)(id, SEL, unsigned short, id))atomic_load_explicit(&orig_send_msg, memory_order_acquire);

	if (!bt_active()) {
		cb_note_inactive();
		return;
	}
	orig(self, sel, msg, args);
}

static id
cb_send_sync_msg(id self, SEL sel, unsigned short msg, id args)
{
	id (*orig)(id, SEL, unsigned short, id) =
	    (id (*)(id, SEL, unsigned short, id))atomic_load_explicit(&orig_send_sync_msg, memory_order_acquire);

	if (!bt_active()) {
		cb_note_inactive();
		return NULL;
	}
	return orig(self, sel, msg, args);
}

static void
cb_check_in(id self, SEL sel)
{
	void (*orig)(id, SEL) = (void (*)(id, SEL))atomic_load_explicit(&orig_check_in, memory_order_acquire);

	if (!bt_active()) {
		cb_note_inactive();
		return;
	}
	orig(self, sel);
}

/* ---- CBController ---- */

static bool
ivar_offset_with_prefix(Class cls, const char *name, const char *want_prefix, ptrdiff_t *out)
{
	Ivar ivar = class_getInstanceVariable(cls, name);
	const char *enc;
	size_t n;

	if (ivar == NULL) {
		return false;
	}
	enc = ivar_getTypeEncoding(ivar);
	n = strlen(want_prefix);
	if (enc == NULL || strncmp(enc, want_prefix, n) != 0) {
		return false;
	}
	*out = ivar_getOffset(ivar);
	return true;
}

static bool
ivar_is_invalidated(id self, Class cls)
{
	ptrdiff_t off;

	if (ivar_offset_with_prefix(cls, "_invalidateCalled", "B", &off) ||
	    ivar_offset_with_prefix(cls, "_invalidateCalled", "c", &off)) {
		return *(uint8_t *)((char *)self + off) != 0;
	}
	return false;
}

static void
cb_ctrl_activate_xpc_start(id self, SEL sel, bool reinit)
{
	void (*orig)(id, SEL, bool) =
	    (void (*)(id, SEL, bool))atomic_load_explicit(&orig_ctrl_activate, memory_order_acquire);
	Class cls;
	ptrdiff_t off;
	void (^comp)(id) = NULL;
	void (^handler)(void) = NULL;

	if (bt_active()) {
		orig(self, sel, reinit);
		return;
	}
	cb_note_inactive();
	if (self == NULL) {
		return;
	}
	objc_retain(self);
	cls = object_getClass(self);
	if (cls != Nil) {
		objc_sync_enter(self);
		if (ivar_offset_with_prefix(cls, "_bluetoothState", "q", &off)) {
			*(int64_t *)((char *)self + off) = CB_STATE_POWERED_OFF;
		}
		if (ivar_offset_with_prefix(cls, "_activateCompletion", "@?", &off)) {
			id raw_comp = *(id *)((char *)self + off);

			*(id *)((char *)self + off) = NULL;
			if (raw_comp != NULL) {
				comp = (void (^)(id))Block_copy(raw_comp);
				objc_release(raw_comp);
			}
		}
		objc_sync_exit(self);

		if (comp != NULL) {
			comp(NULL);
			Block_release(comp);
		}

		objc_sync_enter(self);
		if (!ivar_is_invalidated(self, cls) &&
		    ivar_offset_with_prefix(cls, "_bluetoothStateChangedHandler", "@?", &off)) {
			id raw_handler = *(id *)((char *)self + off);

			if (raw_handler != NULL) {
				handler = (void (^)(void))Block_copy(raw_handler);
			}
		}
		objc_sync_exit(self);

		if (handler != NULL) {
			handler();
			Block_release(handler);
		}
	}
	objc_release(self);
}

static void
cb_ctrl_interrupted(id self, SEL sel)
{
	void (*orig)(id, SEL) = (void (*)(id, SEL))atomic_load_explicit(&orig_ctrl_interrupted, memory_order_acquire);

	if (bt_active()) {
		orig(self, sel);
		return;
	}
	cb_note_inactive();
}

/* ---- BluetoothManager ---- */

static bool
bm_attach(id self, SEL sel)
{
	bool (*orig)(id, SEL) = (bool (*)(id, SEL))atomic_load_explicit(&orig_bm_attach, memory_order_acquire);

	if (bt_active()) {
		return orig(self, sel);
	}
	cb_note_inactive();
	return true;    /* Matches MGGetBoolAnswer(@"bluetooth") == NO: _available remains 0, no BTSessionAttach */
}

/* ---- ENManager ---- */

static void
en_activate_with_completion(id self, SEL sel, id completion)
{
	void (*orig)(id, SEL, id) = (void (*)(id, SEL, id))atomic_load_explicit(&orig_en_activate, memory_order_acquire);
	dispatch_queue_t queue = NULL;
	Class cls;
	ptrdiff_t off;

	if (bt_active()) {
		orig(self, sel, completion);
		return;
	}
	cb_note_inactive();
	if (completion == NULL) {
		return;
	}
	cls = object_getClass(self);
	if (cls != Nil && ivar_offset_with_prefix(cls, "_dispatchQueue", "@\"", &off)) {
		queue = *(dispatch_queue_t *)((char *)self + off);
	}
	if (queue == NULL) {
		queue = dispatch_get_main_queue();
	}
	void (^copy)(id) = (void (^)(id))Block_copy(completion);

	if (copy == NULL) {
		return;
	}
	objc_retain(self);
	dispatch_async(queue, ^{
		copy(NULL);
		Block_release(copy);
		objc_release(self);
	});
}

/* ---- dynamic hooking ---- */

static void cb_hook_all(void);

static bool
cb_all_hooked(void)
{
	return atomic_load_explicit(&hooked_send_barrier, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_send_msg, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_send_sync_msg, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_check_in, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_ctrl_activate, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_ctrl_interrupted, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_bm_attach, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_en_activate, memory_order_acquire);
}

static bool
nsbundle_load(id self, SEL sel)
{
	bool (*orig)(id, SEL) = (bool (*)(id, SEL))atomic_load_explicit(&orig_bundle_load, memory_order_acquire);
	bool ok = orig(self, sel);

	if (ok && !cb_all_hooked()) {
		cb_hook_all();
	}
	return ok;
}

static bool
nsbundle_load_err(id self, SEL sel, id *err)
{
	bool (*orig)(id, SEL, id *) =
	    (bool (*)(id, SEL, id *))atomic_load_explicit(&orig_bundle_load_err, memory_order_acquire);
	bool ok = orig(self, sel, err);

	if (ok && !cb_all_hooked()) {
		cb_hook_all();
	}
	return ok;
}

/* Normalize an ObjC method type encoding by stripping stack offsets and type qualifiers (e.g. "v28@0:8S16@20" -> "v@:S@"). */
static bool
types_of(Method m, char *out, size_t size)
{
	const char *t = m != NULL ? method_getTypeEncoding(m) : NULL;
	size_t n = 0;

	if (t == NULL || size == 0) {
		return false;
	}
	for (; *t != '\0'; t++) {
		if ((*t < '0' || *t > '9') && strchr("rnNoORV", *t) == NULL) {
			if (n + 1 >= size) {
				return false;
			}
			out[n++] = *t;
		}
	}
	out[n] = '\0';
	return true;
}

/* Return the Method directly owned by cls (not inherited from a superclass) so method_setImplementation
 * cannot mutate a shared superclass method if a future OS release moves the selector. */
static Method
own_instance_method(Class cls, SEL sel)
{
	unsigned int count = 0;
	Method *list = class_copyMethodList(cls, &count);
	Method found = NULL;

	if (list == NULL) {
		return NULL;
	}
	for (unsigned int i = 0; i < count; i++) {
		if (method_getName(list[i]) == sel) {
			found = list[i];
			break;
		}
	}
	free(list);
	return found;
}

/* Must be called with cb_hook_lock held. Marks *done true only after method_setImplementation completes. */
static void
hook_method(Class cls, const char *sel_name, const char *want_types, const char *alt_types,
    atomic_bool *done, _Atomic(IMP) *orig_out, IMP replacement)
{
	Method method;
	char types[32];

	if (atomic_load_explicit(done, memory_order_acquire)) {
		return;
	}
	method = own_instance_method(cls, sel_registerName(sel_name));
	if (method == NULL || !types_of(method, types, sizeof(types))) {
		return;
	}
	if (strcmp(types, want_types) != 0 && (alt_types == NULL || strcmp(types, alt_types) != 0)) {
		return;
	}
	atomic_store_explicit(orig_out, method_getImplementation(method), memory_order_release);
	(void)method_setImplementation(method, replacement);
	atomic_store_explicit(done, true, memory_order_release);
}

static void
cb_hook_all(void)
{
	Class cls;

	pthread_mutex_lock(&cb_hook_lock);
	if ((cls = objc_getClass("CBXpcConnection")) != Nil) {
		hook_method(cls, "_sendBarrier", "v@:", NULL, &hooked_send_barrier, &orig_send_barrier, (IMP)cb_barrier_bounded);
		hook_method(cls, "sendMsg:args:", "v@:S@", NULL, &hooked_send_msg, &orig_send_msg, (IMP)cb_send_msg);
		hook_method(cls, "sendSyncMsg:args:", "@@:S@", NULL, &hooked_send_sync_msg, &orig_send_sync_msg, (IMP)cb_send_sync_msg);
		hook_method(cls, "_checkIn", "v@:", NULL, &hooked_check_in, &orig_check_in, (IMP)cb_check_in);
	}
	if ((cls = objc_getClass("CBController")) != Nil) {
		hook_method(cls, "_activateXPCStart:", "v@:B", "v@:c", &hooked_ctrl_activate, &orig_ctrl_activate, (IMP)cb_ctrl_activate_xpc_start);
		hook_method(cls, "_interrupted", "v@:", NULL, &hooked_ctrl_interrupted, &orig_ctrl_interrupted, (IMP)cb_ctrl_interrupted);
	}
	if ((cls = objc_getClass("BluetoothManager")) != Nil) {
		hook_method(cls, "_attach", "B@:", "c@:", &hooked_bm_attach, &orig_bm_attach, (IMP)bm_attach);
	}
	if ((cls = objc_getClass("ENManager")) != Nil) {
		hook_method(cls, "activateWithCompletionHandler:", "v@:@?", "v@:@", &hooked_en_activate, &orig_en_activate, (IMP)en_activate_with_completion);
	}
	if ((cls = objc_getClass("NSBundle")) != Nil) {
		hook_method(cls, "load", "B@:", "c@:", &hooked_bundle_load, &orig_bundle_load, (IMP)nsbundle_load);
		hook_method(cls, "loadAndReturnError:", "B@:^@", "c@:^@", &hooked_bundle_load_err, &orig_bundle_load_err, (IMP)nsbundle_load_err);
	}
	pthread_mutex_unlock(&cb_hook_lock);
}

static void
cb_hook_async(__unused void *ctx)
{
	atomic_store_explicit(&cb_hook_queued, false, memory_order_release);
	cb_hook_all();
}

/*
 * objc_addLoadImageFunc runs under libobjc's runtimeLock: calling objc_getClass() directly here triggers
 * _os_unfair_lock_recursive_abort. Defer raw-dlopen hooking off-lock; NSBundle loads are also hooked synchronously
 * before -[NSBundle load] / -loadAndReturnError: returns so BluetoothSettings.bundle sees our hooks immediately.
 */
static void
cb_image_added(__unused const struct mach_header *header)
{
	if (cb_all_hooked()) {
		return;
	}
	if (!atomic_exchange_explicit(&cb_hook_queued, true, memory_order_acq_rel)) {
		dispatch_async_f(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), NULL, cb_hook_async);
	}
}

__attribute__((constructor))
static void
cb_barrier_init(void)
{
	if (boot_arg_given("cb_barrier=1")) {
		return;
	}
	cb_hook_all();
	if (!cb_all_hooked()) {
		objc_addLoadImageFunc(cb_image_added);
	}
}
