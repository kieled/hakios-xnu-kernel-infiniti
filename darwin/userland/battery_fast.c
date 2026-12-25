/*
 * Fast-return guard for Settings -> Battery (linked into libhakios-tweaks.dylib, which etc/inject.conf inserts
 * into Preferences).
 *
 * Why Settings -> Battery otherwise stalls and burns CPU indefinitely on Darwin 27.2:
 *   1. PerfPowerServices is pruned/exec_deny'd, while BatteryUsageUI queries clientID 50
 *      ("BatteryQueryForResponderService" / "PLBatteryUIQueryFunctionKey") via PLClientLogger ->
 *      com.apple.powerlogHelperd.XPCService.xpc.
 *   2. Even when PLBatteryUsageUIQuery / PLQueryRegistered returns nil immediately, PLBatteryUIBackendModel's
 *      -runQuery retries once, QueryOperations's -main checks result[@"PLBatteryUIXPCVersionKey"] == 1.0 and
 *      sleeps 3 s x 3 tries (or up to 60 s per try if powerlogHelperd hangs), and BatteryUIController's
 *      completion handler skips -removeSpinnerSpecifers / -reloadSpecifiers when PLBatteryUIXPCVersionKey != 1.0,
 *      leaving the UIActivityIndicatorView spinning forever at 20+ FPS until RunningBoard SIGKILLs Preferences.
 *   3. ChargingStateProvider's -_refreshTimeEstimates calls -[BIBatteryAnalysisClient estimateForTarget:withError:]
 *      for targets 0 and 1, blocking on a 500 ms semaphore per call (1 s total) against batteryintelligenced.
 *   4. PLBatteryUIBackendModel / BatteryHealthUIController call synchronous XPC methods on PowerUISmartChargeClient.
 *
 * Returning a minimal valid empty BatteryUI response dictionary (PLBatteryUIXPCVersionKey = 1.0, endOfDay = now,
 * Graph = @{}, Breakdown = @{}) lets QueryOperations succeed on try 0 (<1 ms), triggers -removeSpinnerSpecifers
 * and sets _batteryBreakDownNotAvailable = YES so BatteryUIController renders the static "Insufficient Data"
 * view alongside live IOKit battery percentage / charging status / Low Power Mode controls at 0% idle CPU.
 *
 * Boot-arg battery_fast=0 disables all hooks.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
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
#include <time.h>
#include <unistd.h>

static _Atomic(IMP) orig_bundle_load, orig_bundle_load_err;

static atomic_bool hooked_pl_query, hooked_pl_log, hooked_pl_log_cur;
static atomic_bool hooked_bi_est, hooked_bi_acc, hooked_bi_upd, hooked_bi_upd_acc;
static atomic_bool hooked_bi_reg, hooked_bi_reg_acc;
static atomic_bool hooked_pui_obc, hooked_pui_mcl, hooked_pui_cec, hooked_pui_deoc;
static atomic_bool hooked_pui_smart_en, hooked_pui_mcl_en, hooked_pui_cec_en;
static atomic_bool hooked_pui_obc_desk, hooked_pui_mcl_lim, hooked_pui_rec_lim;
static atomic_bool hooked_pui_deadline, hooked_pui_status;
static atomic_bool hooked_bundle_load, hooked_bundle_load_err;
static atomic_bool bf_hook_queued;
static atomic_uint bf_query_logged;

/* Serializes bf_hook_all() so -[NSBundle load] never returns while a concurrent hook install is mid-flight.
 * Never acquired inside bf_image_added() (which runs under libobjc's runtimeLock). */
static pthread_mutex_t bf_hook_lock = PTHREAD_MUTEX_INITIALIZER;

static void
bf_say(const char *what)
{
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);

	if (fd >= 0) {
		dprintf(fd, "hakios: battery_fast %s[%d]: %s\n", getprogname(), getpid(), what);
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

/* ---- PLClientLogger (PowerLog.framework) ---- */

static id
make_empty_bui_response(void)
{
	double version = 1.0;
	double now = (double)time(NULL);
	CFNumberRef ver_num = CFNumberCreate(kCFAllocatorDefault, kCFNumberDoubleType, &version);
	CFNumberRef eod_num = CFNumberCreate(kCFAllocatorDefault, kCFNumberDoubleType, &now);
	CFDictionaryRef empty_graph = CFDictionaryCreate(kCFAllocatorDefault, NULL, NULL, 0,
	    &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFDictionaryRef empty_breakdown = CFDictionaryCreate(kCFAllocatorDefault, NULL, NULL, 0,
	    &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFDictionaryRef dict = NULL;

	if (ver_num != NULL && eod_num != NULL && empty_graph != NULL && empty_breakdown != NULL) {
		const void *keys[4] = {
			CFSTR("PLBatteryUIXPCVersionKey"),
			CFSTR("endOfDay"),
			CFSTR("Graph"),
			CFSTR("Breakdown"),
		};
		const void *vals[4] = {
			ver_num,
			eod_num,
			empty_graph,
			empty_breakdown,
		};
		dict = CFDictionaryCreate(kCFAllocatorDefault, keys, vals, 4,
		    &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	}
	if (ver_num != NULL) {
		CFRelease(ver_num);
	}
	if (eod_num != NULL) {
		CFRelease(eod_num);
	}
	if (empty_graph != NULL) {
		CFRelease(empty_graph);
	}
	if (empty_breakdown != NULL) {
		CFRelease(empty_breakdown);
	}
	return dict != NULL ? (id)CFAutorelease(dict) : NULL;
}

static bool
is_bui_breakdown_key(id key)
{
	if (key == NULL || CFGetTypeID((CFTypeRef)key) != CFStringGetTypeID()) {
		return false;
	}
	return CFStringCompare((CFStringRef)key, CFSTR("BatteryQueryForResponderService"), 0) == kCFCompareEqualTo ||
	    CFStringCompare((CFStringRef)key, CFSTR("PLBatteryUIQueryFunctionKey"), 0) == kCFCompareEqualTo;
}

static id
bf_pl_query(id self __unused, SEL sel __unused, short client_id, id key, id payload __unused)
{
	if (client_id == 50 && is_bui_breakdown_key(key)) {
		if (atomic_fetch_add_explicit(&bf_query_logged, 1, memory_order_relaxed) == 0) {
			bf_say("fast-returning empty BatteryUI response (skipping powerlogHelperd XPC)");
		}
		return make_empty_bui_response();
	}
	return NULL;
}

static void
bf_pl_log_noop(id self __unused, SEL sel __unused, short client_id __unused, id key __unused, id payload __unused)
{
}

/* ---- BIBatteryAnalysisClient (BatteryIntelligence.framework) ---- */

static id
bf_bi_estimate(id self __unused, SEL sel __unused, int64_t target __unused, id *error)
{
	if (error != NULL) {
		*error = NULL;
	}
	return NULL;
}

static id
bf_bi_accessory_estimates(id self __unused, SEL sel __unused, id *error)
{
	if (error != NULL) {
		*error = NULL;
	}
	return NULL;
}

static void
bf_bi_update_target(id self __unused, SEL sel __unused, int64_t target __unused)
{
}

static void
bf_bi_update_acc(id self __unused, SEL sel __unused)
{
}

static bool
bf_bi_register_target(id self __unused, SEL sel __unused, int64_t target __unused)
{
	return false;
}

static bool
bf_bi_register_acc(id self __unused, SEL sel __unused)
{
	return false;
}

/* ---- PowerUISmartChargeClient (PowerUI.framework) ---- */

static bool
bf_pui_ret_no(id self __unused, SEL sel __unused)
{
	return false;
}

static uint64_t
bf_pui_state_disabled(id self __unused, SEL sel __unused, id *error)
{
	if (error != NULL) {
		*error = NULL;
	}
	return 0;
}

static bool
bf_pui_obc_desktop(id self __unused, SEL sel __unused, bool *desktop, bool *override_allowed, id *error)
{
	if (desktop != NULL) {
		*desktop = false;
	}
	if (override_allowed != NULL) {
		*override_allowed = false;
	}
	if (error != NULL) {
		*error = NULL;
	}
	return false;
}

static uint8_t
bf_pui_mcl_limit(id self __unused, SEL sel __unused, id *error)
{
	if (error != NULL) {
		*error = NULL;
	}
	return 100;
}

static uint64_t
bf_pui_rec_limit(id self __unused, SEL sel __unused, id *error)
{
	if (error != NULL) {
		*error = NULL;
	}
	return 100;
}

static id
bf_pui_ret_nil_err(id self __unused, SEL sel __unused, id *error)
{
	if (error != NULL) {
		*error = NULL;
	}
	return NULL;
}

static id
bf_pui_ret_nil(id self __unused, SEL sel __unused)
{
	return NULL;
}

/* ---- dynamic hooking ---- */

static void bf_hook_all(void);

static bool
bf_all_hooked(void)
{
	return atomic_load_explicit(&hooked_pl_query, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pl_log, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pl_log_cur, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_bi_est, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_bi_acc, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_bi_upd, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_bi_upd_acc, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_bi_reg, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_bi_reg_acc, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_obc, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_mcl, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_cec, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_deoc, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_smart_en, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_mcl_en, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_cec_en, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_obc_desk, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_mcl_lim, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_rec_lim, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_deadline, memory_order_acquire) &&
	    atomic_load_explicit(&hooked_pui_status, memory_order_acquire);
}

static bool
bf_nsbundle_load(id self, SEL sel)
{
	bool (*orig)(id, SEL) = (bool (*)(id, SEL))atomic_load_explicit(&orig_bundle_load, memory_order_acquire);
	bool ok = orig(self, sel);

	if (ok && !bf_all_hooked()) {
		bf_hook_all();
	}
	return ok;
}

static bool
bf_nsbundle_load_err(id self, SEL sel, id *err)
{
	bool (*orig)(id, SEL, id *) =
	    (bool (*)(id, SEL, id *))atomic_load_explicit(&orig_bundle_load_err, memory_order_acquire);
	bool ok = orig(self, sel, err);

	if (ok && !bf_all_hooked()) {
		bf_hook_all();
	}
	return ok;
}

/* Strip stack offsets and qualifiers (e.g. "@36@0:8s16@20@28" -> "@@:s@@"). */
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
	if (orig_out != NULL) {
		atomic_store_explicit(orig_out, method_getImplementation(method), memory_order_release);
	}
	(void)method_setImplementation(method, replacement);
	atomic_store_explicit(done, true, memory_order_release);
}

static void
bf_hook_all(void)
{
	Class cls;

	pthread_mutex_lock(&bf_hook_lock);
	if ((cls = objc_getClass("PLClientLogger")) != Nil) {
		hook_method(cls, "queryForClientID:withKey:withPayload:", "@@:s@@", NULL,
		    &hooked_pl_query, NULL, (IMP)bf_pl_query);
		hook_method(cls, "logForClientID:withKey:withPayload:", "v@:s@@", NULL,
		    &hooked_pl_log, NULL, (IMP)bf_pl_log_noop);
		hook_method(cls, "logWithCurrentDateForClientID:withKey:withPayload:", "v@:s@@", NULL,
		    &hooked_pl_log_cur, NULL, (IMP)bf_pl_log_noop);
	}
	if ((cls = objc_getClass("BIBatteryAnalysisClient")) != Nil) {
		hook_method(cls, "estimateForTarget:withError:", "@@:q^@", NULL,
		    &hooked_bi_est, NULL, (IMP)bf_bi_estimate);
		hook_method(cls, "accessoryEstimatesWithError:", "@@:^@", NULL,
		    &hooked_bi_acc, NULL, (IMP)bf_bi_accessory_estimates);
		hook_method(cls, "updateEstimateForTarget:", "v@:q", NULL,
		    &hooked_bi_upd, NULL, (IMP)bf_bi_update_target);
		hook_method(cls, "updateAccessoryEstimates", "v@:", NULL,
		    &hooked_bi_upd_acc, NULL, (IMP)bf_bi_update_acc);
		hook_method(cls, "registerForUpdatesToTarget:", "B@:q", "c@:q",
		    &hooked_bi_reg, NULL, (IMP)bf_bi_register_target);
		hook_method(cls, "registerForAccessoryEstimateUpdates", "B@:", "c@:",
		    &hooked_bi_reg_acc, NULL, (IMP)bf_bi_register_acc);
	}
	if ((cls = objc_getClass("PowerUISmartChargeClient")) != Nil) {
		hook_method(cls, "isOBCSupported", "B@:", "c@:", &hooked_pui_obc, NULL, (IMP)bf_pui_ret_no);
		hook_method(cls, "isMCLSupported", "B@:", "c@:", &hooked_pui_mcl, NULL, (IMP)bf_pui_ret_no);
		hook_method(cls, "isCECSupported", "B@:", "c@:", &hooked_pui_cec, NULL, (IMP)bf_pui_ret_no);
		hook_method(cls, "isDEoCSupported", "B@:", "c@:", &hooked_pui_deoc, NULL, (IMP)bf_pui_ret_no);
		hook_method(cls, "isSmartChargingCurrentlyEnabled:", "Q@:^@", NULL,
		    &hooked_pui_smart_en, NULL, (IMP)bf_pui_state_disabled);
		hook_method(cls, "isMCLCurrentlyEnabled:", "Q@:^@", NULL,
		    &hooked_pui_mcl_en, NULL, (IMP)bf_pui_state_disabled);
		hook_method(cls, "isCECCurrentlyEnabled:", "Q@:^@", NULL,
		    &hooked_pui_cec_en, NULL, (IMP)bf_pui_state_disabled);
		hook_method(cls, "isOBCEngagedAsDesktopDevice:chargingOverrideAllowed:withError:",
		    "B@:^B^B^@", "c@:^c^c^@", &hooked_pui_obc_desk, NULL, (IMP)bf_pui_obc_desktop);
		hook_method(cls, "getMCLLimitWithError:", "C@:^@", NULL,
		    &hooked_pui_mcl_lim, NULL, (IMP)bf_pui_mcl_limit);
		hook_method(cls, "currentRecommendedChargeLimitWithError:", "Q@:^@", NULL,
		    &hooked_pui_rec_lim, NULL, (IMP)bf_pui_rec_limit);
		hook_method(cls, "fullChargeDeadline:", "@@:^@", NULL,
		    &hooked_pui_deadline, NULL, (IMP)bf_pui_ret_nil_err);
		hook_method(cls, "status", "@@:", NULL,
		    &hooked_pui_status, NULL, (IMP)bf_pui_ret_nil);
	}
	if ((cls = objc_getClass("NSBundle")) != Nil) {
		hook_method(cls, "load", "B@:", "c@:",
		    &hooked_bundle_load, &orig_bundle_load, (IMP)bf_nsbundle_load);
		hook_method(cls, "loadAndReturnError:", "B@:^@", "c@:^@",
		    &hooked_bundle_load_err, &orig_bundle_load_err, (IMP)bf_nsbundle_load_err);
	}
	pthread_mutex_unlock(&bf_hook_lock);
}

static void
bf_hook_async(void *ctx __unused)
{
	atomic_store_explicit(&bf_hook_queued, false, memory_order_release);
	bf_hook_all();
}

static void
bf_image_added(const struct mach_header *header __unused)
{
	if (bf_all_hooked()) {
		return;
	}
	if (!atomic_exchange_explicit(&bf_hook_queued, true, memory_order_acq_rel)) {
		dispatch_async_f(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), NULL, bf_hook_async);
	}
}

__attribute__((constructor))
static void
battery_fast_init(void)
{
	const char *prog = getprogname();

	if (prog == NULL || strcmp(prog, "Preferences") != 0 || boot_arg_given("battery_fast=0")) {
		return;
	}
	bf_hook_all();
	if (!bf_all_hooked()) {
		objc_addLoadImageFunc(bf_image_added);
	}
}
