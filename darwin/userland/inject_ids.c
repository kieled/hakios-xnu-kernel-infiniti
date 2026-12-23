/*
 * libhakios-ids.dylib: inside identityservicesd, keep IMLockdownManager from stalling the main thread on
 * mobileactivationd.
 *
 * On Darwin 27.2 (24B119), -[IMLockdownManager _checkMobileActivation] (IMFoundation) synchronously calls
 * MAEGetActivationStateWithError on identityservicesd's main thread. When mobileactivationd aborts and
 * launchd enforces its 10-second respawn ThrottleInterval, MAEGetActivationStateWithError returns NULL with
 * an IPC error and _checkMobileActivation leaves _state at 0 (Unknown). Every subsequent lockdownState /
 * isActivated check therefore triggers another 10-second main-thread stall. Because identityservicesd's
 * IDSDaemonMIGInterface serializes incoming XPC setup-request handshakes through the main queue, boot clients
 * like replicatord queue behind these stalls, holding IDS connectingQueue -> IDSPairedDeviceMonitor ->
 * Replicator -> ReplicationServer.lock and starving chronod (leaving Home Screen widgets blank).
 *
 * Replacing -[IMLockdownManager _checkMobileActivation] with [self _setState:3] (Activated) sets _state once
 * without touching MobileActivation or libhakios-mad.dylib, keeping lockdownState (3), isActivated (YES), and
 * isExpired (NO) consistent. Methods are matched by selector and normalized ObjC type encoding (no build-specific
 * addresses or ivar offsets). Boot-arg ids_lockdown=1 leaves IMLockdownManager as it is.
 */
#include <dispatch/dispatch.h>
#include <fcntl.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

#define IMLOCKDOWN_STATE_ACTIVATED 3UL

static atomic_bool ids_done;
static atomic_bool ids_queued;
static atomic_bool ids_logged;
static SEL ids_set_state_sel;

static void
say(const char *text)
{
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);

	if (fd >= 0) {
		(void)write(fd, text, strlen(text));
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

/*
 * Normalize an ObjC method type encoding by stripping stack offsets and type qualifiers
 * (e.g. "v24@0:8Q16" -> "v@:Q"); returns false on NULL or truncation.
 */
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

static void
ids_check_mobile_activation(id self, SEL cmd)
{
	SEL set_sel = __atomic_load_n(&ids_set_state_sel, __ATOMIC_ACQUIRE);

	(void)cmd;
	if (set_sel != NULL) {
		((void (*)(id, SEL, unsigned long))objc_msgSend)(self, set_sel, IMLOCKDOWN_STATE_ACTIVATED);
	}
	if (!atomic_exchange(&ids_logged, true)) {
		say("hakios: ids: IMLockdownManager _checkMobileActivation -> Activated (3) "
		    "(ids_lockdown=1 keeps MobileActivation)\n");
	}
}

/*
 * Return the Method directly owned by `cls` (not inherited from a superclass) so method_setImplementation
 * cannot mutate a shared superclass method if a future OS release moves _checkMobileActivation.
 */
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
ids_hook(void)
{
	Class cls;
	Method check_m, set_m;
	SEL set_sel;
	char check_types[32] = "?", set_types[32] = "?", line[256];
	bool check_ok, set_ok;

	if (atomic_load(&ids_done)) {
		return;
	}
	cls = objc_getClass("IMLockdownManager");
	if (cls == Nil) {
		return;
	}
	if (atomic_exchange(&ids_done, true)) {
		return;
	}
	check_m = own_instance_method(cls, sel_registerName("_checkMobileActivation"));
	set_sel = sel_registerName("_setState:");
	set_m = class_getInstanceMethod(cls, set_sel);
	check_ok = types_of(check_m, check_types, sizeof(check_types));
	set_ok = types_of(set_m, set_types, sizeof(set_types));
	if (!check_ok || strcmp(check_types, "v@:") != 0 ||
	    !set_ok || (strcmp(set_types, "v@:Q") != 0 && strcmp(set_types, "v@:q") != 0)) {
		snprintf(line, sizeof(line),
		    "hakios: ids: IMLockdownManager signatures differ (_checkMobileActivation=%s, _setState:=%s): left alone\n",
		    check_m ? check_types : "missing", set_m ? set_types : "missing");
		say(line);
		return;
	}
	__atomic_store_n(&ids_set_state_sel, set_sel, __ATOMIC_RELEASE);
	method_setImplementation(check_m, (IMP)ids_check_mobile_activation);
	say("hakios: ids: hooked -[IMLockdownManager _checkMobileActivation] -> Activated (3)\n");
}

static void
ids_hook_async(__unused void *ctx)
{
	atomic_store(&ids_queued, false);
	ids_hook();
}

static void
ids_image_added(__unused const struct mach_header *header)
{
	if (atomic_load(&ids_done)) {
		return;
	}
	/* objc_addLoadImageFunc runs under libobjc's runtimeLock: defer ObjC runtime calls and I/O off-lock. */
	if (!atomic_exchange(&ids_queued, true)) {
		dispatch_async_f(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), NULL, ids_hook_async);
	}
}

__attribute__((constructor))
static void
ids_init(void)
{
	const char *name = getprogname();

	if (name == NULL || strcmp(name, "identityservicesd") != 0) {
		return;
	}
	if (boot_arg_given("ids_lockdown=1")) {
		say("hakios: ids: IMLockdownManager left as it is (ids_lockdown=1)\n");
		return;
	}
	ids_hook();
	if (!atomic_load(&ids_done)) {
		objc_addLoadImageFunc(ids_image_added);
	}
}
