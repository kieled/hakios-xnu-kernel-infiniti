/*
 * The device passcode, built into the system: libhakios-passcode.dylib, put into SpringBoard and Settings (Preferences) by
 * the kernel (etc/inject.conf). This phone has no Secure Enclave and no real keybag (MKB_INIT "Can't load secure keybag",
 * ACM err -5), so the passcode is kept in software: salted PBKDF2-HMAC-SHA512 in /var/mobile/Library/Preferences/
 * com.hakios.passcode.plist, 0600 mobile (/var is on the flash since var_flash=ufs). Nothing is encrypted with it: it is
 * a lock of the screen. FakePass by alexia (MIT, licence in ~/port/tweaks27/EnablePasscode) was the model of the tweak.
 *
 * iOS 27 (24A437), read in the disassembly:
 *  - SpringBoard asks about the keybag in ONE place, -[SBFMobileKeyBag _queue_keyBagInfo] (a dictionary: lock state, back-off,
 *    failed attempts); state, extendedState, hasPasscodeSet, the authentication controller, its model and the "try again in"
 *    texts all come from it, and a change is told by -_queue_handleKeybagStatusChanged. So the keybag itself is played here:
 *    that dictionary, -unlockWithOptions:error:, -verifyWithOptions:error: and -lockSkippingGracePeriod:endingContinuityUnlock:.
 *    Everything above is Apple's own logic. (1.5 and the first built-in version answered -isAuthenticated instead, so
 *    -_revokeAuthenticationImmediately: returned early, the authentication state never changed and none of its notifications
 *    was sent; and they opened the lock screen before every lock.)
 *  - Settings: PABSPasscodeLockController -> LAPasscodeChangeService / LAPasscodeRemovalService -> LAPSPasscodeChangeController
 *    -> LAPSPasscodePersistenceAdapter; with a passcode set the pane first wants it (PABSPasscodeVerificationViewModel ->
 *    LAPasscodeVerificationService -> an LAContext whose passcode it takes out, -credentialOfType:reply: type -9): without
 *    an answer there the pane never opens again, the passcode could not be turned off. All of it answered here.
 *  - never: wipe, permanent block, "Erase iPhone" on the lock screen.
 *
 * THE OWNER IS NEVER LOCKED OUT:
 *  - boot-arg nopin=1: the stored passcode is deleted when SpringBoard starts ("nopin=1: the passcode was removed");
 *  - the file above deleted by hand (shell) + a respring; a file that cannot be read counts as no passcode;
 *  - a method of SpringBoard that is missing or of another type: no passcode in SpringBoard at all (all or nothing);
 *  - SpringBoard started 6 times within 4 minutes: that start runs without the passcode.
 * Never logged: a passcode, a salt or a hash. Lines on /dev/console: "hakios-passcode: ...".
 * Exported for Face ID (dlsym(RTLD_DEFAULT)): EnablePasscodeIsLocked / EnablePasscodeUnlockByFace.
 */
#import <Foundation/Foundation.h>
#import <objc/runtime.h>
#import <objc/message.h>
#import <mach-o/dyld.h>
#include <CommonCrypto/CommonDigest.h>
#include <CommonCrypto/CommonKeyDerivation.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <notify.h>
#include <os/lock.h>
#include <pthread.h>
#include <stdarg.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

#define STORE          "/var/mobile/Library/Preferences/com.hakios.passcode.plist"
#define STARTS         "/var/mobile/Library/Preferences/com.hakios.passcode.starts"
#define CHANGED_NOTE   "com.hakios.passcode.changed"
#define ROUNDS         60000

static BOOL in_sb, in_prefs;

static void
say(const char *format, ...)
{
	static int said;
	char line[300];
	int n = snprintf(line, sizeof(line), "hakios-passcode: %s[%d]: ", getprogname(), getpid());
	va_list ap;

	if (said++ > 400) {
		return;
	}
	va_start(ap, format);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 2) n = sizeof(line) - 2;
	line[n++] = '\n';
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
	if (fd >= 0) {
		write(fd, line, (size_t)n);
		close(fd);
	}
}

/* a method of `cls` itself replaced (added first when only inherited: the base class stays as it is) */
static BOOL
replace(Class cls, SEL sel, IMP mine, IMP *orig)
{
	Method m = cls != Nil ? class_getInstanceMethod(cls, sel) : NULL;

	if (m == NULL) {
		return NO;
	}
	IMP old = method_getImplementation(m);
	*orig = old;    /* (before: another thread may call the new one at once) */
	if (!class_addMethod(cls, sel, mine, method_getTypeEncoding(m))) {
		method_setImplementation(class_getInstanceMethod(cls, sel), mine);
	}
	return YES;
}

static double
uptime(void)    /* seconds, going on while the phone sleeps; never set back, unlike the clock */
{
	return (double)clock_gettime_nsec_np(CLOCK_MONOTONIC) / 1e9;
}

/* ---- the stored passcode: our own file, written at once (not cfprefsd's, whose write comes later) ------------------ */

static os_unfair_lock store_lock = OS_UNFAIR_LOCK_INIT;
static pthread_mutex_t store_rw_mutex = PTHREAD_MUTEX_INITIALIZER;
static uint32_t store_tmp_seq;
static NSDictionary *cached;

static int
lock_store_file(void)
{
	pthread_mutex_lock(&store_rw_mutex);
	int fd = open(STORE ".lock", O_RDWR | O_CREAT | O_NOFOLLOW, 0600);
	if (fd >= 0) {
		(void)fchmod(fd, 0600);
		while (flock(fd, LOCK_EX) != 0 && errno == EINTR) {
		}
	}
	return fd;
}

static void
unlock_store_file(int fd)
{
	if (fd >= 0) {
		(void)flock(fd, LOCK_UN);
		close(fd);
	}
	pthread_mutex_unlock(&store_rw_mutex);
}

static NSDictionary *
read_store(void)
{
	NSData *data = [NSData dataWithContentsOfFile:@STORE];
	id d = data.length > 0 ? [NSPropertyListSerialization propertyListWithData:data options:0 format:NULL error:NULL] : nil;

	return [d isKindOfClass:[NSDictionary class]] ? d : @{};
}

static NSDictionary *
store(void)
{
	os_unfair_lock_lock(&store_lock);
	if (cached == nil) {
		cached = read_store();
	}
	NSDictionary *d = cached;
	os_unfair_lock_unlock(&store_lock);
	return d;
}

static void
forget_store(void)
{
	os_unfair_lock_lock(&store_lock);
	cached = nil;
	os_unfair_lock_unlock(&store_lock);
}

static BOOL
write_store(NSDictionary *d)
{
	NSData *data = [NSPropertyListSerialization dataWithPropertyList:d format:NSPropertyListXMLFormat_v1_0 options:0 error:NULL];
	char tmp[sizeof(STORE) + 40];
	uint32_t seq = __atomic_fetch_add(&store_tmp_seq, 1u, __ATOMIC_RELAXED);
	snprintf(tmp, sizeof(tmp), "%s.new.%d.%u", STORE, (int)getpid(), seq);
	int fd = data != nil ? open(tmp, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, 0600) : -1;
	BOOL ok = NO;

	if (fd >= 0) {
		ok = fchmod(fd, 0600) == 0 && write(fd, data.bytes, data.length) == (ssize_t)data.length && fsync(fd) == 0;
		close(fd);
		ok = ok && rename(tmp, STORE) == 0;
	}
	if (!ok) {
		say("the passcode file cannot be written: %s", strerror(errno));
		unlink(tmp);
	}
	forget_store();
	return ok;
}

static NSString *
str(NSString *key)
{
	id v = store()[key];
	return [v isKindOfClass:[NSString class]] ? v : nil;
}

static NSInteger
num(NSString *key)
{
	id v = store()[key];
	return [v isKindOfClass:[NSNumber class]] ? [v integerValue] : 0;
}

static void
put(NSString *key, id value)    /* (nil: removed) */
{
	int lfd = lock_store_file();
	NSMutableDictionary *d = [read_store() mutableCopy];

	if (value != nil) d[key] = value; else [d removeObjectForKey:key];
	write_store(d);
	unlock_store_file(lfd);
}

static NSString *
hash_for(NSString *passcode, NSString *salt)
{
	NSData *p = [passcode dataUsingEncoding:NSUTF8StringEncoding], *s = [salt dataUsingEncoding:NSUTF8StringEncoding];
	unsigned char h[64];
	NSMutableString *hex = [NSMutableString stringWithCapacity:128];

	if (p.length == 0 || s.length == 0 ||
	    CCKeyDerivationPBKDF(kCCPBKDF2, p.bytes, p.length, s.bytes, s.length, kCCPRFHmacAlgSHA512, ROUNDS, h, sizeof(h)) != 0) {
		return nil;
	}
	for (int i = 0; i < 64; i++) {
		[hex appendFormat:@"%02x", h[i]];
	}
	return hex;
}

static NSString *
new_salt(void)
{
	NSMutableString *salt = [NSMutableString stringWithCapacity:64];

	for (int i = 0; i < 32; i++) {
		[salt appendFormat:@"%02x", arc4random_uniform(256)];
	}
	return salt;
}

static BOOL
passcode_set(void)
{
	return str(@"passcodeHash").length > 0 && str(@"passcodeSalt").length > 0;
}

static BOOL
passcode_matches(NSString *passcode)
{
	NSString *want = str(@"passcodeHash");

	return passcode.length > 0 && want.length > 0 && [hash_for(passcode, str(@"passcodeSalt")) isEqualToString:want];
}

/* 0 four digits, 1 six digits, 2 other digits, 3 letters too (FakePass's numbering, also SBUICurrentPasscodeStyleForUser's) */
static NSInteger
type_of(NSString *passcode)
{
	if ([passcode rangeOfString:@"^[0-9]+$" options:NSRegularExpressionSearch].location == NSNotFound) {
		return 3;
	}
	return passcode.length == 4 ? 0 : passcode.length == 6 ? 1 : 2;
}

/* a passcode as iOS hands it: NSString, NSData (UTF-8) or a LAPSPasscode */
static NSString *
as_string(id p)
{
	if ([p isKindOfClass:[NSString class]]) {
		return p;
	}
	if ([p isKindOfClass:[NSData class]]) {
		return [[NSString alloc] initWithData:p encoding:NSUTF8StringEncoding];
	}
	if ([p respondsToSelector:@selector(passcode)]) {
		id s = ((id (*)(id, SEL))objc_msgSend)(p, @selector(passcode));
		return [s isKindOfClass:[NSString class]] ? s : nil;
	}
	return nil;
}

/* the new passcode stored (empty or nil: passcode off); what was stored is read again and must fit; SpringBoard is told */
static BOOL
store_passcode(NSString *passcode)
{
	int lfd = lock_store_file();
	NSMutableDictionary *d = [read_store() mutableCopy];

	for (NSString *k in @[ @"passcodeHash", @"passcodeSalt", @"passcodeType", @"passcodeCreationDate", @"failedAttempts" ]) {
		[d removeObjectForKey:k];
	}
	if (passcode.length > 0) {
		NSString *salt = new_salt(), *h = hash_for(passcode, salt);
		if (h == nil) {
			unlock_store_file(lfd);
			return NO;
		}
		d[@"passcodeHash"] = h;
		d[@"passcodeSalt"] = salt;
		d[@"passcodeType"] = @(type_of(passcode));
		d[@"passcodeCreationDate"] = [NSDate date];
	}
	BOOL ok = write_store(d);
	if (ok && passcode.length > 0 && !passcode_matches(passcode)) {
		say("the stored passcode does not fit what was typed: removed again");
		unlink(STORE);
		forget_store();
		ok = NO;
	}
	unlock_store_file(lfd);
	notify_post(CHANGED_NOTE);
	if (ok) {
		say("passcode %s (type %ld)", passcode.length > 0 ? "set" : "turned off", passcode.length > 0 ? (long)num(@"passcodeType") : -1L);
	}
	return ok;
}

static NSInteger
grace_period(void)    /* "Require Passcode" in seconds, ours only (0: immediately); never more than 4 hours */
{
	NSInteger g = num(@"maxGracePeriod");

	return g > 0 && g <= 4 * 3600 ? g : 0;
}

/* ---- SpringBoard: the keybag played -------------------------------------------------------------------------------- */

enum { UNLOCKED = 0, LOCKED = 1, GRACE = 5 };    /* MobileKeyBag's extended lock states (3 = no passcode) */

static os_unfair_lock state_lock = OS_UNFAIR_LOCK_INIT;
static int raw_state = UNLOCKED;
static double grace_until, block_until;
static BOOL sb_ok, pin_since_start, was_on;
static __weak id keybag;
static IMP o_kb_info, o_kb_unlock, o_kb_verify, o_kb_lock, o_kb_has, o_kb_first, o_perm, o_erase, o_lo_erase, o_wipe_req,
    o_wipe, o_set_model, o_secure, o_activate, o_set_state;

static BOOL
on(void)
{
	return sb_ok && passcode_set();
}

static int
state_now(void)
{
	os_unfair_lock_lock(&state_lock);
	if (raw_state == GRACE && uptime() >= grace_until) {
		raw_state = LOCKED;
	}
	int s = raw_state;
	os_unfair_lock_unlock(&state_lock);
	return s;
}

static void
set_state(int s)
{
	os_unfair_lock_lock(&state_lock);
	raw_state = s;
	os_unfair_lock_unlock(&state_lock);
}

/* as AppleKeyStore's event would: SBFMobileKeyBag reads the state again and tells its observers (on its own queue) */
static void
keybag_changed(void)
{
	id kb = keybag;
	Ivar q = kb != nil ? class_getInstanceVariable(object_getClass(kb), "_queue") : NULL;
	Ivar u = kb != nil ? class_getInstanceVariable(object_getClass(kb), "_queue_hasUnlockedSinceBoot") : NULL;
	dispatch_queue_t queue = q != NULL ? object_getIvar(kb, q) : nil;

	if (queue == nil) {
		return;
	}
	dispatch_async(queue, ^{
		if (u != NULL && on()) {
			/* the files are never locked here: "unlocked once since the start" holds from the start */
			uint8_t *flag = (uint8_t *)(__bridge void *)kb + ivar_getOffset(u);
			if (*flag == 0) {
				*flag = 1;
				say("first unlock told");
				((void (*)(id, SEL))objc_msgSend)(kb, sel_registerName("_queue_firstUnlockOccurred"));
			}
		}
		((void (*)(id, SEL))objc_msgSend)(kb, sel_registerName("_queue_handleKeybagStatusChanged"));
	});
}

static NSInteger
block_seconds(NSInteger failed)    /* never for good */
{
	return failed >= 8 ? 900 : failed == 7 ? 300 : failed == 6 ? 60 : 0;
}

static double
block_left(void)
{
	double left = block_until - uptime();
	return left > 0 ? left : 0;
}

/* a passcode typed on the lock screen */
static BOOL
check_typed(NSString *passcode)
{
	if (block_left() > 0) {
		return NO;
	}
	if (passcode_matches(passcode)) {
		pin_since_start = YES;
		if (num(@"failedAttempts") != 0) {
			put(@"failedAttempts", nil);
		}
		return YES;
	}
	NSInteger failed = num(@"failedAttempts") + 1;
	put(@"failedAttempts", @(failed));
	block_until = uptime() + block_seconds(failed);
	say("wrong passcode (%ld failed, blocked for %ld s)", (long)failed, (long)block_seconds(failed));
	return NO;
}

__attribute__((visibility("default"), used)) BOOL
EnablePasscodeIsLocked(void)
{
	return on() && state_now() != UNLOCKED;
}

/*
 * (12-11 owner: the island "wobbles" 2-5 s after boot = Face ID scanning the lock screen and SHAKING the padlock on
 * each miss, though a face cannot unlock before the first passcode anyway) Face ID asks this before it scans: NO until
 * the passcode was typed once since SpringBoard started -- as iOS ("iPhone needs your passcode after restart").
 */
__attribute__((visibility("default"), used)) BOOL
EnablePasscodeFaceAllowed(void)
{
	return on() && pin_since_start;
}

__attribute__((visibility("default"), used)) BOOL
EnablePasscodeUnlockByFace(BOOL open_now)
{
	if (!on() || !pin_since_start) {
		return NO;
	}
	set_state(UNLOCKED);
	keybag_changed();
	if (open_now) {
		dispatch_async(dispatch_get_main_queue(), ^{
			Class c = objc_getClass("SBLockScreenManager");
			SEL s = @selector(sharedInstanceForMainDisplayIfExists), r = @selector(lockScreenViewControllerRequestsUnlock);
			id m = [c respondsToSelector:s] ? ((id (*)(id, SEL))objc_msgSend)(c, s) : nil;
			if ([m respondsToSelector:r]) ((void (*)(id, SEL))objc_msgSend)(m, r);
		});
	}
	return YES;
}

static id
my_kb_info(id self, SEL _cmd)    /* -[SBFMobileKeyBag _queue_keyBagInfo] */
{
	id d = ((id (*)(id, SEL))o_kb_info)(self, _cmd);

	keybag = self;
	if (!on()) {
		return d;
	}
	NSMutableDictionary *m = [d isKindOfClass:[NSDictionary class]] ? [d mutableCopy] : [NSMutableDictionary dictionary];
	int s = state_now();
	m[@"kSBFKeyBagInfoExtendedLockState"] = @(s);
	m[@"kSBFKeyBagInfoLockState"] = @(s == LOCKED ? 1 : 0);
	m[@"kSBFKeyBagInfoBackOff"] = @((unsigned long long)ceil(block_left()));
	m[@"kSBFKeyBagInfoFailedAttempts"] = @0;    /* (counted here: Apple's count leads to a wipe or a block for good) */
	m[@"kSBFKeyBagInfoPermanentlyBlocked"] = @NO;
	m[@"kSBFKeyBagInfoShouldWipe"] = @NO;
	return m;
}

static id
option_passcode(id options)
{
	return [options respondsToSelector:@selector(passcode)] ? ((id (*)(id, SEL))objc_msgSend)(options, @selector(passcode)) : nil;
}

static BOOL
my_kb_unlock(id self, SEL _cmd, id options, NSError **error)    /* -[SBFMobileKeyBag unlockWithOptions:error:] */
{
	if (!on()) {
		return ((BOOL (*)(id, SEL, id, NSError **))o_kb_unlock)(self, _cmd, options, error);
	}
	if (error != NULL) {
		*error = nil;
	}
	NSString *p = as_string(option_passcode(options));
	if (p.length == 0) {    /* -_performNilPasscodeCheck: within "Require Passcode" no passcode is needed */
		if (state_now() == LOCKED) {
			return NO;
		}
		say("unlocked within Require Passcode");
	} else {
		if (!check_typed(p)) {
			keybag_changed();
			return NO;
		}
		say("unlocked with the passcode");
	}
	set_state(UNLOCKED);
	keybag_changed();
	return YES;
}

static BOOL
my_kb_verify(id self, SEL _cmd, id options, NSError **error)    /* -[SBFMobileKeyBag verifyWithOptions:error:] (no state change) */
{
	if (!on()) {
		return ((BOOL (*)(id, SEL, id, NSError **))o_kb_verify)(self, _cmd, options, error);
	}
	if (error != NULL) {
		*error = nil;
	}
	NSString *p = as_string(option_passcode(options));
	if (p.length == 0) {
		return state_now() != LOCKED;
	}
	if (block_left() > 0) {
		return NO;
	}
	return passcode_matches(p);
}

static void
my_kb_lock(id self, SEL _cmd, BOOL skip_grace, BOOL end_continuity)    /* -lockSkippingGracePeriod:endingContinuityUnlock: */
{
	if (!on()) {
		((void (*)(id, SEL, BOOL, BOOL))o_kb_lock)(self, _cmd, skip_grace, end_continuity);
		return;
	}
	NSInteger g = skip_grace ? 0 : grace_period();
	int before = state_now();
	if (before != LOCKED) {
		if (g == 0) {
			set_state(LOCKED);
		} else if (before == UNLOCKED) {
			os_unfair_lock_lock(&state_lock);
			raw_state = GRACE;
			grace_until = uptime() + (double)g;
			os_unfair_lock_unlock(&state_lock);
			dispatch_after(dispatch_walltime(NULL, (int64_t)(g + 1) * (int64_t)NSEC_PER_SEC), dispatch_get_main_queue(), ^{
				if (state_now() == LOCKED) keybag_changed();
			});
		}
		say("locked (Require Passcode after %ld s)", (long)g);
	}
	keybag_changed();    /* (SpringBoard's own state is set right after this call; its observers come later, on the main thread) */
}

static BOOL
my_kb_has(id self, SEL _cmd)
{
	return on() ? YES : ((BOOL (*)(id, SEL))o_kb_has)(self, _cmd);
}

static BOOL
my_kb_first(id self, SEL _cmd)    /* hasBeenUnlockedSinceBoot */
{
	return on() ? YES : ((BOOL (*)(id, SEL))o_kb_first)(self, _cmd);
}

static BOOL my_never(id self, SEL _cmd) { return NO; }

static void
my_no_wipe_req(id self, SEL _cmd, id model)
{
	say("SpringBoard's model asked for a wipe: refused");
}

static void
my_no_wipe(id self, SEL _cmd, id reason)
{
	say("SpringBoard's policy asked for a wipe: refused");
}

/* MobileGestalt's HasSEP chooses the model: the one without a SEP counts failures itself (wipe, block for good); the other
 * one reads them off the keybag, which is ours */
static void
my_set_model(id self, SEL _cmd, id model)
{
	Class sep = objc_getClass("SBFUserAuthenticationModelSEP");
	Ivar iv = class_getInstanceVariable(object_getClass(self), "_keybag");
	id kb = iv != NULL ? object_getIvar(self, iv) : nil;

	if (sep != Nil && kb != nil && ![model isKindOfClass:sep]) {
		id m = ((id (*)(id, SEL, id))objc_msgSend)([sep alloc], sel_registerName("initWithKeyBag:"), kb);
		if (m != nil) {
			say("lock model %s replaced", object_getClassName(model));
			model = m;
		}
	}
	((void (*)(id, SEL, id))o_set_model)(self, _cmd, model);
}

/*
 * the render server's secure mode (while it is on, only what may be seen on a locked phone is drawn): not tried here, the lock
 * screen covers all. _setSecureRenderingEnabled: is not its only way on: -activateForDisplayUUID: (0x1bbac991c, 24A437) hands the
 * service _inSecureMode itself. A SpringBoard that started with the passcode set had it on from there, and the "off" at the unlock was
 * left out: wallpaper, status bar and Control Center alone, home screen icons and apps never drawn (2026-11-25). So "off" always goes
 * through, and it is put off right after a display was activated.
 */
static void
my_secure(id self, SEL _cmd, BOOL enabled)
{
	say("secure rendering %s", enabled ? "on: left out" : "off: told");
	if (!enabled) {
		((void (*)(id, SEL, BOOL))o_secure)(self, _cmd, NO);
	}
}

static void
my_activate(id self, SEL _cmd, id uuid)
{
	((void (*)(id, SEL, id))o_activate)(self, _cmd, uuid);
	say("secure rendering: a display activated, put off");
	((void (*)(id, SEL, BOOL))o_secure)(self, sel_registerName("_setSecureRenderingEnabled:"), NO);
}

static void
my_set_state(id self, SEL _cmd, long long state)    /* traced: 0 locked, 1 authenticated, 2 being locked */
{
	say("trace: SpringBoard's authentication state %lld", state);
	((void (*)(id, SEL, long long))o_set_state)(self, _cmd, state);
}

static BOOL
typed(Class cls, const char *sel, const char *types)    /* the method is there and takes what we take */
{
	Method m = cls != Nil ? class_getInstanceMethod(cls, sel_registerName(sel)) : NULL;
	const char *t = m != NULL ? method_getTypeEncoding(m) : NULL;

	if (t == NULL || strcmp(t, types) != 0) {
		say("-%s: %s", sel, t != NULL ? t : "not there");
		return NO;
	}
	return YES;
}

/* ---- both processes: ManagedConfiguration ------------------------------------------------------------------------- */

static IMP o_mcpm_set, o_mcpc_set, o_mcpm_unlock, o_mcpc_unlock, o_effective, o_setvalue, o_setvalue_c, o_setcred, o_setcred_c,
    o_change2, o_change3, o_screen_type;

static BOOL
active(void)    /* in SpringBoard a passcode counts only while the keybag is played */
{
	return in_sb ? on() : passcode_set();
}

static BOOL
my_is_set(id self, SEL _cmd)    /* -[MCPasscodeManager isPasscodeSet] and -[MCProfileConnection isPasscodeSet] */
{
	return active();
}

static BOOL
my_mc_unlock(id self, SEL _cmd, id passcode, NSError **error)    /* unlockDeviceWithPasscode:outError: (verify only) */
{
	IMP o = [self isKindOfClass:objc_getClass("MCPasscodeManager")] ? o_mcpm_unlock : o_mcpc_unlock;

	if (!active()) {
		return ((BOOL (*)(id, SEL, id, NSError **))o)(self, _cmd, passcode, error);
	}
	return passcode_matches(as_string(passcode));
}

/* -[MCProfileConnection unlockScreenTypeWithOutSimplePasscodeType:]: 0 simple (out: 0 four digits, 1 six), 1 digits, 2 letters;
 * SBUICurrentPasscodeStyleForUser (the keypad) asks it and keeps it until MCUnlockScreenTypeDidChangeNotification */
static int
my_screen_type(id self, SEL _cmd, int *simple)
{
	if (!active()) {
		return ((int (*)(id, SEL, int *))o_screen_type)(self, _cmd, simple);
	}
	NSInteger t = num(@"passcodeType");
	if (simple != NULL) {
		*simple = t == 0 ? 0 : t == 1 ? 1 : -1;
	}
	return t < 2 ? 0 : t == 2 ? 1 : 2;
}

static id
my_effective(id self, SEL _cmd, NSString *setting)
{
	if (active() && [setting isEqualToString:@"maxGracePeriod"]) {
		return @(grace_period());
	}
	return ((id (*)(id, SEL, id))o_effective)(self, _cmd, setting);
}

static BOOL
take_setting(id value, NSString *setting)    /* YES: "Require Passcode" of ours, kept here (profiled would want a SEP context) */
{
	if (![setting isEqualToString:@"maxGracePeriod"] || !active() || ![value respondsToSelector:@selector(integerValue)]) {
		return NO;
	}
	put(@"maxGracePeriod", @([value integerValue]));
	notify_post(CHANGED_NOTE);
	say("Require Passcode after %ld s", (long)grace_period());
	return YES;
}

static void
my_setvalue(id self, SEL _cmd, id value, NSString *setting, id passcode)
{
	if (!take_setting(value, setting)) ((void (*)(id, SEL, id, id, id))o_setvalue)(self, _cmd, value, setting, passcode);
}

static void
my_setvalue_c(id self, SEL _cmd, id value, NSString *setting, id passcode, id completion)
{
	if (!take_setting(value, setting)) ((void (*)(id, SEL, id, id, id, id))o_setvalue_c)(self, _cmd, value, setting, passcode, completion);
}

/* iOS 27's pane: -[PABSPasscodeLockController setGraceValue:specifier:] */
static void
my_setcred(id self, SEL _cmd, id value, NSString *setting, id credentials)
{
	if (!take_setting(value, setting)) ((void (*)(id, SEL, id, id, id))o_setcred)(self, _cmd, value, setting, credentials);
}

static void
my_setcred_c(id self, SEL _cmd, id value, NSString *setting, id credentials, id completion)
{
	if (!take_setting(value, setting)) ((void (*)(id, SEL, id, id, id, id))o_setcred_c)(self, _cmd, value, setting, credentials, completion);
}

/* the string ways in (DevicePINController and older callers): -changePasscodeFrom:to:outError: / ...skipRecovery:outError: */
static BOOL
change(id old, id new, NSError **error)
{
	if (passcode_set() && !passcode_matches(as_string(old))) {
		say("passcode change refused: the old passcode is wrong");
		return NO;
	}
	if (!store_passcode(as_string(new))) {
		if (error != NULL) *error = [NSError errorWithDomain:@"com.hakios.passcode" code:-3 userInfo:nil];
		return NO;
	}
	dispatch_async(dispatch_get_main_queue(), ^{    /* the pane's rows again */
		[[NSNotificationCenter defaultCenter] postNotificationName:@"PSProfileConnectionPasscodeChangedNotification" object:nil];
	});
	return YES;
}

static BOOL
my_change2(id self, SEL _cmd, id old, id new, NSError **error)
{
	return change(old, new, error);
}

static BOOL
my_change3(id self, SEL _cmd, id old, id new, BOOL skip_recovery, NSError **error)
{
	return change(old, new, error);
}

/* ---- Settings: iOS 27's LocalAuthentication passcode services ----------------------------------------------------- */

static const void *soft_key = &soft_key;
static IMP o_ep_init, o_ep_data_err, o_ep_data, o_ep_ctx, o_ep_uctx, o_ep_with, o_ep_copy, o_ep_pw, o_ep_enc;

/* LACSExtractablePassword: when ACM refuses (no SEP), a copy of the bytes in this process instead */
static id __attribute__((ns_returns_retained))
my_ep_init(__attribute__((ns_consumed)) id self, SEL _cmd, NSData *data, NSError **error)
{
	Class cls = object_getClass(self);
	/* (an init consumes self and returns +1: passed and taken back as void * so ARC counts right) */
	void *raw = ((void *(*)(void *, SEL, NSData *, NSError **))o_ep_init)((__bridge_retained void *)self, _cmd, data, error);
	id r = (__bridge_transfer id)raw;

	if (r != nil) {
		return r;
	}
	say("trace: ACM refused a password: kept in memory instead");
	r = [cls alloc];    /* (NSObject's init does nothing; the Swift ivar stays nil and is never used for ours) */
	objc_setAssociatedObject(r, soft_key, [data copy] ?: [NSData data], OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	if (error != NULL) {
		*error = nil;
	}
	return r;
}

static NSData *
soft(id self)
{
	return objc_getAssociatedObject(self, soft_key);
}

static id
my_ep_data_err(id self, SEL _cmd, NSError **error)
{
	NSData *d = soft(self);
	return d != nil ? d : ((id (*)(id, SEL, NSError **))o_ep_data_err)(self, _cmd, error);
}

static id
my_ep_data(id self, SEL _cmd)
{
	NSData *d = soft(self);
	return d != nil ? d : ((id (*)(id, SEL))o_ep_data)(self, _cmd);
}

static id
my_ep_ctx(id self, SEL _cmd)
{
	return soft(self) != nil ? nil : ((id (*)(id, SEL))o_ep_ctx)(self, _cmd);
}

static id
my_ep_uctx(id self, SEL _cmd)
{
	return soft(self) != nil ? nil : ((id (*)(id, SEL))o_ep_uctx)(self, _cmd);
}

static void
my_ep_with(id self, SEL _cmd, void (^block)(id))
{
	if (soft(self) != nil) {
		if (block != nil) block(nil);
		return;
	}
	((void (*)(id, SEL, id))o_ep_with)(self, _cmd, block);
}

static id
my_ep_copy(id self, SEL _cmd)
{
	NSData *d = soft(self);
	if (d == nil) {
		return ((id (*)(id, SEL))o_ep_copy)(self, _cmd);
	}
	id c = [object_getClass(self) alloc];
	objc_setAssociatedObject(c, soft_key, [d copy], OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	return c;
}

static id
my_ep_pw(id self, SEL _cmd)
{
	return soft(self) != nil ? nil : ((id (*)(id, SEL))o_ep_pw)(self, _cmd);
}

static void
my_ep_enc(id self, SEL _cmd, id coder)    /* (nothing of ours leaves this process) */
{
	if (soft(self) == nil) {
		((void (*)(id, SEL, id))o_ep_enc)(self, _cmd, coder);
	}
}

/* LAPSPasscodePersistenceAdapter: the one store LAPSCurrentPasscodeService asks (it forwards verifyPasscode: and
 * verifyPasscode:contextRef: to verifyPasscode:userId:contextRef:, the change to its MC adapter as ACM contexts) */
static IMP o_pa_has, o_pa_type, o_pa_date, o_pa_can, o_pa_canrm, o_pa_change, o_pa_verify, o_pa_failed, o_pa_failed_u,
    o_pa_backoff, o_pa_backoff_u, o_pa_out, o_pa_out_u, o_pa_rsup, o_pa_ravail, o_pa_renab, o_pabs_set, o_pa_meets,
    o_pa_report, o_pa_dflt, o_pa_simple;

static BOOL
my_pa_has(id self, SEL _cmd)
{
	static int n;
	if (n++ < 4) say("trace: the pane asks whether a passcode is set: %d (main thread %d)", passcode_set(), [NSThread isMainThread]);
	return passcode_set();
}
static BOOL my_pa_yes(id self, SEL _cmd) { return YES; }
static BOOL my_pa_no(id self, SEL _cmd) { return NO; }
static BOOL my_pa_no_u(id self, SEL _cmd, id user) { return NO; }

static BOOL
my_pa_canrm(id self, SEL _cmd, NSError **error)
{
	return YES;
}

static id
my_pa_type(id self, SEL _cmd)    /* an LACPasscode */
{
	Class t = objc_getClass("LACPasscode");
	SEL s;

	if (t == Nil) {
		return ((id (*)(id, SEL))o_pa_type)(self, _cmd);
	}
	switch (passcode_set() ? num(@"passcodeType") : -1) {
	case 0: s = @selector(numericFourDigitsType); break;
	case 1: s = @selector(numericSixDigitsType); break;
	case 2: s = @selector(numericCustomDigitsType); break;
	case 3: s = @selector(alphanumericType); break;
	default: s = @selector(noneType); break;
	}
	return ((id (*)(id, SEL))objc_msgSend)(t, s);
}

static id
my_pa_date(id self, SEL _cmd)
{
	return passcode_set() ? (store()[@"passcodeCreationDate"] ?: [NSDate date]) : nil;
}

static id
invalid_passcode_error(void)
{
	Class b = objc_getClass("LAPSErrorBuilder");
	return [b respondsToSelector:@selector(invalidPasscodeError)] ? ((id (*)(id, SEL))objc_msgSend)(b, @selector(invalidPasscodeError))
	                                                              : [NSError errorWithDomain:@"com.hakios.passcode" code:-1 userInfo:nil];
}

static id
my_pa_verify(id self, SEL _cmd, id passcode, id user, id context)    /* nil = right; LAPSErrorBuilder's invalid one = wrong */
{
	if (!passcode_set()) {
		return ((id (*)(id, SEL, id, id, id))o_pa_verify)(self, _cmd, passcode, user, context);
	}
	return passcode_matches(as_string(passcode)) ? nil : invalid_passcode_error();
}

static BOOL
my_pa_change(id self, SEL _cmd, id old, id new, BOOL recovery, NSError **error)    /* LAPSPasscode objects */
{
	say("trace: change asked: old %s, new %s", object_getClassName(old), object_getClassName(new));
	if (passcode_set() && !passcode_matches(as_string(old))) {
		if (error != NULL) {
			*error = invalid_passcode_error();
		}
		return NO;
	}
	return change(old, new, error);
}

/* a new passcode: no ManagedConfiguration rules here (iOS 27's check sends an ACM context to profiled, nil for ours:
 * -[MCProfileConnection passcodeContext:meetsCurrentConstraintsOutError:]); four characters at least */
static BOOL
my_pa_meets(id self, SEL _cmd, id passcode, NSError **error)
{
	if (as_string(passcode).length >= 4) {
		return YES;
	}
	say("trace: a new passcode is too short");
	if (error != NULL) {
		*error = [NSError errorWithDomain:@"com.hakios.passcode" code:-2
		                         userInfo:@{ NSLocalizedDescriptionKey : @"Use at least 4 characters." }];
	}
	return NO;
}

/* iCloud (cdpd) is not given our passcode: it is nothing it could check later */
static void
my_pa_report(id self, SEL _cmd, id passcode, void (^completion)(NSError *))
{
	if (completion != nil) completion(nil);
}

static id
my_pa_dflt(id self, SEL _cmd)    /* a new passcode is offered as six digits; four and the rest under Passcode Options */
{
	Class t = objc_getClass("LACPasscode");
	return t != Nil ? ((id (*)(id, SEL))objc_msgSend)(t, @selector(numericSixDigitsType)) : ((id (*)(id, SEL))o_pa_dflt)(self, _cmd);
}

static id
my_pa_simple(id self, SEL _cmd)
{
	Class t = objc_getClass("LACPasscode");
	return t != Nil ? ((id (*)(id, SEL))objc_msgSend)(t, @selector(numericFourDigitsType)) : ((id (*)(id, SEL))o_pa_simple)(self, _cmd);
}

static id my_pa_zero(id self, SEL _cmd) { return @0; }
static id my_pa_zero_u(id self, SEL _cmd, id user) { return @0; }

/* ---- Settings: the LAContext that stands for a typed passcode ------------------------------------------------------ */

static IMP o_la_cred, o_la_cred_e, o_la_ext, o_la_setcred, o_cc_verify, o_auth, o_sync, o_appleid;

static id
context_for(NSString *passcode)
{
	id c = [[objc_getClass("LAContext") alloc] init];

	if (c != nil) {
		objc_setAssociatedObject(c, soft_key, [passcode dataUsingEncoding:NSUTF8StringEncoding], OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	}
	return c;
}

static void
my_la_cred(id self, SEL _cmd, long long type, void (^reply)(NSData *, NSError *))    /* credentialOfType:reply: (-9: the passcode) */
{
	NSData *d = soft(self);

	if (d == nil) {
		((void (*)(id, SEL, long long, id))o_la_cred)(self, _cmd, type, reply);
	} else if (reply != nil) {
		say("trace: the passcode taken out of its context (type %lld)", type);
		dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{ reply(d, nil); });
	}
}

static id
my_la_cred_e(id self, SEL _cmd, long long type, NSError **error)
{
	NSData *d = soft(self);

	return d != nil ? d : ((id (*)(id, SEL, long long, NSError **))o_la_cred_e)(self, _cmd, type, error);
}

static id
my_la_ext(id self, SEL _cmd)    /* externalizedContext: coreauthd's (a SEP context); none for ours */
{
	return soft(self) != nil ? nil : ((id (*)(id, SEL))o_la_ext)(self, _cmd);
}

static BOOL
my_la_setcred(id self, SEL _cmd, NSData *data, long long type)    /* PABSPasscodeManager's "createLAContext" */
{
	if (type == -9 && passcode_set() && passcode_matches(as_string(data))) {
		objc_setAssociatedObject(self, soft_key, [data copy], OBJC_ASSOCIATION_RETAIN_NONATOMIC);
		return YES;
	}
	return ((BOOL (*)(id, SEL, id, long long))o_la_setcred)(self, _cmd, data, type);
}

/* -[LAPSPasscodeChangeController verifyPasscode:completion:]: the passcode typed in the pane's gate, or the new one after a
 * change; Apple's makes an LAContext out of the SEP context (nil for ours) and asks coreauthd for it, waiting */
static void
my_cc_verify(id self, SEL _cmd, id passcode, void (^completion)(id, NSError *))
{
	NSString *p = as_string(passcode);

	if (!passcode_set()) {
		((void (*)(id, SEL, id, id))o_cc_verify)(self, _cmd, passcode, completion);
		return;
	}
	static long long wrong;
	BOOL right = passcode_matches(p);
	wrong = right ? 0 : wrong + 1;
	say("trace: passcode typed in Settings: %s", right ? "right" : "wrong");
	if (right) {
		id c = context_for(p);
		dispatch_async(dispatch_get_main_queue(), ^{ if (completion != nil) completion(c, nil); });
		return;
	}
	Class b = objc_getClass("LAPSErrorBuilder");
	SEL s = sel_registerName("invalidPasscodeErrorWithFailedAttemptsCount:");
	NSError *e = [b respondsToSelector:s] ? ((id (*)(id, SEL, long long))objc_msgSend)(b, s, wrong) : invalid_passcode_error();
	dispatch_async(dispatch_get_main_queue(), ^{ if (completion != nil) completion(nil, e); });
}

/* Stolen Device Protection's question to coreauthd (LARatchet) before a change: not here */
static void
my_auth(id self, SEL _cmd, void (^completion)(NSError *))
{
	if (completion != nil) completion(nil);
}

/* after a change iOS takes the passcode out for the iCloud keychain and shows Safety Check: ended here (the pane then only
 * closes its sheet; the passcode is stored by now) */
static id
my_sync(id self, SEL _cmd, id context)
{
	Class f = objc_getClass("NAFuture");
	NSError *e = [NSError errorWithDomain:@"com.hakios.passcode" code:-4 userInfo:nil];

	if ([f respondsToSelector:@selector(futureWithError:)]) {
		return ((id (*)(id, SEL, id))objc_msgSend)(f, @selector(futureWithError:), e);
	}
	id r = [[f alloc] init];
	if ([r respondsToSelector:@selector(finishWithError:)]) {
		((BOOL (*)(id, SEL, id))objc_msgSend)(r, @selector(finishWithError:), e);
		return r;
	}
	return ((id (*)(id, SEL, id))o_sync)(self, _cmd, context);
}

/* ---- the hooks, put in when their classes are there (Settings' bundles come late) --------------------------------- */

static BOOL done_sb, done_mc, done_la, done_ep, done_pabs, done_ctx, done_cc;

static void
hook_springboard(void)
{
	Class kb = objc_getClass("SBFMobileKeyBag"), auth = objc_getClass("SBFUserAuthenticationController");
	Class policy = objc_getClass("SBDefaultAuthenticationPolicy"), sec = objc_getClass("SBFSecureDisplayCoordinator");

	if (done_sb || kb == Nil || auth == Nil || policy == Nil) {
		return;
	}
	done_sb = YES;
	/* always: nothing may wipe this phone or block it for good, passcode or not */
	replace(auth, sel_registerName("deviceLockModelRequestsDeviceWipe:"), (IMP)my_no_wipe_req, &o_wipe_req);
	replace(policy, sel_registerName("wipeDeviceWithReason:"), (IMP)my_no_wipe, &o_wipe);
	replace(auth, sel_registerName("_isPermanentlyBlocked"), (IMP)my_never, &o_perm);
	replace(auth, sel_registerName("_isUserRequestedEraseEnabled"), (IMP)my_never, &o_erase);
	replace(objc_getClass("SBFDeviceLockOutController"), sel_registerName("isUserRequestedEraseEnabled"), (IMP)my_never, &o_lo_erase);
	/* the keybag: all of it or nothing (locked without a way to unlock must not happen) */
	BOOL ok = typed(kb, "unlockWithOptions:error:", "B32@0:8@16^@24");
	ok = typed(kb, "verifyWithOptions:error:", "B32@0:8@16^@24") && ok;
	ok = typed(kb, "lockSkippingGracePeriod:endingContinuityUnlock:", "v24@0:8B16B20") && ok;
	ok = typed(kb, "_queue_keyBagInfo", "@16@0:8") && ok;
	ok = typed(kb, "_queue_handleKeybagStatusChanged", "v16@0:8") && ok;
	ok = typed(kb, "_queue_firstUnlockOccurred", "v16@0:8") && ok;
	ok = typed(kb, "hasPasscodeSet", "B16@0:8") && ok;
	ok = typed(kb, "hasBeenUnlockedSinceBoot", "B16@0:8") && ok;
	ok = typed(auth, "_setModel:", "v24@0:8@16") && ok;
	ok = class_getInstanceVariable(kb, "_queue") != NULL && class_getInstanceVariable(auth, "_keybag") != NULL && ok;
	if (!ok) {
		say("SpringBoard's keybag is not as read: NO PASSCODE in SpringBoard");
		return;
	}
	replace(kb, sel_registerName("unlockWithOptions:error:"), (IMP)my_kb_unlock, &o_kb_unlock);
	replace(kb, sel_registerName("verifyWithOptions:error:"), (IMP)my_kb_verify, &o_kb_verify);
	replace(kb, sel_registerName("lockSkippingGracePeriod:endingContinuityUnlock:"), (IMP)my_kb_lock, &o_kb_lock);
	replace(kb, sel_registerName("_queue_keyBagInfo"), (IMP)my_kb_info, &o_kb_info);
	replace(kb, sel_registerName("hasPasscodeSet"), (IMP)my_kb_has, &o_kb_has);
	replace(kb, sel_registerName("hasBeenUnlockedSinceBoot"), (IMP)my_kb_first, &o_kb_first);
	replace(auth, sel_registerName("_setModel:"), (IMP)my_set_model, &o_set_model);
	if (typed(auth, "_setAuthState:", "v24@0:8q16")) {
		replace(auth, sel_registerName("_setAuthState:"), (IMP)my_set_state, &o_set_state);
	}
	/* (both or neither: "on" left out without its "off" is what hid the home screen) */
	if (typed(sec, "_setSecureRenderingEnabled:", "v20@0:8B16") && typed(sec, "activateForDisplayUUID:", "v24@0:8@16")) {
		replace(sec, sel_registerName("_setSecureRenderingEnabled:"), (IMP)my_secure, &o_secure);
		replace(sec, sel_registerName("activateForDisplayUUID:"), (IMP)my_activate, &o_activate);
	}
	sb_ok = YES;
	say("SpringBoard's keybag: played here");
}

static void
hook_mc(void)
{
	Class pm = objc_getClass("MCPasscodeManager"), pc = objc_getClass("MCProfileConnection");
	int n = 0;

	if (done_mc || pm == Nil || pc == Nil) {
		return;
	}
	done_mc = YES;
	n += replace(pm, @selector(isPasscodeSet), (IMP)my_is_set, &o_mcpm_set);
	n += replace(pc, @selector(isPasscodeSet), (IMP)my_is_set, &o_mcpc_set);
	n += replace(pm, @selector(unlockDeviceWithPasscode:outError:), (IMP)my_mc_unlock, &o_mcpm_unlock);
	n += replace(pc, @selector(unlockDeviceWithPasscode:outError:), (IMP)my_mc_unlock, &o_mcpc_unlock);
	n += replace(pc, @selector(effectiveValueForSetting:), (IMP)my_effective, &o_effective);
	n += replace(pc, @selector(unlockScreenTypeWithOutSimplePasscodeType:), (IMP)my_screen_type, &o_screen_type);
	if (in_prefs) {
		n += replace(pc, @selector(setValue:forSetting:passcode:), (IMP)my_setvalue, &o_setvalue);
		n += replace(pc, @selector(setValue:forSetting:passcode:completion:), (IMP)my_setvalue_c, &o_setvalue_c);
		n += replace(pc, @selector(setValue:forSetting:credentialSet:), (IMP)my_setcred, &o_setcred);
		n += replace(pc, @selector(setValue:forSetting:credentialSet:completion:), (IMP)my_setcred_c, &o_setcred_c);
		n += replace(pc, @selector(changePasscodeFrom:to:outError:), (IMP)my_change2, &o_change2);
		n += replace(pc, @selector(changePasscodeFrom:to:skipRecovery:outError:), (IMP)my_change3, &o_change3);
	}
	say("ManagedConfiguration: %d of %d hooked", n, in_prefs ? 12 : 6);
}

static void
hook_settings(void)
{
	Class ep = objc_getClass("LACSExtractablePassword"), pa = objc_getClass("LAPSPasscodePersistenceAdapter");
	Class pabs = objc_getClass("PABSPasscodeLockController"), la = objc_getClass("LAContext");
	Class cc = objc_getClass("LAPSPasscodeChangeController"), dto = objc_getClass("LAPSPasscodeChangeAuthorizerDTOAdapter");

	if (!done_ep && ep != Nil) {
		done_ep = YES;
		int n = 0;
		n += replace(ep, @selector(initWithData:error:), (IMP)my_ep_init, &o_ep_init);
		n += replace(ep, @selector(data:), (IMP)my_ep_data_err, &o_ep_data_err);
		n += replace(ep, @selector(data), (IMP)my_ep_data, &o_ep_data);
		n += replace(ep, @selector(contextRef), (IMP)my_ep_ctx, &o_ep_ctx);
		n += replace(ep, @selector(unsafeContextRef), (IMP)my_ep_uctx, &o_ep_uctx);
		n += replace(ep, @selector(withContextRef:), (IMP)my_ep_with, &o_ep_with);
		n += replace(ep, @selector(secureCopy), (IMP)my_ep_copy, &o_ep_copy);
		n += replace(ep, @selector(password), (IMP)my_ep_pw, &o_ep_pw);
		n += replace(ep, @selector(encodeWithCoder:), (IMP)my_ep_enc, &o_ep_enc);
		say("passwords without the SEP: %d of 9 hooked", n);
	}
	if (!done_ctx && la != Nil) {
		done_ctx = YES;
		int n = 0;
		n += replace(la, @selector(credentialOfType:reply:), (IMP)my_la_cred, &o_la_cred);
		n += replace(la, @selector(credentialOfType:error:), (IMP)my_la_cred_e, &o_la_cred_e);
		n += replace(la, @selector(externalizedContext), (IMP)my_la_ext, &o_la_ext);
		n += replace(la, @selector(setCredential:type:), (IMP)my_la_setcred, &o_la_setcred);
		say("contexts without coreauthd: %d of 4 hooked", n);
	}
	if (!done_cc && cc != Nil && dto != Nil) {
		done_cc = YES;
		int n = 0;
		n += replace(cc, @selector(verifyPasscode:completion:), (IMP)my_cc_verify, &o_cc_verify);
		n += replace(dto, @selector(authorizeWithCompletion:), (IMP)my_auth, &o_auth);
		say("passcode sheets: %d of 2 hooked", n);
	}
	if (!done_la && pa != Nil) {
		done_la = YES;
		int n = 0;
		n += replace(pa, @selector(hasPasscode), (IMP)my_pa_has, &o_pa_has);
		n += replace(pa, @selector(passcodeType), (IMP)my_pa_type, &o_pa_type);
		n += replace(pa, @selector(passcodeCreationDate), (IMP)my_pa_date, &o_pa_date);
		n += replace(pa, @selector(canChangePasscode), (IMP)my_pa_yes, &o_pa_can);
		n += replace(pa, @selector(canRemovePasscode:), (IMP)my_pa_canrm, &o_pa_canrm);
		n += replace(pa, @selector(changePasscode:to:enableRecovery:error:), (IMP)my_pa_change, &o_pa_change);
		n += replace(pa, @selector(verifyPasscode:userId:contextRef:), (IMP)my_pa_verify, &o_pa_verify);
		n += replace(pa, @selector(failedPasscodeAttempts), (IMP)my_pa_zero, &o_pa_failed);
		n += replace(pa, @selector(failedPasscodeAttemptsForUserId:), (IMP)my_pa_zero_u, &o_pa_failed_u);
		n += replace(pa, @selector(backoffTimeout), (IMP)my_pa_zero, &o_pa_backoff);
		n += replace(pa, @selector(backoffTimeoutForUserId:), (IMP)my_pa_zero_u, &o_pa_backoff_u);
		n += replace(pa, @selector(isPasscodeLockedOut), (IMP)my_pa_no, &o_pa_out);
		n += replace(pa, @selector(isPasscodeLockedOutForUserId:), (IMP)my_pa_no_u, &o_pa_out_u);
		n += replace(pa, @selector(isPasscodeRecoverySupported), (IMP)my_pa_no, &o_pa_rsup);    /* no recovery passcode here */
		n += replace(pa, @selector(isPasscodeRecoveryAvailable), (IMP)my_pa_no, &o_pa_ravail);
		n += replace(pa, @selector(isPasscodeRecoveryEnabled), (IMP)my_pa_no, &o_pa_renab);
		n += replace(pa, @selector(verifyNewPasscodeMeetsPlatformRequirements:error:), (IMP)my_pa_meets, &o_pa_meets);
		n += replace(pa, @selector(reportPasscodeDidChangeTo:completion:), (IMP)my_pa_report, &o_pa_report);
		n += replace(pa, @selector(defaultNewPasscodeType), (IMP)my_pa_dflt, &o_pa_dflt);
		n += replace(pa, @selector(simplestAllowedNewPasscodeType), (IMP)my_pa_simple, &o_pa_simple);
		say("Settings' passcode store: %d of 20 hooked", n);
	}
	if (!done_pabs && pabs != Nil) {
		done_pabs = YES;
		int n = 0;
		n += replace(pabs, @selector(isPasscodeSet), (IMP)my_is_set, &o_pabs_set);
		n += replace(pabs, @selector(_extractCredentialAndSyncKeychain:), (IMP)my_sync, &o_sync);
		/* turning it off asked for the Apple ID's password (PSUsedByHSA2Account): this passcode has nothing to do with it */
		n += replace(pabs, @selector(shouldPresentAppleIDAuthenticationForTogglingPasscode), (IMP)my_never, &o_appleid);
		say("Face ID & Passcode pane: %d of 3 hooked", n);
	}
}

static void
try_hooks(void)
{
	hook_mc();
	if (in_sb) {
		hook_springboard();
	} else {
		hook_settings();
	}
}

static void
image_added(const struct mach_header *mh, intptr_t slide)
{
	try_hooks();
}

static void
keypad_changed(void)    /* SBUICurrentPasscodeStyleForUser reads the passcode's kind again */
{
	NSString *const *name = (NSString *const *)dlsym(RTLD_DEFAULT, "MCUnlockScreenTypeDidChangeNotification");

	if (name != NULL && *name != nil) {
		notify_post((*name).UTF8String);
	}
}

/* Settings changed the passcode (or the grace period): the file again. The phone is in use when it is set the first time,
 * so it starts open; a note while one is set already changes nothing about the lock (any process can post it) */
static void
changed(void)
{
	forget_store();
	if (!in_sb) {
		return;
	}
	BOOL now = on();
	if (now != was_on) {
		was_on = now;
		if (now) {
			set_state(UNLOCKED);
			pin_since_start = YES;
			block_until = 0;
		}
		say("passcode %s in Settings", now ? "turned on" : "turned off");
	}
	keypad_changed();
	keybag_changed();
}

static BOOL
boot_arg(const char *word)
{
	char line[2048] = " ";
	size_t n = sizeof(line) - 2;

	if (sysctlbyname("kern.bootargs", line + 1, &n, NULL, 0) != 0) {
		return NO;
	}
	char *p = strstr(line, word);
	return p != NULL && p[-1] == ' ' && (p[strlen(word)] == '\0' || p[strlen(word)] == ' ');
}

/* SpringBoard starting again and again (whatever the cause): the sixth time within 4 minutes goes without the passcode */
static BOOL
starts_too_often(void)
{
	struct { char boot[40]; double at[5]; } v = { "", { 0 } }, w;
	char boot[40] = "";
	size_t n = sizeof(boot) - 1;
	double now = uptime();
	int fd;

	if (sysctlbyname("kern.bootsessionuuid", boot, &n, NULL, 0) != 0 || boot[0] == '\0') {
		return NO;
	}
	fd = open(STARTS, O_RDWR | O_CREAT | O_NOFOLLOW, 0600);
	if (fd < 0) {
		return NO;
	}
	if (read(fd, &v, sizeof(v)) != (ssize_t)sizeof(v) || strncmp(v.boot, boot, sizeof(boot)) != 0) {
		memset(&v, 0, sizeof(v));    /* (another boot) */
		memcpy(v.boot, boot, sizeof(boot));
	}
	BOOL often = v.at[4] > 0 && now - v.at[4] < 240;    /* the fifth start before this one */
	w = v;
	memcpy(&w.at[1], &v.at[0], 4 * sizeof(double));
	w.at[0] = now;
	pwrite(fd, &w, sizeof(w), 0);
	close(fd);
	return often;
}
__attribute__((constructor)) static void
hakios_passcode_init(void)
{
	in_sb = strcmp(getprogname(), "SpringBoard") == 0;
	in_prefs = strcmp(getprogname(), "Preferences") == 0;
	if (!in_sb && !in_prefs) {
		return;
	}
	/* the first boot of an image with this built in: the package is removed by tweaks-install.sh, then SpringBoard
	 * restarted; until then it is left alone (two sets of the same hooks) */
	if (access("/var/jb/usr/lib/TweakInject/EnablePasscode.dylib", F_OK) == 0) {
		say("Enable Passcode (the package) is still installed: left to it until it is removed");
		return;
	}
	@autoreleasepool {
		if (in_sb && boot_arg("nopin=1")) {
			int r = unlink(STORE);
			say("nopin=1: %s", r == 0 ? "the passcode was removed" : "there was no passcode");
		}
		if (in_sb && starts_too_often()) {
			say("SpringBoard started 6 times within 4 minutes: this time without the passcode");
			in_sb = NO;
			return;
		}
		set_state(passcode_set() ? LOCKED : UNLOCKED);    /* (always locked after a start of SpringBoard) */
		block_until = in_sb && passcode_set() ? uptime() + block_seconds(num(@"failedAttempts")) : 0;
		try_hooks();
		was_on = in_sb && on();
		_dyld_register_func_for_add_image(image_added);
		int token;
		notify_register_dispatch(CHANGED_NOTE, &token, dispatch_get_main_queue(), ^(int t) { changed(); });
		if (in_sb) {
			dispatch_async(dispatch_get_main_queue(), ^{    /* SpringBoard is up: "first unlock" told if iOS waits for it */
				was_on = on();
				if (was_on) keybag_changed();
			});
		}
		say("built in (libhakios-passcode 2): passcode %s", passcode_set() ? "set" : "not set");
	}
}
