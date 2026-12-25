/*
 * Tweaks' settings in Settings, built into the system (2026-11-24): libhakios-tweakprefs.dylib, put into Settings
 * (Preferences) by the kernel (etc/inject.conf).
 *
 * iOS 27's Settings root is a SwiftUI list (module SettingsApp: SettingsSidebarList / StaticSettingsSidebarListItemProvider);
 * PSUIPrefsListController / PrefsListController -- the only classes PreferenceLoader 2.2.6 hooks -- are gone, so its hook
 * never installs and no tweak's pane shows. Here a "Tweaks" row is added under the root list; it opens PreferenceLoader's
 * entries (/var/jb/Library/PreferenceLoader/Preferences/ *.plist) in a real PSListController, made with libprefs' own
 * -specifiersFromEntry:sourcePreferenceLoaderBundlePath:title:, so tweak bundles load exactly as they did before.
 * Lines on /dev/console: "hakios-tweakprefs: ...".
 *
 * 11-25: the root list is found by its SwiftUI host's class name (…CollectionViewListDataSource<SettingsApp.
 * SettingsSidebarListItemIdentifier>…): SwiftUI keeps .accessibilityIdentifier("…sidebar.collectionView") on its own
 * accessibility node, the UIKit view's accessibilityIdentifier stays nil (every boot of 11-24/25 logged id '(null)' and
 * never "sidebar collection view found", so the row was never added).
 *
 * 11-25 evening:
 * - The crash on "Done" (boot-r4-freeze.log: Preferences[386] "-[_UISystemGestureGateGestureRecognizer unload]:
 *   unrecognized selector", Preferences[390]/[391] SIGSEGV in objc_msgSend; frames -[PSListController
 *   _unloadBundleControllers] <- -[PSListController dealloc] <- -[PSRootController dealloc]) was NOT the dismissal: it is
 *   every release of a list filled by libprefs. iOS 27's _SpecifiersFromPlistWithCapabilities (ARC) stores an AUTORELEASED
 *   NSMutableArray into its bundleControllers out-parameter when that is nil; libprefs (MRC) hands it &_bundleControllers,
 *   so the list's ivar keeps an unretained array that is freed at the next pool drain and messaged again in -dealloc.
 *   Fix: the list's _bundleControllers is given a retained array BEFORE libprefs runs (then SpecifiersFromPlist only adds to
 *   it), for this list, for every list a tweak fills through libprefs (wrapper on the libprefs category method) and for
 *   every list of a tweak's own class (-[PSListController init]; Shuffle calls SpecifiersFromPlist itself).
 * - The list is PUSHED onto Settings' own navigation controller (system back arrow, like every pane), not presented in a
 *   PSRootController with "Done". It and every list pushed from it use Preferences' default coordinators
 *   (PSListControllerDefaultNavigationCoordinator: plain UIKit show/push), not SettingsHostUI's, which would hand a push to
 *   SwiftUI's navigation path ("managed navigation stack") and could drop the UIKit-pushed panes from the stack.
 *   11-25 night: that push was no UIKit push. Settings' stack (SwiftUI.UIKitNavigationController) hands every foreign
 *   -pushViewController:animated: to Settings' UINavigationPresentationAdaptor (SettingsNavigationSplitViewState,
 *   Preferences 0x1000c73xx), which appends a PreferencesControllerRecipe to the navigation path of the DETAIL stack. With no
 *   sidebar row selected that stack's root is empty: SwiftUI showed [list, blank detail root, Tweaks] = the blank page on the
 *   way back. SwiftUI's own pushes go through -_swiftui_pushViewController:animated: (the same method with the adaptor
 *   switched off); the Tweaks list and everything pushed above it now use that one: [list, Tweaks, ...], no path, no
 *   selection. SwiftUI touches the stack again only when its own content changes (NavigationStackCoordinator compares
 *   structural seeds; will/didShow only act when the stack is SHORTER than its content); if it then pushes a pane of its
 *   own above Tweaks (a settings link opened meanwhile), ours are taken out first so that its count stays right.
 * - The row uses Shuffle's own "Tweaks" icon (shuffle.bundle/tweak.png), the corner radius UIKit gives its inset grouped lists
 *   (_UITableInsetGroupedStyleDefaultCornerRadius: 26 pt with Solarium on a phone) and a chevron.
 *
 * 2026-12-20: a second row in the same card, GitHub: where this port comes from. The card is as wide, its rows are as high and it
 * is as far from the list as Apple's: that is read from the list's layout now. Before, a rounded view was looked for to copy,
 * none was ever found on iOS 27, and fixed numbers were used (16 pt from the sides, 24 pt apart): a little too wide and too far.
 */
#import <Foundation/Foundation.h>
#import <UIKit/UIKit.h>
#import <objc/runtime.h>
#import <objc/message.h>
#import <dlfcn.h>
#include <fcntl.h>
#include <mach/mach.h>
#include <sys/stat.h>
#include <unistd.h>

extern kern_return_t bootstrap_look_up(mach_port_t bp, const char *service_name, mach_port_t *sp);

#define PL_DIR   @"/var/jb/Library/PreferenceLoader/Preferences"
#define LIBPREFS "/var/jb/usr/lib/libprefs.dylib"
#define SHUFFLE_BUNDLE @"/var/jb/Library/PreferenceBundles/shuffle.bundle"   // its "tweak" image = Shuffle's Tweaks icon
#define ICON_FILE @"/hakios/share/tweaks-icon/tweak@3x.png"   // the same picture built in (root26-darwin.sh, 11-26): without Shuffle too
#define SIDEBAR  @"com.apple.settings.sidebar.collectionView"   // string in Preferences.app (SettingsApp)
#define SIDEBAR_HOST "SettingsSidebarListItemIdentifier"           // in the class name of the list's SwiftUI host view
#define CARD_TAG 0x7EA5                                          // holds both rows
#define CHEVRON_TAG 0x7EA6
#define PORT_ICON @"/hakios/share/port-icon/github@3x.png"       // (darwin/userland/port-icon)
#define PORT_URL  @"https://github.com/melvincarroz"
// a row of Apple's, measured in a screenshot of iOS 27.0's Settings (points)
#define ICON_X 18
#define TITLE_X 60                                               // the line between two rows starts here too
#define LINE_END 20                                              // from the right
#define CHEVRON_END 30                                           // its picture's left side, from the right
#define INSET_TRIES 6                                            // contentInset given up after this many SwiftUI resets
#define ICON_PT 28                                               // Settings asks IconServices for 28x28 pt icons (log)
#define SUI_NAV  "_TtC7SwiftUI25UIKitNavigationController"        // Settings' stack; its push hands over to Settings' adaptor
#define ROW_RADIUS 26                                            // _UITableInsetGroupedStyleDefaultCornerRadius, Solarium

static void say(NSString *fmt, ...) NS_FORMAT_FUNCTION(1, 2);
static void
say(NSString *fmt, ...)
{
	static int said;
	if (said++ > 160) {
		return;
	}
	va_list ap;
	va_start(ap, fmt);
	NSString *s = [[NSString alloc] initWithFormat:fmt arguments:ap];
	va_end(ap);
	NSString *line = [NSString stringWithFormat:@"hakios-tweakprefs: %@\n", s];
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
	if (fd >= 0) {
		const char *c = line.UTF8String;
		(void)write(fd, c, strlen(c));
		close(fd);
	}
}

static BOOL
replace(Class cls, SEL sel, IMP mine, IMP *orig)
{
	Method m = cls != Nil ? class_getInstanceMethod(cls, sel) : NULL;
	if (m == NULL) {
		return NO;
	}
	*orig = method_getImplementation(m);
	if (!class_addMethod(cls, sel, mine, method_getTypeEncoding(m))) {
		method_setImplementation(class_getInstanceMethod(cls, sel), mine);
	}
	return YES;
}

static void
set_ivar(id obj, Class owner, const char *name, id value)       // a strong ivar of PSListController / PSViewController (ARC)
{
	Ivar iv = owner != Nil ? class_getInstanceVariable(owner, name) : NULL;
	if (iv != NULL && obj != nil) {
		object_setIvarWithStrongDefault(obj, iv, value);
	}
}

// ---------- libprefs on iOS 27: the list keeps its bundle controllers ----------

// a retained (empty) array in _bundleControllers before SpecifiersFromPlist sees &_bundleControllers: it then only adds to it
static void
keep_bundle_controllers(id list)
{
	Ivar iv = class_getInstanceVariable(objc_getClass("PSListController"), "_bundleControllers");
	if (iv == NULL || list == nil) {
		return;
	}
	__unsafe_unretained id have = object_getIvar(list, iv);
	if (have == nil) {
		object_setIvarWithStrongDefault(list, iv, [NSMutableArray array]);
	}
}

static IMP orig_from_entry;
static id
my_from_entry(id self, SEL _cmd, id entry, id path, id title)
{
	keep_bundle_controllers(self);
	return ((id (*)(id, SEL, id, id, id))orig_from_entry)(self, _cmd, entry, path, title);
}

// tweaks that call SpecifiersFromPlist themselves with &_bundleControllers (Shuffle's shuffle.dylib dlsyms
// "SpecifiersFromPlist" and names "_bundleControllers") get the same: every list whose class is not Apple's (not in
// /System, /usr/lib or /Applications, or made at run time like ours) starts with a retained array. -[PSListController init] is the
// designated one on 27 (-initForContentSize: only calls it).
typedef id __attribute__((ns_returns_retained)) (*init_imp_t)(id __attribute__((ns_consumed)), SEL);
static init_imp_t orig_list_init;
static id __attribute__((ns_returns_retained))
my_list_init(id __attribute__((ns_consumed)) self, SEL _cmd)
{
	id me = orig_list_init(self, _cmd);
	const char *img = me != nil ? class_getImageName(object_getClass(me)) : NULL;
	if (me != nil && (img == NULL || (strncmp(img, "/System/", 8) != 0 && strncmp(img, "/usr/lib/", 9) != 0 &&
	    strncmp(img, "/Applications/", 14) != 0))) {
		keep_bundle_controllers(me);
	}
	return me;
}

// once libprefs is loaded (PreferenceLoader loads it; tweak_specifiers dlopens it): every list a tweak fills through it is safe
static void
wrap_libprefs(void)
{
	static BOOL done;
	SEL sel = sel_registerName("specifiersFromEntry:sourcePreferenceLoaderBundlePath:title:");
	Class ps = objc_getClass("PSListController");
	if (done || ps == Nil || class_getInstanceMethod(ps, sel) == NULL) {
		return;
	}
	done = replace(ps, sel, (IMP)my_from_entry, &orig_from_entry);
	say(@"libprefs: %s (its lists keep a retained bundle-controller array; iOS 27 hands back an autoreleased one)",
	    done ? "wrapped" : "NOT wrapped");
}

// ---------- the list: HKTweaksListController : PSListController (made at run time, no Preferences headers) ----------

static NSArray *
tweak_specifiers(id list)
{
	if (dlopen(LIBPREFS, RTLD_NOW) == NULL) {               // normally already loaded by PreferenceLoader.dylib
		say(@"libprefs: %s", dlerror());
	}
	wrap_libprefs();
	SEL fromEntry = sel_registerName("specifiersFromEntry:sourcePreferenceLoaderBundlePath:title:");
	SEL passes = sel_registerName("environmentPassesPreferenceLoaderFilter:");
	Class spec = objc_getClass("PSSpecifier");
	NSMutableArray *out = [NSMutableArray array];
	NSArray *items = [[[NSFileManager defaultManager] contentsOfDirectoryAtPath:PL_DIR error:NULL]
	    sortedArrayUsingSelector:@selector(localizedCaseInsensitiveCompare:)];

	keep_bundle_controllers(list);                           // also if the wrapper could not be put in
	for (NSString *item in items) {
		if (![item.pathExtension isEqualToString:@"plist"]) {
			continue;
		}
		NSString *full = [PL_DIR stringByAppendingPathComponent:item];
		NSDictionary *pl = [NSDictionary dictionaryWithContentsOfFile:full];
		NSDictionary *entry = pl[@"entry"];
		if (![entry isKindOfClass:[NSDictionary class]]) {
			continue;
		}
		id filter = pl[@"filter"] ?: pl[@"pl_filter"];
		if (filter != nil && [spec respondsToSelector:passes] &&
		    !((BOOL (*)(id, SEL, id))objc_msgSend)(spec, passes, filter)) {
			continue;
		}
		if (![list respondsToSelector:fromEntry]) {
			say(@"libprefs category missing -- %@ skipped", item);
			continue;
		}
		NSArray *s = ((id (*)(id, SEL, id, id, id))objc_msgSend)(list, fromEntry, entry,
		    [full stringByDeletingLastPathComponent], [item stringByDeletingPathExtension]);
		say(@"%@: %lu specifier(s)", item, (unsigned long)s.count);
		if (s.count > 0) {
			[out addObjectsFromArray:s];
		}
	}
	return out;
}

static id
hk_specifiers(id self, SEL _cmd)
{
	(void)_cmd;
	Ivar iv = class_getInstanceVariable(objc_getClass("PSListController"), "_specifiers");
	id have = iv != NULL ? object_getIvar(self, iv) : nil;
	if (have == nil) {
		NSMutableArray *all = [tweak_specifiers(self) mutableCopy];
		if (all.count == 0) {
			id empty = ((id (*)(id, SEL, id))objc_msgSend)(objc_getClass("PSSpecifier"),
			    sel_registerName("groupSpecifierWithName:"), @"No tweak settings installed");
			[all addObject:empty];
		}
		have = all;
		if (iv != NULL) {
			object_setIvarWithStrongDefault(self, iv, have);   // retains, also if the layout is unknown
		}
	}
	return have;
}

// -dealloc: the line after super's -dealloc (which runs -_unloadBundleControllers) = it went through
static void
hk_dealloc(__unsafe_unretained id self, SEL _cmd)
{
	Ivar iv = class_getInstanceVariable(objc_getClass("PSListController"), "_bundleControllers");
	__unsafe_unretained NSArray *bc = iv != NULL ? object_getIvar(self, iv) : nil;
	unsigned long n = (unsigned long)bc.count;
	((void (*)(id, SEL))class_getMethodImplementation(objc_getClass("PSListController"), _cmd))(self, _cmd);
	say(@"Tweaks list released (%lu bundle controller(s) unloaded): no crash", n);
}

// ---------- pushes from the list and below it: Preferences' default (UIKit) coordinators ----------

static Class hk_coordinator_class(void);

// a list pushed from the Tweaks list (a tweak's pane) gets the same coordinators, so its own pushes stay plain UIKit too
static void
use_default_coordinators(id list)
{
	Class ps = objc_getClass("PSListController");
	Class pv = objc_getClass("PSViewController");
	Class nc = hk_coordinator_class();
	Class vc = objc_getClass("PSViewControllerDefaultNavigationCoordinator");
	Class ac = objc_getClass("PSListControllerDefaultSpecifierActionCoordinator");
	// PSViewController keeps a coordinator of its own (same ivar name; a pane that is no list pushes through it):
	// SettingsHostUI's asks the navigation controller for Settings' proxy and appends to the path
	if (pv != Nil && vc != Nil && [list isKindOfClass:pv]) {
		set_ivar(list, pv, "_navigationCoordinator", [[vc alloc] init]);
	}
	if (ps == Nil || ![list isKindOfClass:ps]) {
		return;
	}
	if (nc != Nil) {
		set_ivar(list, ps, "_navigationCoordinator", [[nc alloc] init]);
	}
	if (ac != Nil) {
		set_ivar(list, ps, "_specifierActionCoordinator", [[ac alloc] init]);
	}
}

static IMP default_push;
static void
hk_push(id self, SEL _cmd, id list, id vc, id root, id applicator, BOOL animated)
{
	use_default_coordinators(vc);
	say(@"push from %@: %@", NSStringFromClass([list class]), NSStringFromClass([vc class]));
	((void (*)(id, SEL, id, id, id, id, BOOL))default_push)(self, _cmd, list, vc, root, applicator, animated);
}

// HKTweaksNavigationCoordinator : PSListControllerDefaultNavigationCoordinator (Preferences.framework, iOS 27): its push =
// the default one (showViewController:sender: on the list, i.e. a push on the list's navigation controller)
static Class
hk_coordinator_class(void)
{
	static Class cls;
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		Class base = objc_getClass("PSListControllerDefaultNavigationCoordinator");
		SEL sel = sel_registerName("listController:pushViewController:givenRootController:"
		    "withModalStylePopupStateApplicator:animated:");
		Method m = base != Nil ? class_getInstanceMethod(base, sel) : NULL;
		if (m == NULL) {
			say(@"PSListControllerDefaultNavigationCoordinator missing: Settings' own coordinator is kept");
			return;
		}
		default_push = method_getImplementation(m);
		cls = objc_allocateClassPair(base, "HKTweaksNavigationCoordinator", 0);
		class_addMethod(cls, sel, (IMP)hk_push, method_getTypeEncoding(m));
		objc_registerClassPair(cls);
	});
	return cls;
}

static Class
tweaks_class(void)
{
	static Class cls;
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		Class base = objc_getClass("PSListController");
		if (base == Nil) {
			return;
		}
		cls = objc_allocateClassPair(base, "HKTweaksListController", 0);
		Method m = class_getInstanceMethod(base, sel_registerName("specifiers"));
		class_addMethod(cls, sel_registerName("specifiers"), (IMP)hk_specifiers, method_getTypeEncoding(m));
		Method d = class_getInstanceMethod([NSObject class], sel_registerName("dealloc"));
		class_addMethod(cls, sel_registerName("dealloc"), (IMP)hk_dealloc, method_getTypeEncoding(d));
		objc_registerClassPair(cls);
	});
	return cls;
}

// ---------- Settings' stack: pushes of and above the Tweaks list bypass Settings' adaptor ----------

typedef void (*push_imp_t)(id, SEL, id, BOOL);
static IMP orig_push, orig_sui_push;                             // -[UIKitNavigationController push… / _swiftui_push…]
static int direct_push;                                          // > 0: one of ours is on its way (main thread)

static NSString *
stack_text(UINavigationController *nav)
{
	NSMutableArray *a = [NSMutableArray array];
	for (UIViewController *v in nav.viewControllers) {
		NSString *n = NSStringFromClass([v class]);
		[a addObject:n.length > 44 ? [n substringToIndex:44] : n];
	}
	return [NSString stringWithFormat:@"[%@]", [a componentsJoinedByString:@" | "]];
}

// index of the Tweaks list in a stack, or NSNotFound
static NSUInteger
our_index(UINavigationController *nav)
{
	Class lc = tweaks_class();
	NSArray *vcs = nav.viewControllers;
	for (NSUInteger i = 0; lc != Nil && i < vcs.count; i++) {
		if ([vcs[i] isKindOfClass:lc]) {
			return i;
		}
	}
	return NSNotFound;
}

// a real UIKit push: SwiftUI's own way if it is there, else UINavigationController's method without SwiftUI's override
static void
push_direct(UINavigationController *nav, UIViewController *vc, BOOL animated)
{
	SEL sui = sel_registerName("_swiftui_pushViewController:animated:");
	Class sn = objc_getClass(SUI_NAV);
	if (sn == Nil || ![nav isKindOfClass:sn]) {
		[nav pushViewController:vc animated:animated];           // a plain UIKit stack: nothing in between
		return;
	}
	direct_push++;
	if ([nav respondsToSelector:sui]) {
		((push_imp_t)objc_msgSend)(nav, sui, vc, animated);
	} else {
		SEL p = @selector(pushViewController:animated:);
		((push_imp_t)class_getMethodImplementation([UINavigationController class], p))(nav, p, vc, animated);
	}
	direct_push--;
}

// any push (a tweak's pane, -showViewController:sender:, a tweak's own code) while the Tweaks list is in the stack
static void
my_push(UINavigationController *self, SEL _cmd, UIViewController *vc, BOOL animated)
{
	if (direct_push > 0 || vc == nil || our_index(self) == NSNotFound) {
		((push_imp_t)orig_push)(self, _cmd, vc, animated);
		return;
	}
	use_default_coordinators(vc);
	push_direct(self, vc, animated);
	say(@"pushed above Tweaks: %@", stack_text(self));
}

// SwiftUI pushes a pane of its own while ours are in the stack: ours go first
static void
my_sui_push(UINavigationController *self, SEL _cmd, UIViewController *vc, BOOL animated)
{
	SEL set = sel_registerName("_swiftui_setViewControllers:animated:");
	NSUInteger at = direct_push > 0 || vc == nil ? NSNotFound : our_index(self);
	if (at == NSNotFound || at == 0 || ![self respondsToSelector:set]) {
		((push_imp_t)orig_sui_push)(self, _cmd, vc, animated);
		return;
	}
	NSArray *all = [[self.viewControllers subarrayWithRange:NSMakeRange(0, at)] arrayByAddingObject:vc];
	say(@"Settings pushes %@: the Tweaks panes are taken out of the stack", NSStringFromClass([vc class]));
	((push_imp_t)objc_msgSend)(self, set, all, animated);
}

static BOOL
hook_stack(void)
{
	static BOOL done;
	Class sn = objc_getClass(SUI_NAV);
	if (!done && sn != Nil) {
		done = replace(sn, @selector(pushViewController:animated:), (IMP)my_push, &orig_push);
		replace(sn, sel_registerName("_swiftui_pushViewController:animated:"), (IMP)my_sui_push, &orig_sui_push);
	}
	return done;
}

// ---------- the entry point: a "Tweaks" row under the SwiftUI root list ----------

static UIViewController *
owner_of(UIView *v)
{
	for (UIResponder *r = v; r != nil; r = r.nextResponder) {
		if ([r isKindOfClass:[UIViewController class]]) {
			return (UIViewController *)r;
		}
	}
	return nil;
}

static __weak UINavigationController *modal_nav;                 // only if no navigation controller was found

@interface HKTweaksTarget : NSObject
+ (void)open:(UIControl *)sender;
+ (void)openPort:(UIControl *)sender;
+ (void)present:(UIViewController *)list over:(UIViewController *)host sender:(UIView *)sender;
+ (void)close:(id)sender;
@end

@implementation HKTweaksTarget
+ (void)open:(UIControl *)sender
{
	Class lc = tweaks_class();
	if (lc == Nil) {
		say(@"PSListController missing");
		return;
	}
	UIViewController *host = owner_of(sender);
	UINavigationController *nav = host.navigationController;
	for (UIViewController *p = host; nav == nil && p != nil; p = p.parentViewController) {
		if ([p isKindOfClass:[UINavigationController class]]) {
			nav = (UINavigationController *)p;
		}
	}
	if (nav != nil && (nav.transitionCoordinator != nil || [nav.topViewController isKindOfClass:lc])) {
		return;                                          // a second tap while the first push runs
	}

	UIViewController *list = [[lc alloc] init];
	list.title = @"Tweaks";
	list.navigationItem.largeTitleDisplayMode = UINavigationItemLargeTitleDisplayModeNever;
	use_default_coordinators(list);
	keep_bundle_controllers(list);

	if (nav != nil && hook_stack()) {
		say(@"stack before: %@ (%@, split %@)", stack_text(nav), NSStringFromClass([nav class]),
		    nav.splitViewController == nil ? @"none" : nav.splitViewController.collapsed ? @"collapsed" : @"expanded");
		push_direct(nav, list, YES);
		say(@"stack after: %@", stack_text(nav));
		if ([nav.viewControllers containsObject:list]) {
			__weak UINavigationController *wnav = nav;
			dispatch_async(dispatch_get_main_queue(), ^{       // SwiftUI took it out again at once? then the sheet
				if (wnav != nil && list.parentViewController == nil && ![wnav.viewControllers containsObject:list]) {
					say(@"SwiftUI dropped the Tweaks list: %@", stack_text(wnav));
					[HKTweaksTarget present:list over:host sender:sender];
				}
			});
			dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 1500 * NSEC_PER_MSEC), dispatch_get_main_queue(), ^{
				say(@"stack 1.5 s later: %@", stack_text(wnav));
			});
			return;
		}
		say(@"the push was refused");
	}
	[HKTweaksTarget present:list over:host sender:sender];
}

+ (void)openPort:(UIControl *)sender
{
	(void)sender;
	[UIApplication.sharedApplication openURL:[NSURL URLWithString:PORT_URL] options:@{} completionHandler:nil];
}

// the fallback (no stack above the root list, SwiftUI's class unknown, push refused or undone): a sheet with a plain stack
+ (void)present:(UIViewController *)list over:(UIViewController *)host sender:(UIView *)sender
{
	if (list.parentViewController != nil) {
		return;                                          // it is in a stack after all
	}
	UINavigationController *n = [[UINavigationController alloc] initWithRootViewController:list];
	list.navigationItem.rightBarButtonItem = [[UIBarButtonItem alloc]
	    initWithBarButtonSystemItem:UIBarButtonSystemItemClose target:[HKTweaksTarget class] action:@selector(close:)];
	UIViewController *top = host ?: sender.window.rootViewController;
	while (top.presentedViewController != nil) {
		top = top.presentedViewController;
	}
	modal_nav = n;
	[top presentViewController:n animated:YES completion:nil];
	say(@"Tweaks list presented modally over %@", NSStringFromClass([top class]));
}

+ (void)close:(id)sender
{
	(void)sender;
	UINavigationController *n = modal_nav;
	if (n.presentingViewController != nil && n.presentedViewController == nil && n.transitionCoordinator == nil) {
		[n.presentingViewController dismissViewControllerAnimated:YES completion:nil];
	}
}
@end

static UIImage *
icon_sized(UIImage *img)
{
	CGSize sz = CGSizeMake(ICON_PT, ICON_PT);
	return [[[[UIGraphicsImageRenderer alloc] initWithSize:sz] imageWithActions:^(UIGraphicsImageRendererContext *c) {
		(void)c;
		[img drawInRect:CGRectMake(0, 0, sz.width, sz.height)];
	}] imageWithRenderingMode:UIImageRenderingModeAlwaysOriginal];
}

static UIImage *
port_icon(void)
{
	UIImage *img = [UIImage imageWithContentsOfFile:PORT_ICON];
	return img != nil ? icon_sized(img) : [UIImage systemImageNamed:@"link"];
}

static UIImage *
row_icon(void)
{
	static UIImage *icon;
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		UIImage *img = [UIImage imageWithContentsOfFile:ICON_FILE];
		NSString *from = @"built in";
		if (img == nil) {
			NSBundle *b = [NSBundle bundleWithPath:SHUFFLE_BUNDLE];
			img = b != nil ? [UIImage imageNamed:@"tweak" inBundle:b compatibleWithTraitCollection:nil] : nil;
			from = @"shuffle.bundle";
		}
		if (img != nil) {
			icon = icon_sized(img);
			say(@"row icon: Shuffle's Tweaks icon (%@, %.0fx%.0f, scale %.0f)", from, img.size.width,
			    img.size.height, img.scale);
		} else {
			icon = [UIImage systemImageNamed:@"wrench.and.screwdriver.fill"];
			say(@"row icon: %@ and %@/tweak.png missing -- SF symbol used", ICON_FILE, SHUFFLE_BUNDLE);
		}
	});
	return icon;
}

// the arrow of Apple's rows (no SF Symbol at any size or weight is the same)
static UIImage *
chevron(void)
{
	UIImage *img = [[[UIGraphicsImageRenderer alloc] initWithSize:CGSizeMake(8, 13)]
	    imageWithActions:^(UIGraphicsImageRendererContext *c) {
		(void)c;
		UIBezierPath *p = [UIBezierPath bezierPath];
		[p moveToPoint:CGPointMake(1.5, 1.5)];
		[p addLineToPoint:CGPointMake(6.5, 6.5)];
		[p addLineToPoint:CGPointMake(1.5, 11.5)];
		p.lineWidth = 1.875;
		p.lineCapStyle = kCGLineCapRound;
		p.lineJoinStyle = kCGLineJoinRound;
		[p stroke];
	}];
	return [img imageWithRenderingMode:UIImageRenderingModeAlwaysTemplate].imageFlippedForRightToLeftLayoutDirection;
}

static UIButton *
make_row(NSString *title, UIImage *icon, SEL action)
{
	UIButton *b = [UIButton buttonWithType:UIButtonTypeSystem];
	UIButtonConfiguration *c = [UIButtonConfiguration grayButtonConfiguration];
	c.title = title;
	c.image = icon;
	c.imagePadding = TITLE_X - ICON_X - ICON_PT;
	c.baseForegroundColor = UIColor.labelColor;
	c.titleTextAttributesTransformer = ^NSDictionary *(NSDictionary *in) {
		NSMutableDictionary *o = [in mutableCopy];
		o[NSFontAttributeName] = [UIFont preferredFontForTextStyle:UIFontTextStyleBody];
		return o;
	};
	c.background.backgroundColor = UIColor.secondarySystemGroupedBackgroundColor;
	c.background.cornerRadius = 0;                               // (the card has the corners)
	c.cornerStyle = UIButtonConfigurationCornerStyleFixed;
	c.contentInsets = NSDirectionalEdgeInsetsMake(10, ICON_X, 10, 40);
	b.configuration = c;
	b.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeading;
	UIImageView *chev = [[UIImageView alloc] initWithImage:chevron()];
	chev.tintColor = UIColor.tertiaryLabelColor;
	chev.userInteractionEnabled = NO;
	chev.tag = CHEVRON_TAG;
	[b addSubview:chev];
	[b addTarget:[HKTweaksTarget class] action:action forControlEvents:UIControlEventTouchUpInside];
	return b;
}

// one section of the list, as Apple's: rounded, its rows below each other with a line between them
@interface HKRowsCard : UIView
@property (nonatomic, strong) NSArray<UIButton *> *rows;
@property (nonatomic, strong) UIView *line;
@end

@implementation HKRowsCard
- (void)layoutSubviews
{
	[super layoutSubviews];
	BOOL rtl = self.effectiveUserInterfaceLayoutDirection == UIUserInterfaceLayoutDirectionRightToLeft;
	CGFloat w = self.bounds.size.width, h = self.bounds.size.height / self.rows.count, y = 0;
	for (UIButton *row in self.rows) {
		UIView *chev = [row viewWithTag:CHEVRON_TAG];
		CGSize cs = chev.intrinsicContentSize;
		row.frame = CGRectMake(0, y, w, h);
		chev.frame = CGRectMake(rtl ? CHEVRON_END - cs.width : w - CHEVRON_END, (h - cs.height) / 2, cs.width, cs.height);
		y += h;
	}
	self.line.frame = CGRectMake(rtl ? LINE_END : TITLE_X, h - 1, w - TITLE_X - LINE_END, 1);
}
@end

static HKRowsCard *
make_card(void)
{
	HKRowsCard *card = [HKRowsCard new];
	card.tag = CARD_TAG;
	card.backgroundColor = UIColor.secondarySystemGroupedBackgroundColor;
	card.layer.cornerRadius = ROW_RADIUS;
	card.layer.cornerCurve = @"continuous";                      // (kCACornerCurveContinuous, without QuartzCore)
	card.clipsToBounds = YES;
	card.rows = @[ make_row(@"Tweaks", row_icon(), @selector(open:)), make_row(@"GitHub", port_icon(), @selector(openPort:)) ];
	for (UIButton *row in card.rows) {
		[card addSubview:row];
	}
	card.line = [UIView new];
	card.line.backgroundColor = UIColor.separatorColor;
	card.line.userInteractionEnabled = NO;
	[card addSubview:card.line];
	return card;
}

// Settings' root list? Answer kept per view once it has a host (the host is its superview = nextResponder).
static char kSidebarKey, kInsetKey, kBottomKey;
static BOOL
is_sidebar(UICollectionView *cv)
{
	NSNumber *known = objc_getAssociatedObject(cv, &kSidebarKey);
	if (known != nil) {
		return known.boolValue;
	}
	if ([cv.accessibilityIdentifier isEqualToString:SIDEBAR]) {
		objc_setAssociatedObject(cv, &kSidebarKey, @YES, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
		return YES;
	}
	UIView *host = cv.superview;
	if (host == nil) {
		return NO;                                       // not decided yet: asked again on the next layout
	}
	UIResponder *next = cv.nextResponder;                // the one the logs showed (same view as the superview here)
	BOOL yes = strstr(class_getName([host class]), SIDEBAR_HOST) != NULL ||
	           (next != nil && strstr(class_getName([next class]), SIDEBAR_HOST) != NULL);
	objc_setAssociatedObject(cv, &kSidebarKey, @(yes), OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	return yes;
}

// Apple's rows in this very list, from its layout: where the last one ends, how wide and high it is, and the smallest space
// between two sections (one with a text under it is further from the next)
struct rows_look {
	CGFloat x, width, height, end, gap;
};

static BOOL
rows_look(UICollectionView *cv, struct rows_look *l)
{
	CGFloat before = 0;
	BOOL any = NO;

	*l = (struct rows_look){ 0 };
	for (NSInteger s = 0; s < cv.numberOfSections; s++) {
		NSInteger n = [cv numberOfItemsInSection:s];
		if (n == 0) {
			continue;
		}
		CGRect first = [cv layoutAttributesForItemAtIndexPath:[NSIndexPath indexPathForItem:0 inSection:s]].frame;
		CGRect last = [cv layoutAttributesForItemAtIndexPath:[NSIndexPath indexPathForItem:n - 1 inSection:s]].frame;
		if (last.size.width < 1 || last.size.height < 1) {
			continue;
		}
		CGFloat gap = first.origin.y - before;
		if (any && gap >= 4 && (l->gap == 0 || gap < l->gap)) {
			l->gap = gap;
		}
		before = CGRectGetMaxY(last);
		any = YES;
		l->x = last.origin.x;
		l->width = last.size.width;
		l->height = last.size.height;
		l->end = before;
	}
	return any && l->x >= 4 && l->gap <= 60 && l->height >= 36 && l->height <= 100 && l->width >= cv.bounds.size.width / 2;
}

// the rows under the last section; idempotent (runs from UIKit's and from SwiftUI's own layoutSubviews)
static void
place_rows(UICollectionView *self)
{
	if (!is_sidebar(self)) {
		return;
	}
	HKRowsCard *card = [self viewWithTag:CARD_TAG];
	if (card == nil) {
		card = make_card();
		[self addSubview:card];
		say(@"sidebar collection view found: %@ in %@; Tweaks and GitHub added", NSStringFromClass([self class]),
		    NSStringFromClass([self.superview class]));
	}
	struct rows_look l;
	BOOL read = rows_look(self, &l);
	if (!read) {                                             // the list is not there yet, or not as it was
		UIEdgeInsets m = self.layoutMargins;
		l = (struct rows_look){ .x = m.left, .width = self.bounds.size.width - m.left - m.right, .height = 52,
		    .end = self.contentSize.height };
	}
	if (l.gap == 0) {
		l.gap = 20;
	}
	static CGFloat said;
	if (read && said != l.x + l.gap * 1000) {
		said = l.x + l.gap * 1000;
		say(@"rows: x %.1f, width %.1f of %.1f, height %.1f, %.1f apart, last ends at %.1f of %.1f", l.x, l.width,
		    self.bounds.size.width, l.height, l.gap, l.end, self.contentSize.height);
	}

	CGRect f = CGRectMake(l.x, l.end + l.gap, l.width, l.height * card.rows.count);
	if (!CGRectEqualToRect(card.frame, f)) {
		card.frame = f;
	}

	NSNumber *bottom = objc_getAssociatedObject(self, &kBottomKey);       // the list's own, before ours
	UIEdgeInsets in = self.contentInset;
	if (bottom == nil) {
		bottom = @(in.bottom);
		objc_setAssociatedObject(self, &kBottomKey, bottom, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	}
	CGFloat need = ceil(CGRectGetMaxY(f) + l.gap - self.contentSize.height) + bottom.doubleValue;
	if (read && in.bottom < need) {                          // room for the rows (SwiftUI may reset it)
		NSUInteger tries = [objc_getAssociatedObject(self, &kInsetKey) unsignedIntegerValue];
		if (tries < INSET_TRIES) {                       // never fight SwiftUI in a loop (watchdog)
			objc_setAssociatedObject(self, &kInsetKey, @(tries + 1), OBJC_ASSOCIATION_RETAIN_NONATOMIC);
			in.bottom = need;
			self.contentInset = in;
			if (tries + 1 == INSET_TRIES) {
				say(@"contentInset set %u times: left alone now", INSET_TRIES);
			}
		}
	}
	[self bringSubviewToFront:card];
}

static IMP orig_layout;
static void
my_layout(UICollectionView *self, SEL _cmd)
{
	((void (*)(id, SEL))orig_layout)(self, _cmd);
	place_rows(self);
}

// SwiftUI.UpdateCoalescingCollectionView overrides layoutSubviews (class-dump of iOS 27's SwiftUI): hooked too, so the row
// is placed even if that override does not reach -[UICollectionView layoutSubviews]
#define SUI_CV "_TtC7SwiftUI30UpdateCoalescingCollectionView"
static IMP orig_layout_sui;
static void
my_layout_sui(UICollectionView *self, SEL _cmd)
{
	((void (*)(id, SEL))orig_layout_sui)(self, _cmd);
	place_rows(self);
}

// first runs: log every collection view's identifier once, in case SwiftUI does not hand the id to UIKit
static IMP orig_move;
static void
my_move(UICollectionView *self, SEL _cmd)
{
	((void (*)(id, SEL))orig_move)(self, _cmd);
	static int logged;
	if (self.window != nil && logged < 4) {                  // a few only: say() stops after 80 lines per process
		logged++;
		say(@"collection view %@ id '%@' in %@", NSStringFromClass([self class]), self.accessibilityIdentifier,
		    NSStringFromClass([self.nextResponder class]));
	}
}

/*
 * Settings stability guards (ported from chashaochang/nx789j, verified against iOS 27 24B119):
 *  1. NSURL nil-path guard: prevents General -> iPhone Storage SIGABRT when
 *     sandbox_container_path_for_pid() returns nil into +[NSURL fileURLWithPath:nil ...].
 *  2. CRCarKitServiceClient / CRPairedVehicleManager sync XPC short-circuit: prevents
 *     Notifications / CarPlay main-thread hangs when com.apple.carkit.service is not running
 *     (yields immediately when carkitd is live).
 */
#define PREFS_FALLBACK_DIR "/tmp/hakios-prefs-fallback"

static IMP orig_url_cls_with_dir, orig_url_cls_no_dir, orig_url_init_with_dir, orig_url_init_no_dir;
static IMP orig_carkit_perform_sync, orig_carkit_sync_fetch, orig_carkit_fetch;

static NSString *
guard_nil_url_path(NSString *path)
{
	if (path != nil) {
		return path;
	}
	mkdir(PREFS_FALLBACK_DIR, 0755);
	static unsigned logged;
	if (logged++ < 3) {
		say(@"guarded nil NSURL file path -> %s", PREFS_FALLBACK_DIR);
	}
	return @PREFS_FALLBACK_DIR;
}

static id
my_url_cls_with_dir(id self, SEL _cmd, NSString *path, BOOL is_dir)
{
	return ((id (*)(id, SEL, id, BOOL))orig_url_cls_with_dir)(self, _cmd, guard_nil_url_path(path), is_dir);
}

static id
my_url_cls_no_dir(id self, SEL _cmd, NSString *path)
{
	return ((id (*)(id, SEL, id))orig_url_cls_no_dir)(self, _cmd, guard_nil_url_path(path));
}

static id
my_url_init_with_dir(id self, SEL _cmd, NSString *path, BOOL is_dir)
{
	return ((id (*)(id, SEL, id, BOOL))orig_url_init_with_dir)(self, _cmd, guard_nil_url_path(path), is_dir);
}

static id
my_url_init_no_dir(id self, SEL _cmd, NSString *path)
{
	return ((id (*)(id, SEL, id))orig_url_init_no_dir)(self, _cmd, guard_nil_url_path(path));
}

static BOOL
carkit_service_live(void)
{
	mach_port_t port = MACH_PORT_NULL;
	kern_return_t kr = bootstrap_look_up(bootstrap_port, "com.apple.carkit.service", &port);
	if (kr == KERN_SUCCESS && port != MACH_PORT_NULL) {
		mach_port_deallocate(mach_task_self(), port);
		return YES;
	}
	return NO;
}

static void
my_carkit_perform_sync(id self, SEL _cmd, id service_block, id error_handler)
{
	if (carkit_service_live() && orig_carkit_perform_sync != NULL) {
		((void (*)(id, SEL, id, id))orig_carkit_perform_sync)(self, _cmd, service_block, error_handler);
		return;
	}
	static unsigned logged;
	if (logged++ < 3) {
		say(@"CRCarKitServiceClient sync XPC -> fail-fast (carkitd absent)");
	}
	if (error_handler != nil) {
		void (^eh)(NSError *) = (void (^)(NSError *))error_handler;
		eh([NSError errorWithDomain:NSCocoaErrorDomain code:4099 userInfo:nil]);
	}
}

static void
my_carkit_fetch(id self, SEL _cmd, id completion)
{
	if (carkit_service_live() && orig_carkit_fetch != NULL) {
		((void (*)(id, SEL, id))orig_carkit_fetch)(self, _cmd, completion);
		return;
	}
	if (completion != nil) {
		void (^cb)(NSSet *, NSError *) = (void (^)(NSSet *, NSError *))completion;
		cb([NSSet set], nil);
	}
}

static void
my_carkit_sync_fetch(id self, SEL _cmd, id completion)
{
	if (carkit_service_live() && orig_carkit_sync_fetch != NULL) {
		((void (*)(id, SEL, id))orig_carkit_sync_fetch)(self, _cmd, completion);
		return;
	}
	if (completion != nil) {
		void (^cb)(NSSet *, NSError *) = (void (^)(NSSet *, NSError *))completion;
		cb([NSSet set], nil);
	}
}

static BOOL
replace_cls_method(Class cls, SEL sel, IMP imp, IMP *orig_out)
{
	Method m = cls != Nil ? class_getClassMethod(cls, sel) : NULL;
	if (m == NULL) {
		return NO;
	}
	*orig_out = method_setImplementation(m, imp);
	return *orig_out != NULL;
}

static void
install_settings_stability_guards(void)
{
	Class url_cls = [NSURL class];
	int url_ok = 0;
	url_ok += replace_cls_method(url_cls, @selector(fileURLWithPath:isDirectory:), (IMP)my_url_cls_with_dir, &orig_url_cls_with_dir) ? 1 : 0;
	url_ok += replace_cls_method(url_cls, @selector(fileURLWithPath:), (IMP)my_url_cls_no_dir, &orig_url_cls_no_dir) ? 1 : 0;
	url_ok += replace(url_cls, @selector(initFileURLWithPath:isDirectory:), (IMP)my_url_init_with_dir, &orig_url_init_with_dir) ? 1 : 0;
	url_ok += replace(url_cls, @selector(initFileURLWithPath:), (IMP)my_url_init_no_dir, &orig_url_init_no_dir) ? 1 : 0;

	Class ck_client = objc_getClass("CRCarKitServiceClient");
	Class ck_mgr = objc_getClass("CRPairedVehicleManager");
	BOOL ck_ok = ck_client != Nil && replace(ck_client, sel_registerName("performSynchronousServiceBlock:errorHandler:"),
	    (IMP)my_carkit_perform_sync, &orig_carkit_perform_sync);
	int ck_mgr_ok = 0;
	if (ck_mgr != Nil) {
		ck_mgr_ok += replace(ck_mgr, sel_registerName("fetchAllVehiclesWithCompletion:"),
		    (IMP)my_carkit_fetch, &orig_carkit_fetch) ? 1 : 0;
		/* 24B119 CarKit.framework verified selector: syncFetchAllVehiclesWithCompletion: (0x1c31d2814) */
		if (replace(ck_mgr, sel_registerName("syncFetchAllVehiclesWithCompletion:"),
		    (IMP)my_carkit_sync_fetch, &orig_carkit_sync_fetch) ||
		    replace(ck_mgr, sel_registerName("synchronousFetchAllVehiclesWithCompletion:"),
		    (IMP)my_carkit_sync_fetch, &orig_carkit_sync_fetch)) {
			ck_mgr_ok++;
		}
	}
	say(@"stability guards: NSURL nil-path (%d/4), CRCarKitServiceClient (%s), CRPairedVehicleManager (%d/2)",
	    url_ok, ck_ok ? "hooked" : "absent", ck_mgr_ok);
}

__attribute__((constructor)) static void
hakios_tweakprefs_init(void)
{
	if (strcmp(getprogname(), "Preferences") != 0) {
		return;
	}
	install_settings_stability_guards();
	BOOL a = replace([UICollectionView class], @selector(layoutSubviews), (IMP)my_layout, &orig_layout);
	BOOL b = replace([UICollectionView class], @selector(didMoveToWindow), (IMP)my_move, &orig_move);
	Class sui = objc_getClass(SUI_CV);
	BOOL c = sui != Nil && class_getInstanceMethod(sui, @selector(layoutSubviews)) != NULL &&
	         replace(sui, @selector(layoutSubviews), (IMP)my_layout_sui, &orig_layout_sui);
	BOOL d = replace(objc_getClass("PSListController"), @selector(init), (IMP)my_list_init, (IMP *)&orig_list_init);
	NSArray *pl = [[NSFileManager defaultManager] contentsOfDirectoryAtPath:PL_DIR error:NULL];
	say(@"built in: layoutSubviews %s, SwiftUI layoutSubviews %s, didMoveToWindow %s, PSListController init %s; "
	    "PreferenceLoader dir has %lu file(s): %@", a ? "hooked" : "MISSING", c ? "hooked" : "MISSING",
	    b ? "hooked" : "MISSING", d ? "hooked" : "MISSING", (unsigned long)pl.count, [pl componentsJoinedByString:@", "]);
	BOOL e = hook_stack();
	say(@"stack: pushes %s, SwiftUI's own %s", e ? "hooked" : "MISSING", orig_sui_push != NULL ? "hooked" : "MISSING");
	wrap_libprefs();                                         // if PreferenceLoader already loaded libprefs
}
