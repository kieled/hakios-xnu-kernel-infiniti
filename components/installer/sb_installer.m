/*
 * Installing IPAs from the Home Screen, built into the system (2026-11-24): libhakios-installer.dylib, put into SpringBoard
 * by the kernel (etc/inject.conf). It was the tweak Enable Installer 1.0 (com.ioshyper.installer) on 16.5: the same code,
 * its Logos hooks made runtime ones; the daemon is /hakios/bin/installerd (components/installer/installerd.m), the job
 * com.ioshyper.installerd.
 *
 * The Home Screen's edit mode "+" (SBHEditingWidgetButton, top left) asks first: Add Widget / Install IPA. Install IPA
 * lists the .ipa files found on the phone (Documents, Downloads, every app's own folders -- Safari's downloads among them
 * --, the temporary folders) the way the App Store lists apps: the app's own icon and name, read out of the IPA
 * (helper/zipread.h), its version, size and where it was found, and a capsule button: Install, or Update / Reinstall when
 * that app is installed already. The install runs in the root daemon com.ioshyper.installerd (helper/installerd.m), not in
 * installd, whose signature check crashes on this port; its lines (progress N TEXT / done BUNDLEID / error TEXT) show
 * in the button. The Files app's own picker is not used: "On My iPhone" does not work on this port yet (todo #13).
 *
 * The button keeps its own action for Add Widget: the menu's Add Widget sends it as the tap did.
 * Hooks are installed once SpringBoard has finished launching, never at ctor time.
 */
#import <UIKit/UIKit.h>
#import <objc/runtime.h>
#import <objc/message.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include "zipread.h"

static int lines_left = 12;

static void eip_log(NSString *s)
{
	if (lines_left <= 0) return;
	lines_left--;
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd < 0) return;
	const char *c = [[NSString stringWithFormat:@"hakios-installer: %@\n", s] UTF8String];
	(void)write(fd, c, strlen(c));
	close(fd);
}

static UIViewController *top_controller(UIView *v)
{
	UIWindow *w = v.window;
	if (w == nil) {
		for (UIWindow *x in [UIApplication sharedApplication].windows) if (x.isKeyWindow) w = x;
	}
	UIViewController *vc = w.rootViewController;
	while (vc.presentedViewController != nil && !vc.presentedViewController.isBeingDismissed) vc = vc.presentedViewController;
	return vc;
}

/* ---------------------------------------------------------------------------------------------------------------- */
/* finding the IPAs, and what is in them */

@interface EIPFile : NSObject
@property (nonatomic, copy) NSString *path, *where, *name, *version, *bundleID, *installedVersion, *status;
@property (nonatomic) unsigned long long size;
@property (nonatomic, strong) NSDate *date;
@property (nonatomic, strong) UIImage *icon;
@property (nonatomic) BOOL busy, installed;
@end
@implementation EIPFile
@end

/* the app a container folder belongs to (Safari, Filza, ...): its container metadata names it */
static NSString *container_owner(NSString *path)
{
	NSArray *bases = @[ @"/var/mobile/Containers/Data/Application/", @"/private/var/mobile/Containers/Data/Application/",
		@"/var/mobile/Containers/Shared/AppGroup/", @"/private/var/mobile/Containers/Shared/AppGroup/" ];
	for (NSString *b in bases) {
		if (![path hasPrefix:b]) continue;
		NSString *rest = [path substringFromIndex:b.length];
		NSRange r = [rest rangeOfString:@"/"];
		if (r.location == NSNotFound) return nil;
		NSString *meta = [[b stringByAppendingString:[rest substringToIndex:r.location]]
			stringByAppendingPathComponent:@".com.apple.mobile_container_manager.metadata.plist"];
		NSString *ident = [NSDictionary dictionaryWithContentsOfFile:meta][@"MCMMetadataIdentifier"];
		if ([ident isEqualToString:@"com.apple.mobilesafari"]) return @"Safari";
		if ([ident isEqualToString:@"com.tigisoftware.Filza"]) return @"Filza";
		return ident;
	}
	if ([path hasPrefix:@"/var/mobile/Documents"]) return @"Documents";
	if ([path hasPrefix:@"/var/mobile/Downloads"]) return @"Downloads";
	return nil;
}

/* FILE's icon name: AppIcon60x60@2x.png, AppIcon76x76@2x~ipad.png -> AppIcon60x60, AppIcon76x76 (only ".png" taken
   off: AppIcon83.5x83.5 has dots of its own) */
static NSString *icon_base(NSString *file)
{
	NSString *base = [file.lowercaseString hasSuffix:@".png"] ? [file substringToIndex:file.length - 4] : file;
	NSRange at = [base rangeOfString:@"@"];
	if (at.location != NSNotFound) base = [base substringToIndex:at.location];
	NSRange tilde = [base rangeOfString:@"~"];
	if (tilde.location != NSNotFound) base = [base substringToIndex:tilde.location];
	return base;
}

/* the icons an Info.plist names: the iPhone's (CFBundleIcons, ~iphone: CFBundleIconFiles; CFBundleIconFiles,
   CFBundleIconFile) into PHONE, the iPad's (CFBundleIcons~ipad) into PAD, as icon_base() gives them; the asset catalog
   names (CFBundleIconName -- Xcode puts loose copies beside the catalog as NAME60x60@2x.png ...) into CATALOG */
static void icon_names(NSDictionary *info, NSMutableSet *phone, NSMutableSet *pad, NSMutableSet *catalog)
{
	void (^add)(NSMutableSet *, id) = ^(NSMutableSet *set, id n) {
		if ([n isKindOfClass:[NSString class]] && [(NSString *)n length] > 0) [set addObject:icon_base(n)];
	};
	void (^add_all)(NSMutableSet *, id) = ^(NSMutableSet *set, id list) {
		if ([list isKindOfClass:[NSArray class]]) for (id n in list) add(set, n);
	};
	for (NSString *key in @[ @"CFBundleIcons", @"CFBundleIcons~iphone", @"CFBundleIcons~ipad" ]) {
		id icons = info[key];
		id primary = [icons isKindOfClass:[NSDictionary class]] ? icons[@"CFBundlePrimaryIcon"] : nil;
		if (![primary isKindOfClass:[NSDictionary class]]) continue;
		add_all([key hasSuffix:@"~ipad"] ? pad : phone, primary[@"CFBundleIconFiles"]);
		if ([primary[@"CFBundleIconName"] isKindOfClass:[NSString class]] && [primary[@"CFBundleIconName"] length] > 0)
			[catalog addObject:primary[@"CFBundleIconName"]];
	}
	add_all(phone, info[@"CFBundleIconFiles"]);
	add(phone, info[@"CFBundleIconFile"]);
}

/* the app's name, version, bundle id and icon, out of the IPA */
static void read_ipa(EIPFile *f)
{
	NSDictionary *info = ipa_info(f.path);
	NSString *(^str)(NSString *) = ^NSString *(NSString *k) { id v = info[k]; return [v isKindOfClass:[NSString class]] && [v length] ? v : nil; };
	f.name = str(@"CFBundleDisplayName") ?: str(@"CFBundleName") ?: f.path.lastPathComponent.stringByDeletingPathExtension;
	f.version = str(@"CFBundleShortVersionString") ?: str(@"CFBundleVersion");
	f.bundleID = str(@"CFBundleIdentifier");
	/* (2026-11-28, owner) the picker's row shows the full names of apps whose own name is a short one; the installed app keeps
	   its own home-screen name (installerd no longer rewrites it) */
	NSDictionary *full = @{ @"com.robtop.geometryjump": @"Geometry Dash", @"com.kiloo.subwaysurfers": @"Subway Surfers" };
	if (f.bundleID != nil && full[f.bundleID] != nil)
		f.name = full[f.bundleID];
	/*
	 * The icon (2026-11-28): the pictures the Info.plist names, read first -- the iPhone's, then the iPad's or the asset
	 * catalog's loose copies, the biggest of a kind; only when it names none in the IPA, any picture with "icon" in its
	 * name, the biggest. (Before, every "*icon*.png" was read, the first 64 in the zip, and the named ones only ranked
	 * first among those: Geometry Dash has 108 -- dialogIcon_001-hd.png ... -- its AppIcon60x60@2x.png is the 107th, so
	 * the row showed dialogIcon_042-hd.png, the blue ice monster of a game dialog, as its icon.)
	 */
	NSMutableSet *phone = [NSMutableSet set], *pad = [NSMutableSet set], *catalog = [NSMutableSet set];
	icon_names(info, phone, pad, catalog);
	long (^kind)(NSString *) = ^long(NSString *file) {
		NSString *base = icon_base(file);
		if ([phone containsObject:base]) return 3;
		if ([pad containsObject:base]) return 2;
		for (NSString *c in catalog) if ([base hasPrefix:c]) return 2;
		return 0;
	};
	BOOL (^picture)(NSString *, uint64_t) = ^BOOL(NSString *file, uint64_t s) {
		return file != nil && s < (1 << 20) && [file.pathExtension.lowercaseString isEqualToString:@"png"];
	};
	NSDictionary *files = zip_read(f.path, ^BOOL(NSString *n, uint64_t s) {
		NSString *file = zip_app_file(n);
		return picture(file, s) && kind(file) > 0;
	}, 64);
	if (files.count == 0) {
		files = zip_read(f.path, ^BOOL(NSString *n, uint64_t s) {
			NSString *file = zip_app_file(n);
			return picture(file, s) && [file.lowercaseString rangeOfString:@"icon"].location != NSNotFound;
		}, 64);
	}
	NSData *best = nil;
	long bestRank = LONG_MIN;
	for (NSString *n in files) {
		NSString *file = zip_app_file(n);
		long rank = (kind(file) << 24) + (long)[files[n] length];
		if ([file rangeOfString:@"~ipad"].location != NSNotFound) rank -= 1 << 23;
		if (rank > bestRank) { bestRank = rank; best = files[n]; }
	}
	f.icon = best ? [UIImage imageWithData:best] : nil;
}

/*
 * Whether iOS itself has the app (11-26/27, the owner: a deleted app still showed INSTALLED -- its folder in
 * /var/containers/Bundle/Application stays after the Home Screen's delete). LSApplicationRecord (nil when there is
 * none), else -[LSApplicationWorkspace applicationIsInstalled:]; if neither can be asked, the folder alone, as before.
 */
/* (declared so that ARC knows it is an initializer: it consumes the receiver, and frees it when it answers nil) */
@interface NSObject (HakiosLSRecord)
- (instancetype)initWithBundleIdentifier:(NSString *)bundleIdentifier allowPlaceholder:(BOOL)allowPlaceholder error:(NSError **)error;
@end

static BOOL ls_says_installed(NSString *bid)
{
	Class record = NSClassFromString(@"LSApplicationRecord");
	SEL init = NSSelectorFromString(@"initWithBundleIdentifier:allowPlaceholder:error:");

	if (record != Nil && [record instancesRespondToSelector:init]) {
		NSError *error = nil;
		id r = [[record alloc] initWithBundleIdentifier:bid allowPlaceholder:NO error:&error];

		return r != nil;
	}
	Class ws = NSClassFromString(@"LSApplicationWorkspace");
	id w = ws != Nil ? ((id (*)(id, SEL))objc_msgSend)(ws, NSSelectorFromString(@"defaultWorkspace")) : nil;
	SEL ask = NSSelectorFromString(@"applicationIsInstalled:");

	if (w != nil && [w respondsToSelector:ask]) {
		return ((BOOL (*)(id, SEL, NSString *))objc_msgSend)(w, ask, bid);
	}
	return YES;
}

/* the installed apps' versions, by bundle id */
static NSDictionary *installed_versions(void)
{
	NSMutableDictionary *out = [NSMutableDictionary dictionary];
	NSFileManager *fm = [NSFileManager defaultManager];
	NSString *apps = @"/var/containers/Bundle/Application";
	for (NSString *c in [fm contentsOfDirectoryAtPath:apps error:nil]) {
		NSString *dir = [apps stringByAppendingPathComponent:c];
		for (NSString *n in [fm contentsOfDirectoryAtPath:dir error:nil]) {
			if (![n hasSuffix:@".app"]) continue;
			NSDictionary *info = [NSDictionary dictionaryWithContentsOfFile:[[dir stringByAppendingPathComponent:n]
				stringByAppendingPathComponent:@"Info.plist"]];
			NSString *bid = info[@"CFBundleIdentifier"];
			if (bid && ls_says_installed(bid)) out[bid] = info[@"CFBundleShortVersionString"] ?: info[@"CFBundleVersion"] ?: @"";
		}
	}
	return out;
}

static void scan_dir(NSString *dir, int depth, NSMutableArray *out, int *budget)
{
	if (depth < 0 || *budget <= 0) return;
	NSFileManager *fm = [NSFileManager defaultManager];
	NSArray *names = [fm contentsOfDirectoryAtPath:dir error:nil];
	for (NSString *n in names) {
		if (--*budget <= 0) return;
		/* (11-28) ".Trash" = the File Provider's trash (Files > Recently Deleted): deleted IPAs stay out of the picker */
		if ([n hasSuffix:@".app"] || [n isEqualToString:@"Caches"] || [n isEqualToString:@"WebKit"] || [n isEqualToString:@".Trash"]) continue;
		NSString *p = [dir stringByAppendingPathComponent:n];
		NSDictionary *a = [fm attributesOfItemAtPath:p error:nil];
		if ([a[NSFileType] isEqualToString:NSFileTypeDirectory]) {
			scan_dir(p, depth - 1, out, budget);
		} else if ([a[NSFileType] isEqualToString:NSFileTypeRegular] && [n.pathExtension.lowercaseString isEqualToString:@"ipa"]) {
			EIPFile *f = [EIPFile new];
			f.path = p;
			f.size = [a[NSFileSize] unsignedLongLongValue];
			f.date = a[NSFileModificationDate];
			f.where = container_owner(p) ?: [p stringByDeletingLastPathComponent].lastPathComponent;
			[out addObject:f];
		}
	}
}

static NSArray *find_ipas(void)
{
	NSArray *roots = @[ @[ @"/var/mobile/Documents", @5 ], @[ @"/var/mobile/Downloads", @4 ], @[ @"/var/mobile/Media", @4 ],
		@[ @"/var/mobile/Library/Mobile Documents", @5 ], @[ @"/var/mobile/Containers/Data/Application", @6 ],
		@[ @"/var/mobile/Containers/Shared/AppGroup", @7 ], @[ @"/var/mobile/tmp", @3 ], @[ @"/var/tmp", @3 ],
		@[ @"/var/jb/var/mobile", @4 ] ];
	NSMutableArray *out = [NSMutableArray array];
	for (NSArray *r in roots) {
		int budget = 60000;
		scan_dir(r[0], [r[1] intValue], out, &budget);
	}
	NSDictionary *have = installed_versions();
	for (EIPFile *f in out) {
		read_ipa(f);
		if (f.bundleID && have[f.bundleID]) {
			f.installed = YES;
			f.installedVersion = have[f.bundleID];
		}
	}
	/* (11-29, the owner's wish) one row an app: of two IPAs of the same bundle id (Stremio's own update saved a second copy
	   somewhere of its own) only the newer is listed -- the higher version, then the later file; the other is said once */
	{
		NSMutableDictionary *best = [NSMutableDictionary dictionary];
		NSMutableArray *kept = [NSMutableArray array];
		for (EIPFile *f in out) {
			if (f.bundleID.length == 0) { [kept addObject:f]; continue; }
			EIPFile *o = best[f.bundleID];
			if (o == nil) { best[f.bundleID] = f; continue; }
			NSComparisonResult v = [(f.version ?: @"") compare:(o.version ?: @"") options:NSNumericSearch];
			BOOL newer = v == NSOrderedDescending || (v == NSOrderedSame && [f.date compare:o.date] == NSOrderedDescending);
			EIPFile *older = newer ? o : f;
			if (newer) best[f.bundleID] = f;
			eip_log([NSString stringWithFormat:@"older copy of %@ (%@) not listed: %@", older.bundleID, older.version ?: @"?", older.path]);
		}
		[kept addObjectsFromArray:best.allValues];
		out = kept;
	}
	/* (11-26, the owner's wish: by the app's name, then its bundle id -- was newest file first) */
	[out sortUsingComparator:^NSComparisonResult(EIPFile *a, EIPFile *b) {
		NSComparisonResult r = [(a.name ?: @"") localizedCaseInsensitiveCompare:(b.name ?: @"")];
		return r != NSOrderedSame ? r : [(a.bundleID ?: @"") localizedCaseInsensitiveCompare:(b.bundleID ?: @"")];
	}];
	return out;
}

/* ---------------------------------------------------------------------------------------------------------------- */
/* installing: the daemon, its lines into the row's button */

/* the install runs as root in the daemon com.ioshyper.installerd (installerd serve), which puts the app into its bundle
   container itself (that needs root) instead of asking installd, whose signature check crashes on this port.
   One line "INSTALL PATH" to its socket; the answer is the worker's lines; status 0 when a "done" line came. */
#define DAEMON_SOCKET "/var/run/com.ioshyper.installerd.sock"

static void run_helper(NSString *ipa, void (^line)(NSString *), void (^finished)(int))
{
	if (ipa.length == 0 || ![ipa hasPrefix:@"/"] ||
	    [ipa rangeOfCharacterFromSet:[NSCharacterSet newlineCharacterSet]].location != NSNotFound) {
		dispatch_async(dispatch_get_main_queue(), ^{
			line(@"error Invalid IPA path");
			finished(-1);
		});
		return;
	}
	dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
		int s = socket(AF_UNIX, SOCK_STREAM, 0);
		struct sockaddr_un a;
		memset(&a, 0, sizeof a);
		a.sun_family = AF_UNIX;
		strlcpy(a.sun_path, DAEMON_SOCKET, sizeof a.sun_path);
		if (s < 0 || connect(s, (struct sockaddr *)&a, sizeof a) != 0) {
			int e = errno;
			if (s >= 0) close(s);
			NSString *msg = [NSString stringWithFormat:@"error The installer service is not running (%s)", strerror(e)];
			dispatch_async(dispatch_get_main_queue(), ^{ line(msg); finished(-2); });
			return;
		}
		NSString *reqStr = [NSString stringWithFormat:@"INSTALL %@\n", ipa];
		const char *req = reqStr.UTF8String;
		size_t reqLen = strlen(req), sent = 0;
		while (sent < reqLen) {
			ssize_t w = write(s, req + sent, reqLen - sent);
			if (w <= 0) {
				if (w < 0 && errno == EINTR) continue;
				break;
			}
			sent += (size_t)w;
		}
		FILE *f = fdopen(s, "r");
		char buf[2048];
		BOOL done = NO;
		while (f && fgets(buf, sizeof buf, f)) {
			NSString *l = [[NSString stringWithUTF8String:buf] stringByTrimmingCharactersInSet:[NSCharacterSet newlineCharacterSet]];
			if ([l hasPrefix:@"done "]) done = YES;
			if (l.length) dispatch_async(dispatch_get_main_queue(), ^{ line(l); });
		}
		if (f) fclose(f); else close(s);
		int status = done ? 0 : 1;
		dispatch_async(dispatch_get_main_queue(), ^{ finished(status); });
	});
}

static void show_message(UIViewController *on, NSString *title, NSString *msg)
{
	UIAlertController *a = [UIAlertController alertControllerWithTitle:title message:msg preferredStyle:UIAlertControllerStyleAlert];
	[a addAction:[UIAlertAction actionWithTitle:@"OK" style:UIAlertActionStyleCancel handler:nil]];
	[on presentViewController:a animated:YES completion:nil];
}

/* the file's state changes (f.status / f.busy / f.installed); `changed` redraws its row; errors come up as an alert */
static void install_ipa(UIViewController *on, EIPFile *f, void (^changed)(void))
{
	__block NSString *error = nil;
	NSMutableArray *tail = [NSMutableArray array];
	f.busy = YES;
	f.status = @"Waiting";
	changed();
	eip_log([NSString stringWithFormat:@"installing %@ (%@)", f.path, f.bundleID]);
	run_helper(f.path, ^(NSString *l) {
		if ([l hasPrefix:@"installerd:"]) {     /* the worker's own notes (its standard error): the log, not the row */
			lines_left = MAX(lines_left, 2);
			eip_log(l);
			return;
		}
		[tail addObject:l];
		if (tail.count > 6) [tail removeObjectAtIndex:0];
		if ([l hasPrefix:@"progress "]) {
			NSArray *p = [[l substringFromIndex:9] componentsSeparatedByString:@" "];
			f.status = p.count > 1 ? [[p subarrayWithRange:NSMakeRange(1, p.count - 1)] componentsJoinedByString:@" "] : @"Installing";
			changed();
		} else if ([l hasPrefix:@"error "]) {
			error = [l substringFromIndex:6];
		}
	}, ^(int status) {
		eip_log([NSString stringWithFormat:@"install finished %d%@", status, status == 0 ? @"" :
			[@": " stringByAppendingString:error ?: [tail componentsJoinedByString:@" | "]]]);
		f.busy = NO;
		f.status = nil;
		if (status == 0) {
			f.installed = YES;
			f.installedVersion = f.version ?: @"";
			f.status = @"Installed";
		}
		changed();
		if (status != 0) {
			show_message(on, [NSString stringWithFormat:@"Could Not Install %@", f.name], error ?: (tail.count ?
				[tail componentsJoinedByString:@"\n"] : [NSString stringWithFormat:@"The installer stopped (%d).", status]));
		}
	});
}

/* ---------------------------------------------------------------------------------------------------------------- */
/* the picker: App Store-like rows */

@interface EIPCell : UITableViewCell
@property (nonatomic, strong) UIImageView *iconView;
@property (nonatomic, strong) UILabel *nameLabel, *detailLabel;
@property (nonatomic, strong) UIButton *actionButton;
@property (nonatomic, strong) UIActivityIndicatorView *spinner;
@end

@implementation EIPCell

- (instancetype)initWithStyle:(UITableViewCellStyle)style reuseIdentifier:(NSString *)rid
{
	self = [super initWithStyle:UITableViewCellStyleDefault reuseIdentifier:rid];
	if (self == nil) return nil;
	self.selectionStyle = UITableViewCellSelectionStyleNone;

	_iconView = [UIImageView new];
	_iconView.translatesAutoresizingMaskIntoConstraints = NO;
	_iconView.contentMode = UIViewContentModeScaleAspectFill;
	_iconView.clipsToBounds = YES;
	_iconView.layer.cornerRadius = 14;
	_iconView.layer.cornerCurve = kCACornerCurveContinuous;
	_iconView.layer.borderWidth = 1.0 / [UIScreen mainScreen].scale;
	_iconView.layer.borderColor = [UIColor separatorColor].CGColor;
	_iconView.backgroundColor = [UIColor secondarySystemFillColor];

	_nameLabel = [UILabel new];
	_nameLabel.translatesAutoresizingMaskIntoConstraints = NO;
	_nameLabel.font = [UIFont systemFontOfSize:17 weight:UIFontWeightSemibold];
	_nameLabel.textColor = [UIColor labelColor];

	_detailLabel = [UILabel new];
	_detailLabel.translatesAutoresizingMaskIntoConstraints = NO;
	_detailLabel.font = [UIFont systemFontOfSize:15];
	_detailLabel.textColor = [UIColor secondaryLabelColor];
	_detailLabel.numberOfLines = 1;

	/* the App Store's capsule: grey fill, bold tinted title */
	_actionButton = [UIButton buttonWithType:UIButtonTypeSystem];
	_actionButton.translatesAutoresizingMaskIntoConstraints = NO;
	_actionButton.titleLabel.font = [UIFont systemFontOfSize:15 weight:UIFontWeightBold];
	_actionButton.tintColor = [UIColor systemBlueColor];
	_actionButton.backgroundColor = [UIColor tertiarySystemFillColor];
	_actionButton.layer.cornerRadius = 15;
	_actionButton.contentEdgeInsets = UIEdgeInsetsMake(0, 16, 0, 16);

	_spinner = [[UIActivityIndicatorView alloc] initWithActivityIndicatorStyle:UIActivityIndicatorViewStyleMedium];
	_spinner.translatesAutoresizingMaskIntoConstraints = NO;
	_spinner.hidesWhenStopped = YES;

	UIView *cv = self.contentView;
	for (UIView *v in @[ _iconView, _nameLabel, _detailLabel, _actionButton, _spinner ]) [cv addSubview:v];
	[NSLayoutConstraint activateConstraints:@[
		[_iconView.leadingAnchor constraintEqualToAnchor:cv.layoutMarginsGuide.leadingAnchor],
		[_iconView.centerYAnchor constraintEqualToAnchor:cv.centerYAnchor],
		[_iconView.widthAnchor constraintEqualToConstant:64],
		[_iconView.heightAnchor constraintEqualToConstant:64],
		[_iconView.topAnchor constraintGreaterThanOrEqualToAnchor:cv.topAnchor constant:10],
		[_iconView.bottomAnchor constraintLessThanOrEqualToAnchor:cv.bottomAnchor constant:-10],

		[_actionButton.trailingAnchor constraintEqualToAnchor:cv.layoutMarginsGuide.trailingAnchor],
		[_actionButton.centerYAnchor constraintEqualToAnchor:cv.centerYAnchor],
		[_actionButton.heightAnchor constraintEqualToConstant:30],
		[_actionButton.widthAnchor constraintGreaterThanOrEqualToConstant:86],
		[_spinner.centerXAnchor constraintEqualToAnchor:_actionButton.centerXAnchor],
		[_spinner.centerYAnchor constraintEqualToAnchor:_actionButton.centerYAnchor],

		[_nameLabel.leadingAnchor constraintEqualToAnchor:_iconView.trailingAnchor constant:14],
		[_nameLabel.trailingAnchor constraintLessThanOrEqualToAnchor:_actionButton.leadingAnchor constant:-10],
		[_nameLabel.bottomAnchor constraintEqualToAnchor:cv.centerYAnchor constant:-1],
		[_detailLabel.leadingAnchor constraintEqualToAnchor:_nameLabel.leadingAnchor],
		[_detailLabel.trailingAnchor constraintLessThanOrEqualToAnchor:_actionButton.leadingAnchor constant:-10],
		[_detailLabel.topAnchor constraintEqualToAnchor:cv.centerYAnchor constant:1],
	]];
	[_actionButton setContentCompressionResistancePriority:UILayoutPriorityRequired forAxis:UILayoutConstraintAxisHorizontal];
	return self;
}

- (void)traitCollectionDidChange:(UITraitCollection *)previous
{
	[super traitCollectionDidChange:previous];
	_iconView.layer.borderColor = [UIColor separatorColor].CGColor;
}

@end

@interface EIPPicker : UITableViewController
@property (nonatomic, strong) NSArray *files;
@property (nonatomic) BOOL scanning;
@end

@implementation EIPPicker

- (void)viewDidLoad
{
	[super viewDidLoad];
	self.title = @"Install IPA";
	self.navigationController.navigationBar.prefersLargeTitles = YES;
	self.navigationItem.leftBarButtonItem = [[UIBarButtonItem alloc] initWithBarButtonSystemItem:UIBarButtonSystemItemDone
		target:self action:@selector(cancel)];
	self.navigationItem.rightBarButtonItem = [[UIBarButtonItem alloc] initWithBarButtonSystemItem:UIBarButtonSystemItemRefresh
		target:self action:@selector(rescan)];
	self.tableView.rowHeight = 88;
	self.tableView.separatorStyle = UITableViewCellSeparatorStyleNone;
	self.tableView.backgroundColor = [UIColor systemBackgroundColor];
	[self.tableView registerClass:[EIPCell class] forCellReuseIdentifier:@"app"];
	[self rescan];
}

- (void)cancel
{
	[self dismissViewControllerAnimated:YES completion:nil];
}

- (void)rescan
{
	for (EIPFile *f in self.files) {
		if (f.busy) return;             /* not while one is being installed */
	}
	self.scanning = YES;
	[self.tableView reloadData];
	dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
		NSArray *found = find_ipas();
		dispatch_async(dispatch_get_main_queue(), ^{
			self.files = found;
			self.scanning = NO;
			[self.tableView reloadData];
		});
	});
}

- (NSInteger)tableView:(UITableView *)tv numberOfRowsInSection:(NSInteger)s
{
	return self.scanning || self.files.count == 0 ? 1 : self.files.count;
}

- (NSString *)tableView:(UITableView *)tv titleForFooterInSection:(NSInteger)s
{
	return self.scanning || self.files.count ? nil : @"IPA files are looked for in Safari's downloads, Documents, Downloads and other apps' folders.";
}

- (CGFloat)tableView:(UITableView *)tv heightForRowAtIndexPath:(NSIndexPath *)ip
{
	return self.scanning || self.files.count == 0 ? 52 : 88;
}

/* installed already, the same version as this IPA: INSTALLED, as right after installing it (11-26, the owner: reopening the
   list showed INSTALL again). Another version installed: INSTALL, to update it. */
static BOOL is_done(EIPFile *f)
{
	if ([f.status isEqualToString:@"Installed"]) return YES;
	return f.installed && f.version && f.installedVersion && [f.version isEqualToString:f.installedVersion];
}

static NSString *button_title(EIPFile *f)
{
	if (f.busy) return @"";
	if (is_done(f)) return @"INSTALLED";
	return @"INSTALL";
}

- (void)configure:(EIPCell *)c with:(EIPFile *)f
{
	c.iconView.image = f.icon ?: [UIImage systemImageNamed:@"app.dashed"];
	c.iconView.tintColor = [UIColor tertiaryLabelColor];
	c.iconView.contentMode = f.icon ? UIViewContentModeScaleAspectFill : UIViewContentModeCenter;
	c.nameLabel.text = f.name;
	NSString *size = [NSByteCountFormatter stringFromByteCount:(long long)f.size countStyle:NSByteCountFormatterCountStyleFile];
	NSMutableArray *bits = [NSMutableArray array];
	if (f.busy && f.status) [bits addObject:[f.status stringByAppendingString:@"…"]];
	/* (the reference, the App Store's list: under the name only the version; while installing, what it is doing) */
	else [bits addObject:f.version ? [@"Version " stringByAppendingString:f.version] : @"Version unknown"];
	(void)size;
	c.detailLabel.text = [bits componentsJoinedByString:@" · "];
	[c.actionButton setTitle:button_title(f) forState:UIControlStateNormal];
	BOOL done = is_done(f);
	c.actionButton.enabled = !f.busy && !done && f.bundleID != nil;
	[c.actionButton setTitleColor:done ? [UIColor secondaryLabelColor] : nil forState:UIControlStateDisabled];
	if (f.busy) [c.spinner startAnimating]; else [c.spinner stopAnimating];
	[c.actionButton removeTarget:nil action:NULL forControlEvents:UIControlEventAllEvents];
	[c.actionButton addTarget:self action:@selector(installTapped:) forControlEvents:UIControlEventTouchUpInside];
}

- (UITableViewCell *)tableView:(UITableView *)tv cellForRowAtIndexPath:(NSIndexPath *)ip
{
	if (self.scanning || self.files.count == 0) {
		UITableViewCell *c = [[UITableViewCell alloc] initWithStyle:UITableViewCellStyleDefault reuseIdentifier:nil];
		c.textLabel.text = self.scanning ? @"Looking for IPA files…" : @"No IPA files found";
		c.textLabel.textColor = [UIColor secondaryLabelColor];
		c.selectionStyle = UITableViewCellSelectionStyleNone;
		if (self.scanning) {
			UIActivityIndicatorView *s = [[UIActivityIndicatorView alloc] initWithActivityIndicatorStyle:UIActivityIndicatorViewStyleMedium];
			[s startAnimating];
			c.accessoryView = s;
		}
		return c;
	}
	EIPCell *c = [tv dequeueReusableCellWithIdentifier:@"app" forIndexPath:ip];
	[self configure:c with:self.files[ip.row]];
	return c;
}

- (void)installTapped:(UIButton *)b
{
	CGPoint p = [b convertPoint:CGPointMake(b.bounds.size.width / 2, b.bounds.size.height / 2) toView:self.tableView];
	NSIndexPath *ip = [self.tableView indexPathForRowAtPoint:p];
	if (ip == nil || self.scanning || ip.row >= (NSInteger)self.files.count) return;
	EIPFile *f = self.files[ip.row];
	if (f.busy) return;
	__weak EIPPicker *weak = self;
	install_ipa(self, f, ^{
		EIPPicker *me = weak;
		NSUInteger row = [me.files indexOfObjectIdenticalTo:f];
		if (me == nil || row == NSNotFound) return;
		EIPCell *c = (EIPCell *)[me.tableView cellForRowAtIndexPath:[NSIndexPath indexPathForRow:row inSection:0]];
		if ([c isKindOfClass:[EIPCell class]]) [me configure:c with:f];
	});
}

@end

static void open_picker(UIView *from)
{
	UIViewController *top = top_controller(from);
	if (top == nil) { eip_log(@"no controller to show the picker on"); return; }
	UINavigationController *nav = [[UINavigationController alloc] initWithRootViewController:[[EIPPicker alloc]
		initWithStyle:UITableViewStylePlain]];
	[top presentViewController:nav animated:YES completion:nil];
}

/* ---------------------------------------------------------------------------------------------------------------- */
/* the "+" button */

#define EIP_ITEM @"com.ioshyper.installer.item"

/*
 * 1.4: the edit mode's "+" is SBHEditingWidgetButton, a UIButton without a menu whose tap presents
 * SBHAddWidgetSheetViewController straight away (found by 1.3's tap log; 1.0-1.2 hooked SBHAddWidgetButton and UIMenu, which
 * that "+" never goes through). It gets a menu of its own, opened by the tap: Add Widget (the button's own action, sent as
 * its tap sends it) and Install IPA. Put back at every layout, in case the button is set up again.
 */
static void give_menu(UIButton *b)
{
	if (b.window == nil) return;
	for (UIMenuElement *e in b.menu.children) {
		if ([e isKindOfClass:[UIAction class]] && [((UIAction *)e).identifier isEqualToString:EIP_ITEM]) return;
	}
	__weak UIButton *weak = b;
	/* (1.1: called "Edit Home", the user's wish; it still does what the "+" did: the widget gallery) */
	UIAction *widget = [UIAction actionWithTitle:@"Edit Home" image:[UIImage systemImageNamed:@"square.grid.2x2"]
		identifier:@"com.ioshyper.installer.widget" handler:^(UIAction *a) {
		UIButton *s = weak;
		if (s == nil) return;
		BOOL touch = NO;
		for (id t in s.allTargets) {
			if ([s actionsForTarget:t forControlEvent:UIControlEventTouchUpInside].count) touch = YES;
		}
		[s sendActionsForControlEvents:touch ? UIControlEventTouchUpInside : UIControlEventPrimaryActionTriggered];
	}];
	UIAction *ipa = [UIAction actionWithTitle:@"Install IPA" image:[UIImage systemImageNamed:@"square.and.arrow.down"]
		identifier:EIP_ITEM handler:^(UIAction *a) { open_picker(weak); }];
	b.menu = [UIMenu menuWithTitle:@"" children:@[ widget, ipa ]];
	b.showsMenuAsPrimaryAction = YES;
	static int told;
	if (told++ < 2) {
		eip_log([NSString stringWithFormat:@"the + (%@) asks Add Widget / Install IPA now (%lu target(s) of its own)",
			NSStringFromClass([b class]), (unsigned long)b.allTargets.count]);
	}
}

/* ---------------------------------------------------------------------------------------------------------------- */
/* the hooks (were Logos: %hook SBHEditingWidgetButton) */

static IMP orig_did_move, orig_layout;

static void
my_did_move(UIView *self, SEL sel)
{
	((void (*)(id, SEL))orig_did_move)(self, sel);
	if ([self isKindOfClass:[UIButton class]]) give_menu((UIButton *)self);
}

/* made at SpringBoard's start, before these hooks, and only shown in edit mode: laid out each time it appears */
static void
my_layout(UIView *self, SEL sel)
{
	((void (*)(id, SEL))orig_layout)(self, sel);
	if ([self isKindOfClass:[UIButton class]]) give_menu((UIButton *)self);
}

/*
 * iOS 27 (24A437 & 24B119 binary-verified via dyld_shared_cache), SpringBoardHome:
 *   -[SBRootFolderView editMenu] (24A437 0x1c54fe17c, 24B119 0x1c5f3d058) builds the whole menu: [UIMenu menuWithChildren:@[...]]
 *   of UIActions made by +[UIAction actionWithTitle:image:identifier:handler:], titles from SBHBundle's localized keys, identifiers:
 *     Add Widget      EDIT_MENU_ADD_WIDGET     "addwidget"
 *     Add App         EDIT_MENU_ADD_APP        "addapp"        \
 *     Add Folder      EDIT_MENU_ADD_FOLDER     "addfolder"      > only when an SBHHomeScreenDomain setting is on
 *     Add Page        EDIT_MENU_ADD_PAGE       "addpage"       /
 *     Customize       EDIT_MENU_CUSTOMIZE      "customize"
 *     Edit Wallpaper  EDIT_MENU_EDIT_WALLPAPER "editWallpaper"  (only if the delegate's rootFolderViewAllowsWallpaperEditing:)
 *     Edit Pages      EDIT_MENU_EDIT_PAGES     "pageManagement" (24B119 0x1c61f3ea2; always the last one)
 *   Its two callers (the only xrefs of the editMenu selector stub):
 *   - -[SBRootFolderView setShowsEditMenuButton:animated:] (24B119 0x1c5f3bfa0): on every entry into edit mode (the button
 *     is removed and setEditMenuButton:nil'd when edit mode ends) it makes a NEW button, [self makeTitledButtonOfClass:SBHEditButton],
 *     then [button setMenu:[self editMenu]], setShowsMenuAsPrimaryAction:YES, setDelegate:self, setEditMenuButton:.
 *     This is the path the user sees; it never goes through updateEditButtonMenu -- hence no log lines from that hook.
 *   - -[SBRootFolderView updateEditButtonMenu] (24B119 0x1c5f3dc5c): [[self editMenuButton] setMenu:[self editMenu]] (later refreshes only).
 *   So the one hook point that covers both is -editMenu itself: a plain UIButton.menu, no deferred element, no
 *   context-menu-delegate configuration (SBHEditButton only implements style/willDisplay/willEnd).
 */

static IMP orig_edit_menu;

/* the element after which Install IPA goes: Apple's identifier first (language independent), the title as a fallback */
static BOOL
is_edit_pages(UIMenuElement *e)
{
	if (![e isKindOfClass:[UIAction class]]) return NO;
	UIAction *a = (UIAction *)e;
	if ([a.identifier isEqualToString:@"pageManagement"]) return YES;
	static NSString *title;
	static dispatch_once_t once;
	dispatch_once(&once, ^{
		NSBundle *home = [NSBundle bundleWithIdentifier:@"com.apple.SpringBoardHome"];
		NSString *t = [home localizedStringForKey:@"EDIT_MENU_EDIT_PAGES" value:@"" table:@"SpringBoardHome"];
		title = (t.length > 0 && ![t isEqualToString:@"EDIT_MENU_EDIT_PAGES"]) ? t : @"Edit Pages";
	});
	return [a.title isEqualToString:title] || [a.title isEqualToString:@"Edit Pages"];
}

static BOOL
has_ipa(UIMenu *menu)
{
	for (UIMenuElement *e in menu.children) {
		if ([e isKindOfClass:[UIAction class]] && [((UIAction *)e).identifier isEqualToString:EIP_ITEM]) return YES;
		if ([e isKindOfClass:[UIMenu class]] && has_ipa((UIMenu *)e)) return YES;
	}
	return NO;
}

/* MENU with ITEM right after its "Edit Pages" (at any depth); nil when there is none */
static UIMenu *
with_ipa_after_edit_pages(UIMenu *menu, UIAction *item)
{
	NSMutableArray *children = [menu.children mutableCopy];
	for (NSUInteger i = 0; i < children.count; i++) {
		UIMenuElement *e = children[i];
		if (is_edit_pages(e)) {
			[children insertObject:item atIndex:i + 1];
			return [menu menuByReplacingChildren:children];
		}
		if ([e isKindOfClass:[UIMenu class]]) {
			UIMenu *inner = with_ipa_after_edit_pages((UIMenu *)e, item);
			if (inner != nil) {
				children[i] = inner;
				return [menu menuByReplacingChildren:children];
			}
		}
	}
	return nil;
}

/* -[SBRootFolderView editMenu]: Apple's menu, plus Install IPA right below Edit Pages */
static id
my_edit_menu(UIView *self, SEL sel)
{
	UIMenu *menu = ((id (*)(id, SEL))orig_edit_menu)(self, sel);
	if (![menu isKindOfClass:[UIMenu class]] || has_ipa(menu)) return menu;
	__weak UIView *weak = self;     /* the root folder view: in the Home Screen's window, open_picker finds its top controller */
	UIAction *ipa = [UIAction actionWithTitle:@"Install IPA" image:[UIImage systemImageNamed:@"square.and.arrow.down"]
		identifier:EIP_ITEM handler:^(UIAction *a) { open_picker(weak); }];
	UIMenu *changed = with_ipa_after_edit_pages(menu, ipa);
	BOOL after = changed != nil;
	if (changed == nil) changed = [menu menuByReplacingChildren:[menu.children arrayByAddingObject:ipa]];
	static int told;
	if (told++ < 2) {
		NSMutableArray *ids = [NSMutableArray array];
		for (UIMenuElement *e in menu.children) {
			[ids addObject:[e isKindOfClass:[UIAction class]] ? (((UIAction *)e).identifier ?: @"?") : NSStringFromClass([e class])];
		}
		eip_log([NSString stringWithFormat:@"Install IPA in the edit menu (%@; Apple's items: %@)",
			after ? @"below Edit Pages" : @"at the end", [ids componentsJoinedByString:@","]]);
	}
	return changed;
}


static BOOL
hk_replace(Class cls, SEL sel, IMP mine, IMP *orig)
{
	Method m = class_getInstanceMethod(cls, sel);
	if (m == NULL) return NO;
	*orig = method_getImplementation(m);
	if (!class_addMethod(cls, sel, mine, method_getTypeEncoding(m))) {
		method_setImplementation(class_getInstanceMethod(cls, sel), mine);
	}
	return YES;
}

__attribute__((constructor)) static void
hakios_installer_init(void)
{
	if (strcmp(getprogname(), "SpringBoard") != 0) return;
	[[NSNotificationCenter defaultCenter] addObserverForName:UIApplicationDidFinishLaunchingNotification object:nil
		queue:[NSOperationQueue mainQueue] usingBlock:^(NSNotification *n) {
		static BOOL done;
		if (done) return;
		done = YES;
		Class b = objc_getClass("SBHEditingWidgetButton");
		BOOL a = NO, l = NO;
		if (b != Nil) {
			a = hk_replace(b, @selector(didMoveToWindow), (IMP)my_did_move, &orig_did_move);
			l = hk_replace(b, @selector(layoutSubviews), (IMP)my_layout, &orig_layout);
		}
		Class rfv = objc_getClass("SBRootFolderView");
		BOOL m = rfv != Nil && hk_replace(rfv, sel_registerName("editMenu"), (IMP)my_edit_menu, &orig_edit_menu);
		eip_log([NSString stringWithFormat:@"built in (libhakios-installer): the + %@, the edit menu %@", a && l ? @"hooked" : @"NOT hooked",
			m ? @"hooked" : @"NOT hooked"]);
	}];
}
