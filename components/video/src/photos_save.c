/*
 * photos_save.c (2026-12-21): screen recordings (and any other moved-in file) into Photos, in assetsd.
 *
 * replayd hands its finished movie (/private/var/mobile/Library/ReplayKit/ScreenRecording_*.mp4) to Photos. assetsd
 * validates it (passes), then moves it into the library with +[PLFileUtilities secureMoveItemAtURL:toURL:capabilities:
 * error:], which calls renamex_np(from, to, [capabilities isSecludeRenameCapable] ? RENAME_SECLUDE : 0).
 * -[PLFileSystemCapabilities isSecludeRenameCapable] only asks isGenCountCapable, which is the volume's
 * VOL_CAP_INT_RENAME_EXCL bit: APFS has both. Our /private/var (fs/ramfs) has RENAME_SWAP and RENAME_EXCL but no
 * RENAME_SECLUDE, so the rename was ENOTSUP (45, "reason: Operation not supported") and Photos gave up: "Unable to
 * create asset from validated resources" (PHPhotosErrorDomain 3302) -> ReplayKit "Failed due to Photos failure".
 * Here the question is answered "no", and Photos renames plainly.
 */
#include <dispatch/dispatch.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdbool.h>

void vtpv_say(const char *format, ...);

static BOOL
no_seclude(id self, SEL _cmd)
{
	(void)self;
	(void)_cmd;
	return NO;
}

static void
install(void *context)
{
	intptr_t tries = (intptr_t)context;
	Class c = objc_getClass("PLFileSystemCapabilities");
	Method m = c != Nil ? class_getInstanceMethod(c, sel_registerName("isSecludeRenameCapable")) : NULL;

	if (m != NULL) {
		method_setImplementation(m, (IMP)no_seclude);
		vtpv_say("paravirtual photos: files are moved into the library with a plain rename");
	} else if (tries < 30) {   /* (PhotoLibraryServicesCore not loaded yet) */
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0),
		    (void *)(tries + 1), install);
	} else {
		vtpv_say("paravirtual photos: PLFileSystemCapabilities not found");
	}
}

void
photos_save_start(void)
{
	install((void *)0);
}
