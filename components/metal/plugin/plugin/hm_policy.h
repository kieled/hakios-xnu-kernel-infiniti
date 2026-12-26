/*
 * hm_policy.h: process allowlist, boot-arg parsing, Turnip/m2v runtime policy,
 * and telemetry cadence rules for HakiosMetalCA.m.
 *
 * Kept pure C (with Darwin sysctl/dyld wrappers gated by __APPLE__) so the
 * policy rules can be compiled and exhaustively unit-tested on the host.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef HM_POLICY_H
#define HM_POLICY_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The processes shown the device besides the window server: those whose Metal was seen to work (a comma-separated
 * list; cameracaptured and PosterBoard, on the boot line's metal_procs= until 2026-11-25: the line is full).
 *
 * Not com.apple.WebKit.GPU and not mediaplaybackd (looked at 2026-11-25, Safari playing nothing): without a device
 * they are the two that lose least. WebKit's only callers of MTLCreateSystemDefaultDevice are WebGL, WebGPU and its 3D
 * meshes; in MediaToolbox, CoreMedia, AVFCore and the audio frameworks there is none, and VideoToolbox's pixel
 * transfer falls back (a decoded 420v picture was on the screen right after mediaplaybackd's refusal,
 * boot-r5-freeze.log). With one, what any web page draws reaches the GPU that the window server draws with.
 * metal_procs=com.apple.WebKit.GPU,mediaplaybackd tries it.
 *
 * Not MediaRemoteUI: it dies without one (a trap on a nil MediaCoreUI.MetalContext.shared, each time something plays),
 * but the 16.5 boot that gave it one had resprings all the time, cause not found.
 *
 * iconservicesagent was tried: it draws icons with RenderBox (SwiftUI's renderer) and IconRendering's
 * effects, and with the device its home screen icons came out with parts of their symbols missing -- RenderBox's
 * custom effects call visible functions this plug-in does not link (custom_fn, custom_blend) -- where without one it
 * draws them whole on the processor. metal_procs=iconservicesagent shows it the device again, to work on that.
 */
/* (2026-11-26) faceunlockd: Face ID's engine (components/faceid) -- Vision's CoreImage died without a device on 16.5 (SIGSEGV,
 * 11-20: faceprobe/faceunlockd were in metal-apps); it runs Vision on the CPU, the device only for CoreImage's context */
/* (2026-11-26 r9) Preferences: Settings' Face ID enrolment draws its crosshairs with an MTKView
 * (-[BKUIPearlCrossHairsRenderingView drawRect:] -> MTLSPathBufferData, SIGSEGV far 0x20 without a device, boot-r9-tests1.log) */
/* (2026-11-28 wallpaper) the poster extensions: they draw their posters' snapshots -- the gallery's tiles ("Add New
 * Wallpaper") and Settings > Wallpaper's previews -- with CoreAnimation on Metal in their own processes, and without a
 * device every tile and preview stayed empty (boot-r9-wp27-c.log: each of them "not shown the device"); AegirPoster
 * (Astronomy) aborted 40 times in -[NUNICalliopeResourceManager _generatePipelineCshName:] (no pipeline without a
 * device). The lock screen's own wallpaper is CollectionsPoster's too: if it goes wrong, this list is where to look.
 * (2026-11-28 ~18:35) MercuryPosterExtension kept OUT of default HM_POSTERS for upstream safety on older A660/non-SM8850
 * boards (where it hit metal2vulkan's 3 s GPU wait limit on early bringup); boards with Adreno 840v2 (SM8850 / OnePlus 15,
 * 2-ring preemption + 100% GMEM + IFPC) opt in via boot-arg metal_procs=MercuryPosterExtension (metal_not=MercuryPosterExtension
 * overrides).
 * (2026-12-25) CollectionsPoster taken OUT of default HM_POSTERS: on iOS 27 its texture asks for ASTC format 204
 * (MTLPixelFormatASTC_4x4_sRGB), which metal2vulkan refuses every frame (c0/0 d0 p0 x1 R0 D0) while spinning 1.7-3.1 s
 * CPU/10 s and churning 47+ 1242x2688 IOSurfaces; lock screen wallpaper renders cleanly via libhakios-wallpaper.dylib +
 * backboardd without it (metal_procs=CollectionsPoster re-enables). */
#define HM_POSTERS      "EmojiPosterExtension,GradientPosterExtension," \
                        "PhotosPosterProvider,AegirPoster,ClockPosterExtension"

/* (2026-11-28 ~19:40) Maps: without a device its map stays empty ("Maps is not shown the device", boot-r9-wp27-l-apps.log);
 * listed to see whether its Metal map draws (metal_not=Maps takes it out again) */
/* (2026-12-04) com.apple.WebKit.GPU: the 11-25 note above was wrong for 27. Its remote layer tree draws page layers with
 * CoreAnimation on Metal, and without a device those layers stayed empty: YouTube's video title, the player's
 * previous/next arrows and full-screen button (owner, 12-04). With metal_procs=com.apple.WebKit.GPU all of them came back
 * (owner: "video titles and playback buttons and full screen button are there now"), sound and playback unchanged;
 * metal_not=com.apple.WebKit.GPU undoes. mediaplaybackd stays out. */
/* (2026-12-10) MediaRemoteUI: the lock screen's Now Playing player. Without a device it trapped (signal 5, brk #1 at
 * MediaRemoteUI +0x21e38, right after "MediaRemoteUI is not shown the device") as soon as it was shown: the player flashed
 * for a moment, then the lock screen kept only its empty glass container (owner, 12-10). */
/* (2026-12-12) Weather: on the boot line's metal_procs=Weather since 12-08 (its animated backgrounds); built in here at the
 * owner's word ("it should be built into the image"), the boot line drops it. */
/* (2026-12-25) WidgetRenderer_Default: Home Screen / Lock Screen widget renderer; enabled by default so widgets
 * render on Metal GPU (metal_not=WidgetRenderer_Default takes it out again).
 * ScreenshotServicesService, MarkupPrivateExtension (ios-hyper 1d7ffdf2): screenshot preview and Markup in
 * Photos/Files abort in PencilKit (PKMetalResourceHandler nil paint_kernel) without a Metal device. */
#define HM_SHOWN        "cameracaptured,PosterBoard,faceunlockd,Preferences,AppStore,Maps,com.apple.WebKit.GPU,MediaRemoteUI,Weather,WidgetRenderer_Default,ScreenshotServicesService,MarkupPrivateExtension," HM_POSTERS

/*
 * (2026-11-28, wallpaper) The processes whose Metal no-copy buffers (newBufferWithBytesNoCopy) Turnip imports as they are,
 * through the kernel's kHakiosHost (BoardGPU.cpp hostBuffer): TU_DARWIN_HOST_IMPORT=1 in them alone. Without it Turnip
 * answers every such import "unsupported" (RW_HOST 0xe00002c7), metal2vulkan refuses the buffer (HostMemory
 * NotRepresentable) and the frontend gives the caller nil. PosterBoard met that drawing the Wallpaper pane's poster
 * picture (boot-r9-wp27-a.log: an 880x1912 BGRA no-copy buffer, 6733824 bytes, refused). Never the window server: there
 * every live import is named in every submission and pushed out of the cache, which froze the 16.5 phone (tu_host=1, all
 * processes, stays the test of that). CollectionsPoster and MercuryPosterExtension are listed for runs that show them
 * the device (metal_procs=); a process not shown the device never gets here. Boot-arg tu_host=0: none.
 */
#define HM_HOST_IMPORT  "PosterBoard,CollectionsPoster,MercuryPosterExtension," HM_POSTERS

/* Whether NAME is one of the comma-separated words of LIST (ending at a space or NUL). */
bool hm_listed(const char *list, const char *name);

/* Whether TOKEN appears as a whitespace-delimited token in ARGS. */
bool hm_boot_arg_token_present(const char *args, const char *token);

/* Extract the whitespace-delimited value following KEY (e.g. "tu_debug=") into OUT. */
bool hm_boot_arg_extract_value(const char *args, const char *key, char *out, size_t out_size);

/* Pure decision logic for whether process NAME should be shown the Metal device.
 * Sets *cam_disabled = true when cameracaptured is hidden specifically by cam=0. */
bool hm_policy_should_show(const char *name, const char *bootargs, bool has_m2v, bool is_owner_app, bool *cam_disabled);

enum hm_tu_host_mode {
	HM_TU_HOST_OFF = 0,
	HM_TU_HOST_BOOTARG = 1,
	HM_TU_HOST_LISTED = 2,
};

/* Pure decision logic for TU_DARWIN_HOST_IMPORT. */
enum hm_tu_host_mode hm_policy_tu_host_mode(const char *name, const char *bootargs, bool is_window_server);

enum hm_tu_autotune_kind {
	HM_TU_OV_NONE = 0,
	HM_TU_OV_DEFAULT,
	HM_TU_OV_DEBUG,
	HM_TU_OV_ALGO,
};

struct hm_tu_autotune_override {
	enum hm_tu_autotune_kind kind;
	char value[64];
	char flags[64];
};

/* Parse the contents of /private/var/tmp/tu_autotune. Returns true if an override is active. */
bool hm_policy_parse_tu_autotune(const char *raw, struct hm_tu_autotune_override *out);

struct hm_tele_policy {
	int every;
	bool tele_enabled;
	bool tele_explicit_off;
	bool others;
};

/* Pure decision logic for m2v_tele=S / m2v_tele_all=1 polling cadence. */
void hm_policy_tele_config(const char *prog, const char *bootargs, bool is_ws, struct hm_tele_policy *out);

/* Platform runtime helpers (Darwin sysctl/dyld/getprogname). */
bool hm_read_bootargs(char *buf, size_t size);
bool hm_boot_arg_set(const char *what);
bool hm_window_server(void);
bool hm_owner_app(void);

#ifdef __cplusplus
}
#endif

#endif /* HM_POLICY_H */
