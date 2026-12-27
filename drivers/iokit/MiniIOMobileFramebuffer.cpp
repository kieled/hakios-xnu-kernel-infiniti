/*
 * MiniIOMobileFramebuffer: a stand-in for Apple's display driver family, as seen by
 * IOMobileFramebuffer.framework (and through it by CoreAnimation's window server).
 *
 * The display is the framebuffer the boot loader left us (the one the kernel's text console
 * draws on). There is no hardware behind it that we drive: a "swap" copies the pixels of the
 * surfaces of its layers into that memory, and "vsync" is a timer.
 *
 * The protocol (selectors and the layout of the swap request) was worked out from the
 * user-space side of Darwin 16.5. Everything not implemented is logged once.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <kern/thread_call.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <machine/machine_routines.h>
#include <os/atomic_private.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/proc.h>

extern "C" {
#include <console/video_console.h>
#include "../../bsd/dev/board/board.h"   /* (the board's table: flipping's pipe, control path and reservation) */
#include "../../bsd/dev/board/dpu13_scanout.h"
extern struct vc_info vinfo;            /* the boot framebuffer, as the text console knows it */
}

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOKernelReporters.h>

#include "MiniIOSurface.h"

extern "C" void hakios_tl(const char * format, ...) __printflike(1, 2);
extern "C" void loader_log_line(const char * line);
/* hakios: once user space owns the console the kernel's IOLog reaches no log we can read: say it in the loader's */
#define IOLog(...) hakios_tl(__VA_ARGS__)


/* IOConnectCallMethod selectors of the framebuffer user client (Darwin 16.5) */
enum {
	kFBMethodGetLayerDefaultSurface = 3,
	kFBMethodSwapBegin              = 4,
	kFBMethodSwapEnd                = 5,
	kFBMethodSwapWait               = 6,
	kFBMethodGetID                  = 7,
	kFBMethodGetDisplaySize         = 8,
	kFBMethodRequestPowerChange     = 12,
	kFBMethodSetDebugFlags          = 15,
	kFBMethodSetGammaTable          = 17,
	kFBMethodIsMainDisplay          = 18,
	kFBMethodSwapSignal             = 20,
	kFBMethodSetDisplayDevice       = 22,
	kFBMethodGetDigitalOutState     = 25,
	kFBMethodGetGammaTable          = 27,
	kFBMethodGetDotPitch            = 28,
	kFBMethodGetDisplayArea         = 29,
	kFBMethodSetVideoPowerSavings   = 33,
	kFBMethodSetBrightnessCorrection = 50,
	kFBMethodSwapCancel             = 52,
	kFBMethodSetMatrix              = 55,
	kFBMethodGetColorRemapMode      = 57,
	kFBMethodSetParameter           = 68,
	kFBMethodNotifications          = 72,
	kFBMethodChangeFrameInfo        = 73,
	kFBMethodSupportedFrameInfo     = 74,
	kFBMethodGetCurrentAbsoluteTime = 77,
	kFBMethodGetBlock               = 79,
	kFBMethodSwapCancelAll          = 81,
	kFBMethodGetProtectionOptions   = 82,
	kFBMethodSetContrast            = 84,
	kFBMethodBindDisplay            = 88,
};

/* The swap request (IOMobileFramebufferSwapEnd): 0x46c bytes, of which we read these. */
#define SWAP_SIZE               0x46c
#define SWAP_ID                 0x50
#define SWAP_SURFACE(layer)     (0x54 + 4 * (layer))    /* surface number, 0 = none */
#define SWAP_SOURCE(layer)      (0x64 + 16 * (layer))   /* x, y, width, height in the surface */
#define SWAP_ENABLED(layer)     (0xa4 + 4 * (layer))
#define SWAP_DEST(layer)        (0xc4 + 16 * (layer))   /* x, y, width, height on the display */
#define SWAP_LAYERS_SET         0x104                   /* bit per layer given in this swap */
#define SWAP_LAYERS_CLEARED     0x108
#define SWAP26_SIZE             0x588                   /* Darwin 26's request ... */
#define SWAP26_SHIFT            0x48                    /* ... with these fields that much further on */
#define SWAP_LAYERS             4

#define kFBNotifyVSync          5
#define kFBNotifyTypes          8
#define kFBRefreshHz            60                      /* matches the 60 Hz hardware scanout left by DisplayDxe; overridable via fb_hz */

#define FRAME_TIMES             64                      /* milliseconds told apart between two frames */
#define FRAME_PAUSE             90                      /* from so many on, nothing was moving: not a slow frame */
#define SWAP_GPU_MS             500                     /* a frame the GPU has not drawn by then is shown as it is */
#define SWAP_NEW_MS             33                      /* ... and one not yet given to the GPU at all is waited for this long (show()) */
#define SHOWN_SLOTS             8                       /* the surfaces whose last shown submission is kept (fShown) */
#define SWAP_HELD_MS            700                     /* a swap that cannot be taken by then is not shown at all */

#define FOURCC(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))

static uint64_t gFBLogged[2];           /* selectors already reported */
static uint8_t  gFBCalls[128];          /* how many calls of each selector were traced */

/*
 * The display user space is told about. The system carries the identity of an iPhone (the loader's
 * identity.h, from the IPSW's device tree), and Darwin knows what screen that phone has: with any other
 * size MobileGestalt reports an unknown screen class and the user interface has no layout for it.
 * So the display is always the iPhone's -- the loader puts its pixels in /chosen/display-size and its
 * scale in /chosen/display-scale -- and a swap scales the picture to the panel that is really there
 * (in QEMU the loader makes the panel exactly this size and nothing is scaled). Without the loader's
 * word it is the iPhone X's. Boot-args fbwidth= and fbheight= change the size reported (0: the panel's).
 */
#define kFBDefaultWidth         1125
#define kFBDefaultHeight        2436
#define kFBDotsPerInch          458             /* the iPhone X's: other widths are given in proportion */
#define kFBNotGiven             0xffffffffu

static TUNABLE(uint32_t, gFBWidth, "fbwidth", kFBNotGiven);
static TUNABLE(uint32_t, gFBHeight, "fbheight", kFBNotGiven);
/*
 * Boot-arg fbscale=N: the same points drawn at N pixels a point instead of the iPhone's own scale (fbscale=2 on
 * an iPhone X's 375 x 812 points). Everything that is drawn is drawn by the processor, and this is that many
 * fewer pixels to draw; the picture is then enlarged to the panel and is that much less sharp.
 */
#define kFBDefaultScale         3
static TUNABLE(uint32_t, gFBScale, "fbscale", 0);
/* Boot-arg fbtrace=N: log the first N calls of every selector (default 3). */
static TUNABLE(uint32_t, gFBTrace, "fbtrace", 3);

/*
 * A recording of the screen, for a machine one cannot look at while it runs (the phone is
 * reached only through the boot loader, before and after the kernel).
 * Boot-args rec_secs=N [rec_start=S] [rec_mb=M]: from S seconds after the first frame, for N
 * seconds, every frame that is shown is also kept -- one pixel of every REC_STEP in each
 * direction, three bytes a pixel -- in a piece of memory of M megabytes (default 480, which
 * is 520 frames) that is left in place when the kernel returns to the loader. The loader
 * hands it to the host ("bench recording"), where tools/recording.py makes a video of it.
 *
 *   struct rec_header, then per frame: struct rec_frame, width * height pixels (R, G, B)
 *
 * Boot-arg rec_ring=1: when the memory is full the recording does not stop but goes on over its
 * oldest frames, so that what it holds at the end is the last of the run: for something that
 * happens once in a long session, the run is ended right after it (five fingers) and the frames
 * before it are there. The header ("RWREC003") says where the oldest frame is (frames are all
 * the same size, one after the other) and when the recording began, in the kernel's time, for the
 * frames to be matched with what the window server's per-frame lines (glframes=1,
 * userland/src/eagl.c) say. rec_step=N (2 to 8, default 3) keeps one pixel of every N instead of 3:
 * N = 4 holds 1.8 times as many frames, 6 four times. The memory is taken from the system's for the
 * whole run: 640 MB of it under a long session of applications had Darwin killing processes for
 * memory, SpringBoard and the window server among them (two respring in one run); 256 did not.
 */
static TUNABLE(uint32_t, gRecSeconds, "rec_secs", 0);
static TUNABLE(uint32_t, gRecStart, "rec_start", 0);
static TUNABLE(uint32_t, gRecMegabytes, "rec_mb", 480);
static TUNABLE(uint32_t, gRecRing, "rec_ring", 0);
static TUNABLE(uint32_t, gRecStep, "rec_step", 3);
static TUNABLE(uint32_t, gDiff, "fb_diff", 0);
/*
 * Boot-arg fb_filter=0: the picture is scaled to the panel nearest neighbour, as it once was. The
 * iPhone's 1125 x 2436 on this panel's 1080 x 2400 is 45 columns and 36 rows fewer: nearest
 * neighbour leaves out every 25th column and every 67th row, and where one of them goes through a
 * letter or a slanting line, that is a step in it or a stroke a pixel thinner -- text and lines a
 * little crooked, here and there and never in the same places twice. By default every pixel of the
 * panel is worked out from the four of the picture around where it falls (bilinear).
 */
static TUNABLE(uint32_t, gFilter, "fb_filter", 1);
/*
 * Boot-arg fb_hz=N (0: auto-detect from the panel's readout period when known, snapping to 120/90/60 Hz,
 * otherwise 60 Hz; 1..240: advertise N Hz explicitly).
 */
static TUNABLE(uint32_t, gRefreshHz, "fb_hz", 0);
static TUNABLE(uint32_t, gOnTheBeat, "fb_beat", 0);
/*
 * Boot-arg fb_double=1: the frame is scaled into a copy in ordinary memory first and copied to the
 * panel's memory afterwards. Without a tearing-effect signal or a page flip that hides no tear, and on
 * the phone (30 October, rc.jobs.latency-bench, tools/smoothness.py) it cost the window server: the
 * presenter took 5.4 ms a frame instead of 3.1 (median) and twice as many of the window server's own
 * frames took over 16.7 ms, the copy's memory traffic beside the GPU's. Off by default.
 */
static TUNABLE(uint32_t, gDoubleBuffer, "fb_double", 0);
/*
 * Boot-arg fb_threads=N (1 to 8): so many processors scale a frame onto the panel together (see
 * drawRows()). Three by default: a frame is in the panel's memory 3 ms after its turn instead of 9
 * to 10 (the phone, 15 October; fb_threads=1 is how it was).
 */
static TUNABLE(uint32_t, gThreads, "fb_threads", 4);
/*
 * Boot-arg fb_yuv=1: a swap layer of two planes ('420f', '420v': a video's frames, the camera's preview) is drawn as
 * well, under the others, and the four-byte layers drawn after it in that swap are laid over it by their alpha
 * (premultiplied, as CoreAnimation renders them). iOS hands a video to the display as a layer of its own and leaves a
 * transparent hole for it in the layer of everything else; without, the hole is a black one (Camera.app's preview).
 * On by default (fb_yuv=0: such a layer is left out, as before); a swap without one is drawn as before either way.
 */
static TUNABLE(uint32_t, gYUV, "fb_yuv", 1);
/*
 * Boot-arg fb_small=0: the drawers anywhere, as before. By default, on a phone with slower cores
 * (three Cortex-A55 beside four A78 on a Snapdragon 780G), the presenter and its helpers are bound to those, one
 * each, and there are no more of them than there are such cores. Kernel threads run above every
 * thread of the user interface: drawing a frame on four of the fast cores at once took them from
 * SpringBoard, the window server and the application for 5 to 9 ms of every frame, and during a
 * launch interrupted by the home gesture all seven cores were busy (the phone, 30 October). The
 * scaling streams through memory and keeps up on the small cores.
 * That was with the frame written behind the panel's readout, band by band, which paced the copy whichever core
 * did it. Shown by address (flipping) the copy is as fast as its cores: 10-13 ms a frame on the A55s, 2-4 on the
 * A78s, and with the Edge scheduler keeping the interface on the A78s the frames came faster with the copy there --
 * the home screen's pages 63 a second against 55, Settings' list 89 against 73, Notification Center 83 against 62
 * (the display driver's fps lines, 25 November). So 0 by default now; fb_small=1 binds them to the A55s again.
 */
static TUNABLE(uint32_t, gSmallCores, "fb_small", 0);
extern "C" unsigned hakios_slow_cores(void);           /* osfmk/arm64/psci_smp.c */
extern "C" int hakios_bind_slow_core(unsigned n);
extern "C" bool hakios_display_colour(const int64_t matrix[9]); /* bsd/dev/board/backlight.c */

static void
bindDrawer(unsigned index, const char * who)
{
	int cpu;

	if (!gSmallCores || hakios_slow_cores() < 2) {
		return;
	}
	cpu = hakios_bind_slow_core(index);
	if (cpu >= 0) {
		IOLog("MiniIOMobileFramebuffer: %s on cpu %d, a slower core\n", who, cpu);
	} else {
		IOLog("MiniIOMobileFramebuffer: %s anywhere: no slower core up for it\n", who);
	}
}
#define SWAP_QUEUE              2                       /* frames that may wait for the panel at most (fb_queue=0 auto: 1 with DPU flip, 2 on CPU copy fallback) */
static TUNABLE(uint32_t, gQueue, "fb_queue", 0);
static inline unsigned
swapQueue(unsigned flipCount)
{
	if (gQueue >= 1 && gQueue <= SWAP_QUEUE) {
		return gQueue;
	}
	return flipCount != 0 ? 1 : SWAP_QUEUE;
}
/*
 * Boot-arg touch_lat=1: a line for every swap handed over ("tl: s ID at US") and for every frame
 * put on the panel ("tl: v ID ready US shown US done US": the GPU done with it, its beat come, the
 * pixels in the panel's memory), in microseconds of mach_absolute_time, for measuring how long a
 * touch takes to show (tools/latency.py; the touch's own lines: bsd/dev/board/input.c).
 */
static TUNABLE(uint32_t, gTouchLat, "touch_lat", 0);
/* boot-arg fb_fps (1, the default): a line a second while something moves, the frames shown in it ("fps:") */
static TUNABLE(uint32_t, gFps, "fb_fps", 1);
/*
 * Flipping (boot-arg fb_flip, 1 by default where the board names the pipe the firmware scans its framebuffer out through,
 * soc: [display] scanout_pipe, ctl0; board: [screen] flip_region). Written into the one buffer the panel is read from,
 * each frame had to wait for the readout band by band -- some 9 ms of every frame's 16 in this driver, the window
 * server's frames held behind it (logs/195040-run.log: 15.8 ms a frame here, 4 of them waiting for the GPU). Instead
 * the frame is drawn into a buffer the panel is not reading, as fast as it can be written, and shown by its address:
 * the pipe's SRC0_ADDR, which takes at the next refresh once the control path's flush has the pipe's bit (Linux's
 * dpu_hw_sspp / dpu_hw_ctl). FLIP_BUFFERS of them in the firmware's reservation (Android's cont_splash_region,
 * outside the loader's window for this kernel): the one on the panel, the one flushed and not yet taken, and the one
 * drawn into.
 */
static TUNABLE(uint32_t, gFlip, "fb_flip", 1);
#define FLIP_BUFFERS            3
#define FLIP_NONE               (~0u)
#define SSPP_SRC0_ADDR          0x14
#define CTL_FLUSH               0x18
#define INTF_INTR_STATUS        0x1c4                   /* (DPU 7's interface interrupts, dpu_hw_interrupts.c: bit 0 an underrun) */
/* the pipe's fetch and its scaler (dpu_hw_sspp.c, dpu_hw_util.c: QSEED3, whose layout QSEED3LITE keeps; the device tree's
 * qcom,sde-sspp-qseed-off 0xa00, version 0x3000 as the pipe answers) */
#define SSPP_SRC_SIZE           0x00
#define SSPP_SRC_XY             0x08
#define SSPP_SRC_YSTRIDE0       0x24
#define SSPP_SW_PIX_EXT         0x100                   /* C0, C1C2, C3 at 0x10 apart: LR, TB, REQ_PIXELS */
#define QSEED                   0xa00
#define QSEED_OP_MODE           (QSEED + 0x04)
#define QSEED_PHASE_STEP_Y_H    (QSEED + 0x10)
#define QSEED_PHASE_STEP_Y_V    (QSEED + 0x14)
#define QSEED_PHASE_STEP_UV_H   (QSEED + 0x18)
#define QSEED_PHASE_STEP_UV_V   (QSEED + 0x1c)
#define QSEED_PRELOAD           (QSEED + 0x20)
#define QSEED_SRC_SIZE_Y_RGB_A  (QSEED + 0x40)
#define QSEED_SRC_SIZE_UV       (QSEED + 0x44)
#define QSEED_DST_SIZE          (QSEED + 0x48)
#define QSEED_PHASE_INIT_Y_H    (QSEED + 0x90)          /* ... Y_V, UV_H, UV_V after it */
/* DPU 13.0 SSPP v13 & QSEED3lite v3.5 offsets live in drivers/board/dpu13_scanout.h */
/*
 * Boot-arg fb_scanout (1 by default, with flipping): a frame that is the window server's one surface over the whole
 * display, made in one piece for it (MiniIOSurfaceSetScanout), is not copied at all -- the pipe fetches the surface
 * itself and its scaler stretches it to the panel, as Android's display driver shows its frames. The copy took the
 * presenter 2-4 ms of a frame on the A78s (its helpers on several of them at once, above the interface's threads) and
 * kept the kernel at a second of processor time in two; the phone ran at 85 C, its cores held at 1.2-1.5 GHz.
 */
static TUNABLE(uint32_t, gScanout, "fb_scanout", 1);
#define INTF_INTR_CLEAR         0x1c8
extern "C" void loader_screen_shown(uint64_t phys);
extern "C" void loader_screen_shown_frame(uint64_t phys, uint32_t width, uint32_t height, uint32_t stride);
extern "C" void hakios_mmio_watch(const char * name, uint32_t phys);
#include "../../bsd/dev/board/dpu13_bench.h"
extern "C" void hakios_cpufreq_frame_hint(uint32_t gap_ms);
extern "C" bool hakios_cpufreq_touch_recent(uint32_t window_ms);
extern "C" void hakios_gpu_boost(void) __attribute__((weak));
extern "C" bool hakios_gpu_ready(void) __attribute__((weak));
#define CTL_INTF_FLUSH          0x110
#define CTL_FLUSH_INTF          (1u << 31)              /* (dpu_hw_ctl.c: INTF_IDX, with CTL_INTF_FLUSH's bit for the interface) */
#define CTL_FLUSH_DSPP          (1u << 29)              /* (dpu_hw_ctl.c: DSPP sub-block flush pending, board/backlight.c PCC) */
class IOMobileFramebuffer;
static IOMobileFramebuffer * gFlipping;         /* the one that flips, for hakios_display_quiesce() */

static inline uint64_t
micros(uint64_t absolute)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(absolute, &ns);
	return ns / 1000;
}

static uint32_t panelRefreshHz(void);

static inline uint32_t
refreshHz(void)
{
	if (gRefreshHz >= 1 && gRefreshHz <= 240) {
		return gRefreshHz;
	}
	return panelRefreshHz();
}
static inline uint32_t
recStep(void)
{
	return gRecStep >= 2 && gRecStep <= 8 ? gRecStep : 3;
}
#define REC_STEP        recStep()

/*
 * The panel's own refresh (boot-arg fb_scan, on by default; bsd/dev/board/adreno.c says where it is
 * read from). A command-mode panel: at each of its refreshes the display controller
 * reads this framebuffer out to it, top to bottom, in about half a refresh, and leaves it alone the
 * rest. Redwood's is a video one, read out all the time but its blanking (8.23 of 8.34 ms): a band then
 * has a refresh's time between its two readouts, the next band a line later. Without this its frames
 * were written whenever they came, and with frames coming faster than 60 a second the panel showed
 * bands of the frame before. Two things follow from knowing when:
 *   - the refresh told to the window server (the "vsync" of the user client below) is the panel's,
 *     not a timer of ours that drifts against it: a frame now and then shown twice and the next not
 *     at all is what such a drift looks like;
 *   - every band of rows of a frame is written only between the readout of it before (already
 *     read, the band may change) and the next (it must be done by then), all bands for the same
 *     next readout, the frame's target: that readout shows all of the new frame, none of it torn.
 * The model: a readout began at `start` (the counter said `frame`), they come every `period`, and a
 * line takes `line_ticks` to read out. It is kept up to date from the counters (scanObserve()).
 */
extern "C" bool hakios_display_scan_start(void);
extern "C" bool hakios_display_scan(uint32_t * frame, uint32_t * line);
extern "C" bool hakios_display_scan_video(void);
static TUNABLE(uint32_t, gScan, "fb_scan", 1);
/* fb_scan_lead=US: the first lead from a frame's start to its target, 1000 to 8000 microseconds (default 2000) */
static TUNABLE(uint32_t, gScanLeadUs, "fb_scan_lead", 2000);

struct panel_scan {
	bool            ok;
	uint32_t        lines;          /* lines a readout */
	uint64_t        line_ticks;     /* absolute time a line */
	uint64_t        period;         /* absolute time from one readout to the next */
	uint64_t        start;          /* when the latest readout seen began */
	uint32_t        frame;          /* ... and the frame counter during it */
	uint64_t        ref_start;      /* the first readout seen, for the period */
	uint32_t        ref_frame;
};
static struct panel_scan gPanel;
#define SCAN_MARGIN_US  250             /* kept between a band's writing and the readout of it */

static uint32_t
panelRefreshHz(void)
{
	if (gPanel.ok && gPanel.period != 0) {
		uint64_t ns = 0;

		absolutetime_to_nanoseconds(gPanel.period, &ns);
		if (ns != 0) {
			uint32_t hz = (uint32_t) ((NSEC_PER_SEC + ns / 2) / ns);

			if (hz >= 115 && hz <= 125) {
				return 120;
			}
			if (hz >= 85 && hz <= 95) {
				return 90;
			}
			if (hz >= 55 && hz <= 65) {
				return 60;
			}
			if (hz >= 24 && hz <= 240) {
				return hz;
			}
		}
	}
	return kFBRefreshHz;
}

static inline uint64_t
usToAbs(uint64_t us)
{
	uint64_t t;

	nanoseconds_to_absolutetime(us * NSEC_PER_USEC, &t);
	return t;
}

/* Read the counters once; while a readout is going on, it says exactly when it began. */
static void
scanObserve(void)
{
	uint32_t frame, line;
	uint64_t now;

	if (!gPanel.ok || !hakios_display_scan(&frame, &line)) {
		gPanel.ok = false;
		return;
	}
	now = mach_absolute_time();
	if (line < 8 || line > gPanel.lines) {
		return;                         /* between two readouts (the counter stands at 1) */
	}
	gPanel.start = now - (uint64_t) line * gPanel.line_ticks;
	gPanel.frame = frame;
	if (frame - gPanel.ref_frame >= 240) {   /* four seconds and more: the period, to a part in 10^5 */
		gPanel.period = (gPanel.start - gPanel.ref_start) / (frame - gPanel.ref_frame);
	}
}

/* The first readout to begin at `after` or later. */
static uint64_t
scanNextStart(uint64_t after)
{
	uint64_t start = gPanel.start, period = gPanel.period;

	if (after <= start) {
		return start;
	}
	return start + (after - start + period - 1) / period * period;
}

/*
 * Before rows [y0, y1) are written for the readout that begins at `target`: wait until the readout
 * before it has read them. Says false if it is too late for them to be in time (the readout of
 * them in `target` begun or about to): written then, the frame is torn there.
 */
static bool
scanWaitRows(int32_t y0, int32_t y1, uint64_t target)
{
	uint64_t open, now = mach_absolute_time(), margin = usToAbs(SCAN_MARGIN_US);

	if (target == 0 || y1 <= y0) {
		return true;
	}
	open = target - gPanel.period + (uint64_t) y1 * gPanel.line_ticks + margin;
	if (now < open && open - now < gPanel.period) {
		clock_delay_until(open);
		now = mach_absolute_time();
	}
	return now + margin < target + (uint64_t) y0 * gPanel.line_ticks;
}

/* ... and after: were they written in time? */
static inline bool
scanInTime(int32_t y0, uint64_t target)
{
	return target == 0 || mach_absolute_time() <= target + (uint64_t) y0 * gPanel.line_ticks;
}

struct rec_header {
	char     magic[8];              /* "RWREC003" */
	uint32_t width, height;
	uint32_t frames;
	uint32_t oldest;                /* the place of the oldest frame (rec_ring; 0 until the memory has once been full) */
	uint64_t began;                 /* when the first frame was recorded, in nanoseconds of the kernel's time */
};
struct rec_frame {
	uint64_t nanoseconds;           /* since the first frame of the recording */
};

extern "C" uint64_t loader_recording[3];        /* { physical address, bytes, kernel address }: osfmk/arm64/loader_return.c */

/*
 * The panel's light made in software (bsd/dev/board/backlight.c, backend soft: a machine whose panel's
 * light cannot be set, QEMU among them): the frame is drawn into a copy in memory (as with fb_double)
 * and darkened on its way to the panel, so that a new level can be shown at once from that copy, also
 * when no new frame comes.
 */
extern "C" bool hakios_backlight_soft(void);
extern "C" bool hakios_backlight_is_off(void) __attribute__((weak));
extern "C" uint32_t hakios_backlight_dim(void);
extern "C" void hakios_backlight_set_redraw(void (*redraw)(void));

static inline uint32_t
dimPixel(uint32_t pixel, uint32_t dim)
{
	uint32_t rb = ((pixel & 0x00ff00ffu) * dim >> 8) & 0x00ff00ffu;
	uint32_t ga = (((pixel >> 8) & 0x00ff00ffu) * dim) & 0xff00ff00u;

	return rb | ga;
}

/* Rows from the copy in memory to the panel: as they are, or darkened (aligned 32-bit stores only). */
static void
toPanel(uint8_t * to, const uint8_t * from, size_t bytes)
{
	uint32_t dim = hakios_backlight_dim();

	if (dim >= 256) {
		memcpy(to, from, bytes);
		return;
	}
	volatile uint32_t * out = (volatile uint32_t *) to;
	const uint32_t * in = (const uint32_t *) from;

	for (size_t i = 0, n = bytes / 4; i < n; i++) {
		out[i] = dimPixel(in[i], dim);
	}
}

static uint32_t
swapWord(const uint8_t * swap, unsigned offset)
{
	uint32_t value;

	memcpy(&value, swap + offset, sizeof(value));
	return value;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

struct RowJob;

class IOMobileFramebuffer : public IOService
{
	OSDeclareDefaultStructors(IOMobileFramebuffer);

public:
	IOLock *        fLock;
	IOLock *        fFlipLock;
	bool            fFlipQuiescing;
	uint8_t *       fBase;                  /* the boot framebuffer: the panel */
	uint8_t *       fBackBuffer;            /* RAM backbuffer for tear-free double buffering */
	IOBufferMemoryDescriptor * fBackBufferDescriptor;
	/*
	 * A frame of more than one layer is put together here, in RAM, and copied to the panel once (copyBackBuffer()):
	 * a layer over another reads what is under it, and read from the panel's memory -- device memory -- the frame of
	 * Maps' map under the window server's took 100-115 ms. Made the first time such a frame comes; fBackBuffer is this
	 * for that frame alone (fComposing), unless there is a back buffer anyway (fb_double, the soft backlight).
	 */
	uint8_t *       fComposeBuffer;
	IOBufferMemoryDescriptor * fComposeDescriptor;
	bool            fComposing;
	uint32_t        fPanelWidth, fPanelHeight, fRowBytes;
	uint32_t        fWidth, fHeight;        /* the display as user space sees it */
	MiniIOSurface * fDefaultSurface;
	uint32_t        fSwapID;
	uint32_t        fSwapsShown;
	uint32_t        fLayersShown;           /* which layers the last swap had a surface in */
	bool            fGraphics;              /* the text console has been told to stop */
	/*
	 * A frame goes to the panel when the GPU is done with it: a thread of ours waits for that
	 * and copies it there, and whoever made the frame is back at the next one meanwhile. One
	 * frame waits at a time: the swap after it is held, in SwapEnd, until this one is being
	 * copied to the panel. Whoever draws is so at most two frames ahead of the panel, and
	 * needs a third surface to be that: CoreAnimation makes itself a new one for every frame.
	 * By default two frames may wait (boot-arg fb_queue=1: one, as before): CoreAnimation draws on a
	 * clock of its own, and a SwapEnd held past its next tick makes that tick late, the clock going
	 * on from there (rc.jobs.fps: 28% of the frames over 16.7 ms with two, 33% with one).
	 */
	IOLock *        fSwapLock;              /* around the next five */
	uint8_t         fSwap[SWAP_QUEUE][SWAP_SIZE];   /* the swaps on their way to the panel (fb_queue), from fSwapFirst on */
	MiniIOSurface * fSwapSurfaces[SWAP_QUEUE][SWAP_LAYERS]; /* ... their surfaces, held from SwapEnd on: their maker may let go of them */
	uint32_t        fSwapFresh[SWAP_QUEUE];         /* ... and the layers each one gave anew (its own SWAP_LAYERS_SET) */
	/*
	 * The layers as they stand. A swap gives the layers it sets and takes away those it clears; the others stay as the
	 * swap before left them -- the window server hands an app's Metal layer (Maps: VectorKit's drawable) to the display
	 * as layer 0 under its own frame, layer 1, then swaps layer 1 alone while the app's picture stands still. Each swap
	 * queued here is made whole from this: every layer's surface and rectangles, SWAP_LAYERS_SET all of them.
	 */
	uint8_t         fLayers[SWAP_SIZE];
	uint32_t        fShowFresh;                     /* show(): the layers the swap being shown gave anew */
	unsigned        fSwapFirst, fSwapsWaiting;
	/*
	 * ... and not whenever the GPU happens to be done, but on a beat of the refresh rate
	 * (boot-arg fb_beat=0: at once): frames then follow each other at an even pace whatever
	 * each took to draw, as long as there is one for every beat. The beat is this driver's own.
	 * (CoreAnimation does not go by the refresh notifications of this driver -- it never asks
	 * for them -- but by a clock of its own at the rate it reads here; and where the panel's
	 * scan is nobody can read: the display block's register clock is off.) It starts with a
	 * frame that comes later than a beat and a half after the one before -- the first after a
	 * pause, or every one of a renderer that does not keep up, the software one: such a frame
	 * is shown at once, a beat would only make it later still -- and gives way by an eighth of
	 * what a frame is early or late, so that frames are ready some six milliseconds before
	 * their beat: neither a slow one nor a quick one then lands on the wrong side of it.
	 */
	uint64_t        fBeat;                  /* the beat the last frame was shown on */
	uint64_t        fReady;                 /* when the last frame was ready to be shown */
	uint32_t        fStatOnBeat;            /* frames that waited for a refresh, and for how long together */
	uint64_t        fStatBeatWait;
	uint32_t        fStatSurfaces[8];       /* the first different surfaces the bottom layer was given */
	uint32_t        fStatHeld, fStatLost;   /* swaps that waited for the one before; that gave up waiting */
	uint64_t        fSwapTime;              /* when the last swap was handed over */
	uint64_t        fLastHintSwap;          /* when show() last ran, to gate cpufreq/GPU hints to active motion */
	uint32_t        fFastSwapStreak;        /* consecutive swaps with gap < 25 ms (>= 40 fps animation) */
	uint32_t        fStatSwapsLate;         /* swaps that came more than a refresh and a quarter after the one before (and no pause) */
	/*
	 * The same three for IOReport (MiniIOReport.cpp), as a phone's display driver has them: a channel group
	 * "Display", subgroup "Swaps", in the Field category (counts worth keeping in the device's analytics). These are
	 * never set back to zero; the ones above are, at every line of statistics.
	 */
	IOSimpleReporter * fReporter;
	uint64_t        fReportLate, fReportLost;
	uint64_t        fStatWaiting;           /* how long frames waited for the GPU here */
	struct {
		uint32_t sid, drawn;
	}               fShown[SHOWN_SLOTS];    /* show(): the GPU submission each surface was last shown after */
	unsigned        fShownNext;
	uint32_t        fStatStale, fStatStaleShown; /* swaps of a surface not drawn again since shown; still not after SWAP_NEW_MS */
	/* how the display is doing: frames and time spent drawing them here since fStatSince */
	uint32_t        fStatFrames;
	uint64_t        fStatSince, fStatDrawing;
	/* ... and how evenly: the time from each frame to the next, counted by the millisecond (the last count: longer) */
	uint64_t        fLastFrame;
	uint32_t        fFrameTimes[FRAME_TIMES + 1], fFramePauses, fFrameLongest;
	/* ... and second by second ("fps:" lines, fb_fps=1, the default): the frames shown in it, the time they moved
	 * (the frame-to-frame times under FRAME_PAUSE), the longest of those, how many were over 20 ms (a refresh
	 * missed at 60 a second) and over 34 (two missed) */
	uint64_t        fSecStart, fSecMoving;
	uint32_t        fSecFrames, fSecMovingFrames, fSecLongest, fSecLate, fSecLate2;
	/* flipping (gFlip): the buffers, the pipe's and the control path's registers, which buffer is on the panel and which
	 * is flushed and not yet taken; how many flips, how many of them flushed over one not yet taken */
	uint8_t *       fFlipVirt[FLIP_BUFFERS];
	uint64_t        fFlipPhys[FLIP_BUFFERS];
	size_t          fFlipBytes;
	unsigned        fFlipCount, fFront, fPending;
	volatile uint32_t * fPipeRegs;
	volatile uint32_t * fPipeRightRegs;
	volatile uint32_t * fCtlRegs;
	volatile uint32_t * fIntfRegs;
	uint32_t        fPipePhys, fPipeRightPhys, fCtlPhys, fIntfPhys, fIntfIndex;
	IOBufferMemoryDescriptor * fFlipMemory[FLIP_BUFFERS];
	uint32_t        fFlipBit, fFlipMask;
	bool            fDpu13;
	uint32_t        fStatFlips, fStatFlipsOver, fStatUnderruns, fFlipChecks, fStatFlushPending;
	/* scanout (gScanout): the window server's surface on the panel, or flushed and not yet taken (each held, and its
	 * shownReading up, so that no GPU work draws into it while the controller may fetch it); the pipe as the firmware left it,
	 * and whether it is set for a scaled surface now (of what size and stride) */
	MiniIOSurface * fFrontSurface;
	MiniIOSurface * fPendingSurface;
	uint64_t        fPendingAddr;
	uint32_t        fPipeSaved[13];
	uint32_t        fPipeRightSaved[13];
	bool            fPipeScaled, fScanoutOK;
	uint32_t        fScaledW, fScaledH, fScaledStride;
	struct dpu13_pipe_cfg fDpu13CfgL;
	struct dpu13_pipe_cfg fDpu13CfgR;
	uint32_t        fStatScanned, fStatFlushLate;
	/* boot-arg fb_diff=1: which pixels of the panel each frame changed (it costs: the panel's memory is slow to read) */
	bool            fDiff;
	uint64_t        fDiffPixels;
	uint32_t        fDiffLeft, fDiffTop, fDiffRight, fDiffBottom;
	/* the screen recording, if one was asked for */
	bool            fOver;                  /* fb_yuv: the layer drawn now goes over what is there, by its alpha */
	uint32_t *      fColumn;                /* drawLayer(): source column for every panel column */
	uint16_t *      fColumnWeight;          /* ... with fb_filter: how much of the column after it, of 256 */
	uint32_t *      fBlendRow;              /* ... and a row of the picture blended from two (fBlendRowSize pixels) */
	uint32_t        fBlendRowSize;
	uint32_t *      fOutRow;                /* ... and a cached panel row for aligned 64-bit writes to device memory */
	uint8_t *       fRecBase;
	IOBufferMemoryDescriptor * fRecMemory;  /* (whose bytes those are: kept for as long as the kernel runs, the loader reads them after) */
	uint64_t        fRecSize, fRecUsed;
	uint64_t        fFirstFrame, fRecFirst; /* when the first frame was shown, and the first recorded */
	bool            fRecDone;
	bool            fRecWrapped;            /* (rec_ring) the memory has been full once: frames go over the oldest */

	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	void publishModes(void);
	MiniIOSurface * defaultSurface(void);
	void present(const uint8_t * swap);
	void show(const uint8_t * swap, MiniIOSurface ** surfaces);
	void presenter(void);
	static void presenterMain(void * self, wait_result_t result);
	void reportFrameTimes(void);
	void drawLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst);
	bool drawYUV(MiniIOSurface * s, const int32_t * src, const int32_t * dst);
	void drawRows(const struct RowJob * job, int32_t y0, int32_t y1, uint32_t * blendRow, uint32_t * outRow);
	void drawShare(const struct RowJob * job, unsigned share, uint32_t * blendRow, uint32_t * outRow);
	static void helperMain(void * self, wait_result_t result);
	void copyBackBuffer(void);
	void redrawForLight(void);
	static void lightChanged(void);
	static void lightCall(thread_call_param_t self, thread_call_param_t unused);
	thread_call_t   fLightCall;             /* (backend soft) the copy shown again at a new light */
	/* the scaling shared out (fb_threads): fThreads drawers, the presenter and fThreads - 1 helpers */
	unsigned        fThreads;
	IOLock *        fHelperLock;
	const struct RowJob * fHelperJob;
	uint64_t        fHelperGeneration;
	unsigned        fHelpersBusy, fHelpersStarted;
	uint32_t *      fHelperBlend[7];
	uint32_t *      fHelperOut[7];
	/* the panel's readout this frame is written for (0: no model, write at once), and how far ahead */
	uint64_t        fScanTarget, fScanLastTarget;
	uint64_t        fScanLead;
	volatile uint32_t fScanLate;            /* bands of the frame written too late for their readout */
	uint32_t        fScanCleanFrames, fStatScanLate, fStatScanFrames;
	void scanCalibrate(void);
	void record(MiniIOSurface * s);
	void flipStart(void);
	unsigned flipBack(void);
	bool pipesLatched(uint64_t expectedAddr);
	bool pollFlipSettle(void);
	bool flipSettle(void);
	void flipShow(unsigned buffer);
	void flipShowSurface(MiniIOSurface * s, uint64_t address);
	void flushAddress(uint64_t address);
	void pipeWriteReg(volatile uint32_t * regs, uint32_t phys, uint32_t offset, uint32_t value, const char * name);
	bool pipeScaledOne(volatile uint32_t * regs, uint32_t phys, uint32_t srcX, uint32_t srcW, uint32_t srcH, uint32_t dstW,
	    uint32_t dstH, uint32_t stride);
	void pipeUnscaledOne(volatile uint32_t * regs, uint32_t phys, const uint32_t * saved);
	bool pipeScaledGeom(uint32_t w, uint32_t h, uint32_t stride);
	bool pipeScaled(MiniIOSurface * s);
	void pipeUnscaled(void);
	void pipeApplyDpu13Cfg(volatile uint32_t * regs, uint32_t phys, const struct dpu13_pipe_cfg * cfg, uint32_t stride);
	void benchStart(void);
	void benchQuiesceCleanup(void);
	bool benchStopped(void) const;
	static void benchMain(void * param, wait_result_t);
	/* local-only dpu13 bench capture state so flipQuiesce() always cleanly stops & disables MISR/CWB */
	volatile bool        fBenchStop;
	bool                 fBenchRunning;
	uint64_t             fBenchSurfPhys;
	uint64_t             fBenchSurfBytes;
	volatile bool        fBenchMisrArmed;
	volatile uint32_t *  fBenchLm0Regs;
	volatile uint32_t *  fBenchLm1Regs;
	volatile bool        fBenchCwbArmed;
	volatile uint32_t *  fBenchMdpTopRegs;
	volatile uint32_t *  fBenchCwbPageRegs;
	volatile uint32_t *  fBenchWb2Regs;
	struct dpu13_bench_cwb_saved fBenchCwbSaved;
	MiniIOSurface * scanoutOf(const uint8_t * swap, MiniIOSurface ** surfaces, uint64_t * address);
public:
	void flipQuiesce(void);
	virtual IOReturn configureReport(IOReportChannelList * channels, IOReportConfigureAction action, void * result,
	    void * destination) APPLE_KEXT_OVERRIDE;
	virtual IOReturn updateReport(IOReportChannelList * channels, IOReportUpdateAction action, void * result,
	    void * destination) APPLE_KEXT_OVERRIDE;
private:
	void startReporting(void);
};

OSDefineMetaClassAndStructors(IOMobileFramebuffer, IOService);

#define kReportSwapsShown       IOREPORT_MAKEID('S', 'w', 'a', 'p', 's', ' ', ' ', ' ')
#define kReportSwapsLate        IOREPORT_MAKEID('S', 'w', 'a', 'p', 'L', 'a', 't', 'e')
#define kReportSwapsLost        IOREPORT_MAKEID('S', 'w', 'a', 'p', 'L', 'o', 's', 't')

void
IOMobileFramebuffer::startReporting(void)
{
	fReporter = IOSimpleReporter::with(this, kIOReportCategoryField, kIOReportUnitEvents);
	if (fReporter == NULL) {
		return;
	}
	fReporter->addChannel(kReportSwapsShown, "Swaps shown");
	fReporter->addChannel(kReportSwapsLate, "Swaps late");
	fReporter->addChannel(kReportSwapsLost, "Swaps given up");
	if (IOReportLegend::addReporterLegend(this, fReporter, "Display", "Swaps") != kIOReturnSuccess) {
		OSSafeReleaseNULL(fReporter);
	}
}

IOReturn
IOMobileFramebuffer::configureReport(IOReportChannelList * channels, IOReportConfigureAction action, void * result,
    void * destination)
{
	IOReturn ret = IOService::configureReport(channels, action, result, destination);

	if (fReporter != NULL) {
		(void) fReporter->configureReport(channels, action, result, destination);
	}
	return ret;
}

IOReturn
IOMobileFramebuffer::updateReport(IOReportChannelList * channels, IOReportUpdateAction action, void * result,
    void * destination)
{
	IOReturn ret = IOService::updateReport(channels, action, result, destination);

	if (fReporter != NULL) {
		fReporter->setValue(kReportSwapsShown, (int64_t) fSwapsShown);
		fReporter->setValue(kReportSwapsLate, (int64_t) fReportLate);
		fReporter->setValue(kReportSwapsLost, (int64_t) fReportLost);
		(void) fReporter->updateReport(channels, action, result, destination);
	}
	return ret;
}

static IOMobileFramebuffer * gLightFramebuffer;      /* (backend soft) whom a new light is shown by */

static void
setNumber(OSDictionary * dict, const char * key, uint64_t value)
{
	OSNumber * n = OSNumber::withNumber(value, 32);

	if (n != NULL) {
		dict->setObject(key, n);
		n->release();
	}
}

/*
 * The modes of the display, the way CoreAnimation reads them (the properties TimingElements
 * and ColorElements; without a mode it draws nothing). One timing, the panel's size at
 * 60 Hz (boot-arg fb_hz=N: at N), with one colour mode, 8-bit RGB. The identifiers are what "the current mode"
 * (block 0x40) answers with.
 */
#define kFBTimingID     1
#define kFBColorID      1

void
IOMobileFramebuffer::publishModes(void)
{
	/*
	 * Darwin 26 takes the modes the way a real phone's display driver lays them out (an M1's AppleCLCD2,
	 * read with ioreg, is the model here): besides the attributes, each element carries its binary
	 * description (ElementData), and the timing says it is the preferred one. With only the attributes
	 * Darwin 16.5 was content; Darwin 26 found no preferred mode ("preferred mode (0 x 0)", current mode
	 * 16383 x 16383) and never drew. The porches are made up, the pixel clock follows from them.
	 */
	const uint32_t hz = refreshHz();
	IOLog("MiniIOMobileFramebuffer: publishing %ux%u @ %u Hz%s\n", fWidth, fHeight, hz,
	    gRefreshHz ? " (fb_hz)" : gPanel.ok ? " (panel scan)" : " (default)");
	const uint32_t hSync = 32, hBack = 42, hFront = 8, vSync = 8, vBack = 42, vFront = 32;
	const uint32_t hTotal = fWidth + hSync + hBack + hFront, vTotal = fHeight + vSync + vBack + vFront;
	const uint64_t pixelClock = (uint64_t) hTotal * vTotal * hz;
	const uint32_t lineRate = (uint32_t) (((pixelClock << 16) / hTotal) / 1000);     /* kHz, 16.16 */
	const uint32_t frameRate = hz << 16;                                            /* Hz, 16.16 */
	uint32_t timingData[20] = {
		0, hTotal, fWidth, hSync, hBack, hFront, lineRate, 1, 0,
		vTotal, fHeight, vSync, vBack, vFront, frameRate, 1, 0,
		(uint32_t) pixelClock, 13, 0,
	};
	uint8_t colorData[32] = { 8 };
	OSDictionary * timing = OSDictionary::withCapacity(24);
	OSDictionary * horizontal = OSDictionary::withCapacity(9);
	OSDictionary * vertical = OSDictionary::withCapacity(9);
	OSDictionary * color = OSDictionary::withCapacity(12);
	OSDictionary * refresh = OSDictionary::withCapacity(6);
	OSDictionary * attributes = OSDictionary::withCapacity(1);
	OSDictionary * product = OSDictionary::withCapacity(1);
	OSArray * timings = OSArray::withCapacity(1);
	OSArray * colors = OSArray::withCapacity(1);
	OSArray * none = OSArray::withCapacity(1);
	OSData * data;
	uint64_t frameTicks;

	if (timing == NULL || horizontal == NULL || vertical == NULL || color == NULL || refresh == NULL ||
	    attributes == NULL || product == NULL || timings == NULL || colors == NULL || none == NULL) {
		goto out;                       /* (what was made is let go again) */
	}
	colorData[12] = 16;                                     /* colorimetry */
	setNumber(color, "ID", kFBColorID);
	setNumber(color, "ElementType", 1);
	setNumber(color, "StandardType", 0);
	setNumber(color, "PixelEncoding", 0);                   /* RGB 4:4:4 */
	setNumber(color, "Depth", 8);
	setNumber(color, "Colorimetry", 16);
	setNumber(color, "EOTF", 0);
	setNumber(color, "DynamicRange", 0);
	setNumber(color, "SupportsDSC", 0);
	setNumber(color, "Score", 240999);
	color->setObject("IsVirtual", kOSBooleanFalse);
	if ((data = OSData::withBytes(colorData, sizeof(colorData))) != NULL) {
		color->setObject("ElementData", data);
		data->release();
	}
	colors->setObject(color);

	setNumber(horizontal, "Active", fWidth);
	setNumber(horizontal, "Total", hTotal);
	setNumber(horizontal, "SyncWidth", hSync);
	setNumber(horizontal, "BackPorch", hBack);
	setNumber(horizontal, "FrontPorch", hFront);
	setNumber(horizontal, "SyncPolarity", 1);
	setNumber(horizontal, "PixelRepetition", 0);
	setNumber(horizontal, "SyncRate", lineRate);
	setNumber(horizontal, "PreciseSyncRate", lineRate);
	setNumber(vertical, "Active", fHeight);
	setNumber(vertical, "Total", vTotal);
	setNumber(vertical, "SyncWidth", vSync);
	setNumber(vertical, "BackPorch", vBack);
	setNumber(vertical, "FrontPorch", vFront);
	setNumber(vertical, "SyncPolarity", 1);
	setNumber(vertical, "PixelRepetition", 0);
	setNumber(vertical, "SyncRate", frameRate);
	setNumber(vertical, "PreciseSyncRate", frameRate);
	setNumber(timing, "ID", kFBTimingID);
	setNumber(timing, "ElementType", 0);
	setNumber(timing, "StandardType", 0);
	setNumber(timing, "TimingType", 3);
	setNumber(timing, "ScanInformation", 0);
	setNumber(timing, "Score", 16346);
	setNumber(timing, "AspectRatio", 13);
	setNumber(timing, "PreciseAspectRatio", (uint64_t) fWidth * 65536 / fHeight);
	setNumber(timing, "ValidPixelEncodings", 1);
	setNumber(timing, "MinimumVariableRefreshRate", 0);
	setNumber(timing, "MaximumVariableRefreshRate", 0);
	timing->setObject("IsPreferred", kOSBooleanTrue);
	timing->setObject("IsVirtual", kOSBooleanFalse);
	timing->setObject("IsOverscanned", kOSBooleanFalse);
	timing->setObject("IsInterlaced", kOSBooleanFalse);
	timing->setObject("IsSplit", kOSBooleanFalse);
	timing->setObject("IsPromoted", kOSBooleanFalse);
	timing->setObject("HorizontalAttributes", horizontal);
	timing->setObject("VerticalAttributes", vertical);
	timing->setObject("ColorModes", colors);
	timing->setObject("DiscreteMediaRefreshRates", none);
	timing->setObject("UnsafeColorElementIDs", none);
	timing->setObject("DSCRequiredColorElementIDs", none);
	if ((data = OSData::withBytes(timingData, sizeof(timingData))) != NULL) {
		timing->setObject("ElementData", data);
		data->release();
	}
	timings->setObject(timing);

	setProperty("TimingElements", timings);
	setProperty("ColorElements", colors);
	setProperty("DPTimingModeId", kFBTimingID, 32);
	setProperty("DisplayWidth", fWidth, 32);
	setProperty("DisplayHeight", fHeight, 32);
	setProperty("PixelClock", pixelClock, 64);
	attributes->setObject("ProductAttributes", product);
	setProperty("DisplayAttributes", attributes);
	nanoseconds_to_absolutetime(NSEC_PER_SEC / hz, &frameTicks);
	setNumber(refresh, "displayMinRefreshInterval", (1ULL << 32) / hz);
	setNumber(refresh, "displayMaxRefreshInterval", (1ULL << 32) / hz);
	setNumber(refresh, "displayMinRefreshIntervalMachTime", frameTicks);
	setNumber(refresh, "displayMaxRefreshIntervalMachTime", frameTicks);
	setNumber(refresh, "displayRefreshStep", 0);
	setNumber(refresh, "displayRefreshStepMachTime", 0);
	setProperty("IOMFBDisplayRefresh", refresh);
out:
	OSSafeReleaseNULL(timings);
	OSSafeReleaseNULL(colors);
	OSSafeReleaseNULL(none);
	OSSafeReleaseNULL(timing);
	OSSafeReleaseNULL(horizontal);
	OSSafeReleaseNULL(vertical);
	OSSafeReleaseNULL(color);
	OSSafeReleaseNULL(refresh);
	OSSafeReleaseNULL(attributes);
	OSSafeReleaseNULL(product);
}

bool
IOMobileFramebuffer::start(IOService * provider)
{
	thread_t thread;

	if (!IOService::start(provider)) {
		return false;
	}
	if (vinfo.v_baseaddr == 0 || vinfo.v_width == 0 || vinfo.v_height == 0 || vinfo.v_depth != 32) {
		IOLog("MiniIOMobileFramebuffer: no usable boot framebuffer (%ux%u, depth %u)\n", vinfo.v_width, vinfo.v_height,
		    vinfo.v_depth);
		return false;
	}
	fLock = IOLockAlloc();
	fFlipLock = IOLockAlloc();
	fSwapLock = IOLockAlloc();
	bzero(fLayers, sizeof(fLayers));        /* no layer yet */
	if (kernel_thread_start(&IOMobileFramebuffer::presenterMain, this, &thread) != KERN_SUCCESS) {
		IOLog("MiniIOMobileFramebuffer: no thread to put frames on the panel with\n");
		return false;
	}
	thread_set_thread_name(thread, "frames to the panel");
	thread_deallocate(thread);
	fThreads = gThreads >= 1 && gThreads <= 8 ? gThreads : 1;
	if (gSmallCores && hakios_slow_cores() >= 2 && fThreads > hakios_slow_cores()) {
		fThreads = hakios_slow_cores();
	}
	fHelperLock = IOLockAlloc();
	for (unsigned i = 0; i + 1 < fThreads; i++) {
		if (kernel_thread_start(&IOMobileFramebuffer::helperMain, this, &thread) != KERN_SUCCESS) {
			fThreads = i + 1;
			break;
		}
		thread_set_thread_name(thread, "frames to the panel: a helper");
		thread_deallocate(thread);
	}
	fBase = (uint8_t *) vinfo.v_baseaddr;
	fPanelWidth = vinfo.v_width;
	fPanelHeight = vinfo.v_height;
	fRowBytes = vinfo.v_rowbytes;
	uint32_t width = kFBDefaultWidth, height = kFBDefaultHeight, ownScale = kFBDefaultScale;
	uint32_t dtWidth, dtHeight;
	{
		IORegistryEntry * chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
		OSData * size = chosen ? OSDynamicCast(OSData, chosen->getProperty("display-size")) : NULL;
		OSData * scale = chosen ? OSDynamicCast(OSData, chosen->getProperty("display-scale")) : NULL;

		if (size != NULL && size->getLength() == 2 * sizeof(uint32_t)) {
			const uint32_t * pixels = (const uint32_t *) size->getBytesNoCopy();
			width = pixels[0];
			height = pixels[1];
		}
		if (scale != NULL && scale->getLength() == sizeof(uint32_t) && *(const uint32_t *) scale->getBytesNoCopy() != 0) {
			ownScale = *(const uint32_t *) scale->getBytesNoCopy();
		}
		OSSafeReleaseNULL(chosen);
	}
	dtWidth = width;
	dtHeight = height;
	if (gFBWidth != kFBNotGiven) {
		width = gFBWidth;
	}
	if (gFBHeight != kFBNotGiven) {
		height = gFBHeight;
	}
	fWidth = width ? width : fPanelWidth;
	fHeight = height ? height : fPanelHeight;
	if (gFBScale != 0 && gFBScale != ownScale) {
		static const char * const places[][2] = { { "/chosen", "display-scale" }, { "/product", "artwork-scale-factor" } };
		uint32_t scale = gFBScale;

		fWidth = fWidth / ownScale * scale;
		fHeight = fHeight / ownScale * scale;
		/* what the loader's device tree says about the scale is where MobileGestalt has it from */
		for (unsigned i = 0; i < sizeof(places) / sizeof(places[0]); i++) {
			IORegistryEntry * node = IORegistryEntry::fromPath(places[i][0], gIODTPlane);

			if (node != NULL) {
				node->setProperty(places[i][1], &scale, sizeof(scale));
				node->release();
			}
		}
	}
	if (fWidth != dtWidth || fHeight != dtHeight) {
		/*
		 * Keep /chosen/display-size and /product/artwork-device-subtype consistent with fWidth/fHeight
		 * whenever fbscale= or fbwidth=/fbheight= overrides the loader DT: MobileGestalt reads both
		 * alongside artwork-scale-factor, and a stale 2688 subtype with scale=2 misconfigures
		 * lock-screen/system UI metrics.
		 */
		uint32_t displaySize[2] = { fWidth, fHeight };
		uint32_t subtype = fHeight;
		IORegistryEntry * chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
		IORegistryEntry * product = IORegistryEntry::fromPath("/product", gIODTPlane);

		if (chosen != NULL) {
			chosen->setProperty("display-size", displaySize, sizeof(displaySize));
			chosen->release();
		}
		if (product != NULL) {
			product->setProperty("artwork-device-subtype", &subtype, sizeof(subtype));
			product->release();
		}
		IOLog("MiniIOMobileFramebuffer: updated DT display-size=%ux%u artwork-device-subtype=%u (was %ux%u)\n",
		    fWidth, fHeight, subtype, dtWidth, dtHeight);
	}
	fColumn = IONewZero(uint32_t, fPanelWidth);
	fColumnWeight = IONewZero(uint16_t, fPanelWidth);
	fOutRow = IONew(uint32_t, fPanelWidth);
	for (unsigned i = 0; i + 1 < fThreads; i++) {
		fHelperOut[i] = IONew(uint32_t, fPanelWidth);
	}
	fDiff = gDiff != 0;
	fDiffLeft = fDiffTop = ~0u;
	IOLog("MiniIOMobileFramebuffer: display %ux%u on a panel of %ux%u (%u bytes per row)\n", fWidth, fHeight,
	    fPanelWidth, fPanelHeight, fRowBytes);
	flipStart();
	if (fFlipCount != 0) {
		gFlipping = this;
	}
	/* (the frame: rows of 4 bytes a pixel, padded to 64 bytes as IOSurface pads them, and a little to spare) */
	fScanLead = usToAbs(gScanLeadUs >= 1000 && gScanLeadUs <= 8000 ? gScanLeadUs : 2000);
	if (gScan) {
		scanCalibrate();
	}
	if (gDoubleBuffer || hakios_backlight_soft()) {
		vm_size_t backBufferSize = (vm_size_t) fPanelHeight * fRowBytes;
		IOBufferMemoryDescriptor * memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
		    kIODirectionInOut, backBufferSize, 64);
		if (memory != NULL) {
			fBackBufferDescriptor = memory;
			fBackBuffer = (uint8_t *) memory->getBytesNoCopy();
			bzero(fBackBuffer, backBufferSize);
			IOLog("MiniIOMobileFramebuffer: backbuffer allocated (%u KB) for double buffering\n",
			    (unsigned) (backBufferSize >> 10));
		} else {
			IOLog("MiniIOMobileFramebuffer: backbuffer allocation failed, using direct framebuffer\n");
			fBackBuffer = NULL;
			fBackBufferDescriptor = NULL;
		}
	} else {
		fBackBuffer = NULL;
		fBackBufferDescriptor = NULL;
	}
	if (fBackBuffer != NULL && hakios_backlight_soft()) {
		fLightCall = thread_call_allocate(&IOMobileFramebuffer::lightCall, this);
		gLightFramebuffer = this;
		hakios_backlight_set_redraw(&IOMobileFramebuffer::lightChanged);
		IOLog("MiniIOMobileFramebuffer: the panel's light is made here (hw.backlight, backend soft)\n");
	}

	if (gRecSeconds != 0) {
		/* one piece of physical memory: the loader will send it over USB as it lies */
		IOBufferMemoryDescriptor * memory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
		    kIODirectionInOut | kIOMemoryPhysicallyContiguous, (mach_vm_size_t) gRecMegabytes << 20, ~0ULL);

		if (memory != NULL) {
			struct rec_header * header = (struct rec_header *) memory->getBytesNoCopy();

			fRecMemory = memory;
			fRecBase = (uint8_t *) header;
			fRecSize = (uint64_t) gRecMegabytes << 20;
			fRecUsed = sizeof(*header);
			bzero(header, sizeof(*header));
			memcpy(header->magic, "RWREC003", 8);
			header->width = fWidth / REC_STEP;
			header->height = fHeight / REC_STEP;
			loader_recording[0] = memory->getPhysicalSegment(0, NULL);
			loader_recording[1] = fRecUsed;
			loader_recording[2] = (uint64_t) (uintptr_t) fRecBase;
			IOLog("MiniIOMobileFramebuffer: recording %u s of the screen at %ux%u from second %u, into %u MB at %#llx%s\n",
			    gRecSeconds, header->width, header->height, gRecStart, gRecMegabytes, loader_recording[0],
			    gRecRing ? ", the last of it kept (rec_ring)" : "");
		} else {
			IOLog("MiniIOMobileFramebuffer: no memory for a recording of %u MB\n", gRecMegabytes);
		}
	}

	setProperty(kIOUserClientClassKey, "IOMobileFramebufferUserClient");
	/* for who draws with the GPU (userland/src/eagl.c): a frame need not be waited for before it is handed over */
	setProperty("HakiosWaitsForGPU", kOSBooleanTrue);
	publishModes();
	setName("disp0");
	startReporting();
	registerService();
	benchStart();
	return true;
}

/* Keep a small copy of the frame that is about to be shown (the surface is the whole screen). */

/* physical memory outside the kernel's (registers, the firmware's reservation) mapped for good, its address or NULL */
static void *
mapPhysical(uint64_t phys, uint64_t length, IOOptionBits cache)
{
	IOMemoryDescriptor * md = IOMemoryDescriptor::withAddressRange(phys, length, kIODirectionInOut | kIOMemoryMapperNone, NULL);
	IOMemoryMap * map = md != NULL ? md->createMappingInTask(kernel_task, 0, kIOMapAnywhere | cache) : NULL;

	OSSafeReleaseNULL(md);
	return map != NULL ? (void *) map->getVirtualAddress() : NULL;     /* (the map is kept: never released) */
}

/*
 * Flipping's buffers and registers (gFlip), once the panel's geometry is known. Off -- frames written into the one buffer
 * as before -- unless the board names the pipe, the control path and the reservation, and the pipe is seen fetching the
 * firmware's framebuffer (so that what is written there is what this driver takes it for).
 */
void
IOMobileFramebuffer::flipStart(void)
{
	const struct hakios_board * board = hakios_board();
	size_t frame;
	unsigned count;

	fFront = 0;
	fPending = FLIP_NONE;
	fPendingAddr = 0;
	if (!gFlip || board == NULL || board->display.scanout_pipe == 0 || board->display.ctl0 == 0 || board->display.flip_region == 0 ||
	    vinfo.v_physaddr == 0) {
		return;
	}
	/* the display block's registers have a clock only once it is turned on (the firmware takes it away: a read of the
	 * pipe without it was an SError, 205615-run.log): the panel scan's own start turns it on, as display_probe does */
	if (!hakios_display_scan_start()) {
		IOLog("MiniIOMobileFramebuffer: flipping: the display block's registers have no clock: off\n");
		return;
	}
	frame = ((size_t) fPanelHeight * fRowBytes + 0xfffff) & ~(size_t) 0xfffff;
	count = (unsigned) (board->display.flip_region / frame);
	count = count > FLIP_BUFFERS ? FLIP_BUFFERS : count;
	if (count < 2) {
		IOLog("MiniIOMobileFramebuffer: flipping: the reservation of %#x bytes holds %u frames of %zu: off\n", board->display.flip_region,
		    count, frame);
		return;
	}
	fDpu13 = board->display.dpu_version >= 13;
	const uint64_t pipeMapLen = fDpu13 ? 0x3000 : 0x1000;
	const uint32_t src0Off = fDpu13 ? SSPP13_SRC0_ADDR : SSPP_SRC0_ADDR;

	fPipeRegs = (volatile uint32_t *) mapPhysical(board->display.scanout_pipe, pipeMapLen, kIOMapInhibitCache);
	fPipeRightRegs = board->display.scanout_pipe_right != 0 ?
	    (volatile uint32_t *) mapPhysical(board->display.scanout_pipe_right, pipeMapLen, kIOMapInhibitCache) : NULL;
	fCtlRegs = (volatile uint32_t *) mapPhysical(board->display.ctl0, 0x1000, kIOMapInhibitCache);
	fPipePhys = board->display.scanout_pipe;
	fPipeRightPhys = board->display.scanout_pipe_right;
	fCtlPhys = board->display.ctl0;
	fIntfPhys = board->display.intf;
	/* (the interface's number in CTL_INTF_FLUSH: DPU 13 interfaces 0x1000 apart from 0x18e000, DPU 7 from 0x34000) */
	if ((board->display.intf & 0x1ff000u) >= 0x18e000u && (board->display.intf & 0x1ff000u) < 0x19e000u) {
		fIntfIndex = ((board->display.intf & 0x1ff000u) - 0x18e000u) >> 12;
	} else {
		uint32_t off = board->display.intf & 0xfffffu;

		fIntfIndex = off >= 0x34000u && off < 0x44000u ? (off - 0x34000u) >> 12 : 1;
	}
	if (fPipeRegs == NULL || fCtlRegs == NULL || (board->display.scanout_pipe_right != 0 && fPipeRightRegs == NULL)) {
		IOLog("MiniIOMobileFramebuffer: flipping: the pipe's or the control path's registers not mapped: off\n");
		return;
	}
	{
		hakios_mmio_watch("the scanout pipe's SRC0_ADDR", fPipePhys + src0Off);
		const uint32_t fetched = fPipeRegs[src0Off / 4];
		hakios_mmio_watch(NULL, 0);

		if (fetched != (uint32_t) vinfo.v_physaddr) {
			IOLog("MiniIOMobileFramebuffer: flipping: the pipe at %#x fetches %#x, not the framebuffer at %#llx: off\n",
			    board->display.scanout_pipe, fetched, (unsigned long long) vinfo.v_physaddr);
			return;
		}
		if (fPipeRightRegs != NULL) {
			hakios_mmio_watch("the right scanout pipe's SRC0_ADDR", fPipeRightPhys + src0Off);
			const uint32_t fetchedRight = fPipeRightRegs[src0Off / 4];
			hakios_mmio_watch(NULL, 0);

			if (fetchedRight != (uint32_t) vinfo.v_physaddr) {
				IOLog("MiniIOMobileFramebuffer: flipping: the right pipe at %#x fetches %#x, not the framebuffer at %#llx: off\n",
				    board->display.scanout_pipe_right, fetchedRight, (unsigned long long) vinfo.v_physaddr);
				return;
			}
		}
	}
	if (board->display.scanout_flush_bit >= 32 ||
	    (fPipeRightRegs != NULL && board->display.scanout_flush_bit_right >= 32)) {
		IOLog("MiniIOMobileFramebuffer: flipping: invalid flush bit (%u, right %u): off\n",
		    board->display.scanout_flush_bit, board->display.scanout_flush_bit_right);
		return;
	}
	fIntfRegs = board->display.intf != 0 ? (volatile uint32_t *) mapPhysical(board->display.intf, 0x1000, kIOMapInhibitCache) : NULL;
	fFlipPhys[0] = vinfo.v_physaddr;
	fFlipVirt[0] = fBase;
	/* the pipe's registers scanout changes, as the firmware left them (the pipe's own, which answer while it fetches; of
	 * its scaler only the switch, the one register of it that answers while it is off). Read before reserving scanout
	 * slots so a firmware-active DPU 13 scaler skips MiniIOSurfaceSetScanout() and preserves scarce <4 GB memory for
	 * fallback flip buffers. */
	bool dpu13ScalerActive = false;
	if (fDpu13) {
		static const uint32_t at13[10] = { SSPP13_SRC_SIZE, SSPP13_SRC_XY, SSPP13_SRC_YSTRIDE0, SSPP13_SW_PIX_EXT_LR,
						   SSPP13_SW_PIX_EXT_TB, SSPP13_SW_PIX_EXT_LR_ODX, SSPP13_SW_PIX_EXT_TB_ODX, QSEED13 + 0x04,
						   SSPP13_SRC_OP_MODE, SSPP13_SRC_IMG_SIZE };

		for (unsigned i = 0; i < 10; i++) {
			hakios_mmio_watch("the scanout pipe (saved)", fPipePhys + at13[i]);
			fPipeSaved[i] = fPipeRegs[at13[i] / 4];
			if (fPipeRightRegs != NULL) {
				hakios_mmio_watch("the right scanout pipe (saved)", fPipeRightPhys + at13[i]);
				fPipeRightSaved[i] = fPipeRightRegs[at13[i] / 4];
			}
			hakios_mmio_watch(NULL, 0);
		}
		IOLog("MiniIOMobileFramebuffer: flipping: DPU 13 pipe0 as firmware left it: size %#x xy %#x stride %u, pe %#x %#x %#x %#x, "
		    "scaler %#x op %#x img %#x\n",
		    fPipeSaved[0], fPipeSaved[1], fPipeSaved[2], fPipeSaved[3], fPipeSaved[4], fPipeSaved[5], fPipeSaved[6], fPipeSaved[7],
		    fPipeSaved[8], fPipeSaved[9]);
		if (fPipeRightRegs != NULL) {
			IOLog("MiniIOMobileFramebuffer: flipping: DPU 13 pipe1 as firmware left it: size %#x xy %#x stride %u, pe %#x %#x %#x %#x, "
			    "scaler %#x op %#x img %#x\n",
			    fPipeRightSaved[0], fPipeRightSaved[1], fPipeRightSaved[2], fPipeRightSaved[3], fPipeRightSaved[4],
			    fPipeRightSaved[5], fPipeRightSaved[6], fPipeRightSaved[7], fPipeRightSaved[8], fPipeRightSaved[9]);
		}
		if ((fPipeSaved[7] & 1u) != 0 || (fPipeRightRegs != NULL && (fPipeRightSaved[7] & 1u) != 0)) {
			dpu13ScalerActive = true;
			IOLog("MiniIOMobileFramebuffer: flipping: DPU 13 firmware left scaler active (%#x / %#x): direct scanout disabled\n",
			    fPipeSaved[7], fPipeRightRegs != NULL ? fPipeRightSaved[7] : 0u);
		}
	} else {
		static const uint32_t at[13] = { SSPP_SRC_SIZE, SSPP_SRC_XY, SSPP_SRC_YSTRIDE0, 0x100, 0x104, 0x108, 0x110, 0x114, 0x118,
						 0x120, 0x124, 0x128, QSEED_OP_MODE };

		for (unsigned i = 0; i < 13; i++) {
			hakios_mmio_watch("the scanout pipe (saved)", fPipePhys + at[i]);
			fPipeSaved[i] = fPipeRegs[at[i] / 4];
			if (fPipeRightRegs != NULL) {
				hakios_mmio_watch("the right scanout pipe (saved)", fPipeRightPhys + at[i]);
				fPipeRightSaved[i] = fPipeRightRegs[at[i] / 4];
			}
			hakios_mmio_watch(NULL, 0);
		}
		IOLog("MiniIOMobileFramebuffer: flipping: the pipe as the firmware left it: size %#x xy %#x stride %u, pixel extension %#x %#x "
		    "%#x, scaler %#x\n", fPipeSaved[0], fPipeSaved[1], fPipeSaved[2], fPipeSaved[3], fPipeSaved[4], fPipeSaved[5], fPipeSaved[12]);
	}
	/*
	 * The window server's frames first (scanout): the kernel's memory below 4 GB in one piece is some 25 MB by now, at the top
	 * of it -- the two buffers below took 21 MB of it, and then no piece of 5.8 MB was left for a frame of the window server's
	 * (scan3's run). Those frames are shown as they are; the buffers are for the frames drawn here, and with none of them a
	 * frame drawn here goes into the firmware's buffer: while one of the window server's is on the panel, at once, or else
	 * behind the panel's readout, as before flipping.
	 */
	unsigned scanSlots = gScanout && !dpu13ScalerActive ? MiniIOSurfaceSetScanout(fWidth, fHeight) : 0;
	/*
	 * (The rest of the firmware's reservation is not this kernel's: the first write into its second frame was an SError,
	 * 205354-run.log -- the hypervisor maps the framebuffer alone. The other buffers are this kernel's memory, in one piece
	 * each and below 4 GB, for the pipe's 32-bit address; whether the display controller may fetch from it is seen at the
	 * first flips: an underrun at the interface, and flipping is undone, the firmware's buffer shown again.)
	 */
	for (unsigned i = 1; i < count; i++) {
		fFlipMemory[i] = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
		    kIODirectionInOut | kIOMemoryPhysicallyContiguous | kIOMapWriteCombineCache, frame, 0x00000000fffff000ULL);
		fFlipPhys[i] = fFlipMemory[i] != NULL ? fFlipMemory[i]->getPhysicalSegment(0, NULL, kIOMemoryMapperNone) : 0;
		fFlipVirt[i] = fFlipMemory[i] != NULL ? (uint8_t *) fFlipMemory[i]->getBytesNoCopy() : NULL;
		if (fFlipVirt[i] == NULL || fFlipPhys[i] == 0 || fFlipPhys[i] + frame > 0x100000000ULL) {
			OSSafeReleaseNULL(fFlipMemory[i]);
			fFlipVirt[i] = NULL;
			fFlipPhys[i] = 0;
			uint64_t phys = hakios_lowdma_alloc(frame, 0x100000);
			if (phys != 0 && phys + frame <= 0x100000000ULL) {
				fFlipPhys[i] = phys;
				fFlipVirt[i] = (uint8_t *) mapPhysical(phys, frame, kIOMapWriteCombineCache);
			}
		}
		if (fFlipVirt[i] == NULL || fFlipPhys[i] == 0 || fFlipPhys[i] + frame > 0x100000000ULL) {
			IOLog("MiniIOMobileFramebuffer: flipping: no %zu KB in one piece below 4 GB for buffer %u (%#llx)%s\n", frame >> 10, i,
			    (unsigned long long) fFlipPhys[i], scanSlots != 0 ? ": the window server's frames shown as they are, and the firmware's "
			    "buffer" : ": off");
			OSSafeReleaseNULL(fFlipMemory[i]);
			fFlipVirt[i] = NULL;
			fFlipPhys[i] = 0;
			if (scanSlots == 0) {
				return;
			}
			count = i;
			break;
		}
		/* (what the panel shows now, in every buffer: what a frame does not cover stays the same whichever is shown;
		 * aligned 8-byte loads and stores alone, as the panel's memory under the hypervisor wants them) */
		for (uint32_t y = 0; y < fPanelHeight; y++) {
			const volatile uint64_t * from = (const volatile uint64_t *) (fBase + (size_t) y * fRowBytes);
			volatile uint64_t * to = (volatile uint64_t *) (fFlipVirt[i] + (size_t) y * fRowBytes);

			for (uint32_t x = 0; x < fPanelWidth / 2; x++) {
				to[x] = from[x];
			}
		}
	}
	fFlipBytes = frame;
	fFlipBit = board->display.scanout_flush_bit;
	fFlipMask = (1u << fFlipBit) | (fPipeRightRegs != NULL ? (1u << board->display.scanout_flush_bit_right) : 0u);
	fFlipCount = count;
	fFront = 0;
	fPending = FLIP_NONE;
	fPendingAddr = 0;
	fScanoutOK = scanSlots != 0 && !dpu13ScalerActive;
	IOLog("MiniIOMobileFramebuffer: flipping: %u frames of %zu KB at %#llx %#llx %#llx, shown through pipe %#x%s%#x (flush mask %#x in ctl0 %#x, intf %u)\n",
	    count, frame >> 10, (unsigned long long) fFlipPhys[0], (unsigned long long) fFlipPhys[1],
	    (unsigned long long) (count > 2 ? fFlipPhys[2] : 0), board->display.scanout_pipe,
	    fPipeRightRegs != NULL ? "+" : " ", fPipeRightPhys, fFlipMask, board->display.ctl0, fIntfIndex);
	if (fIntfRegs != NULL) {
		IOLog("MiniIOMobileFramebuffer: flipping: the interface's interrupt status %#x before the first flip\n", fIntfRegs[INTF_INTR_STATUS / 4]);
		fIntfRegs[INTF_INTR_CLEAR / 4] = 1;
	}
}

/* a register of a scanout pipe written, watched for a bus that does not answer (board/adreno.c) */
void
IOMobileFramebuffer::pipeWriteReg(volatile uint32_t * regs, uint32_t phys, uint32_t offset, uint32_t value, const char * name)
{
	hakios_mmio_watch(name, phys + offset);
	regs[offset / 4] = value;
	hakios_mmio_watch(NULL, 0);
}

void
IOMobileFramebuffer::pipeApplyDpu13Cfg(volatile uint32_t * regs, uint32_t phys, const struct dpu13_pipe_cfg * cfg, uint32_t stride)
{
	if (!cfg->bypass) {
		pipeWriteReg(regs, phys, QSEED13 + 0x90, cfg->qseed_phase_init_x, "qseed phase init y h");
		pipeWriteReg(regs, phys, QSEED13 + 0x94, cfg->qseed_phase_init_y, "qseed phase init y v");
		pipeWriteReg(regs, phys, QSEED13 + 0x98, cfg->qseed_phase_init_x, "qseed phase init uv h");
		pipeWriteReg(regs, phys, QSEED13 + 0x9c, cfg->qseed_phase_init_y, "qseed phase init uv v");
		pipeWriteReg(regs, phys, QSEED13 + 0x10, cfg->qseed_step_x, "qseed phase step y h");
		pipeWriteReg(regs, phys, QSEED13 + 0x14, cfg->qseed_step_y, "qseed phase step y v");
		pipeWriteReg(regs, phys, QSEED13 + 0x18, cfg->qseed_step_x, "qseed phase step uv h");
		pipeWriteReg(regs, phys, QSEED13 + 0x1c, cfg->qseed_step_y, "qseed phase step uv v");
		pipeWriteReg(regs, phys, QSEED13 + 0x20, cfg->qseed_preload, "qseed preload");
		pipeWriteReg(regs, phys, QSEED13 + 0x40, cfg->qseed_src_size, "qseed source size");
		pipeWriteReg(regs, phys, QSEED13 + 0x44, cfg->qseed_src_size, "qseed source size uv");
		pipeWriteReg(regs, phys, QSEED13 + 0x48, cfg->qseed_dst_size, "qseed destination size");
	}
	pipeWriteReg(regs, phys, SSPP13_SRC_OP_MODE, cfg->src_op_mode, "source op mode");
	pipeWriteReg(regs, phys, SSPP13_SRC_IMG_SIZE, cfg->src_img_size, "source img size");
	pipeWriteReg(regs, phys, SSPP13_SW_PIX_EXT_LR, cfg->sw_pix_ext_lr, "pixel extension lr");
	pipeWriteReg(regs, phys, SSPP13_SW_PIX_EXT_TB, cfg->sw_pix_ext_tb, "pixel extension tb");
	pipeWriteReg(regs, phys, SSPP13_SW_PIX_EXT_LR_ODX, cfg->sw_pix_ext_lr, "pixel extension lr odx");
	pipeWriteReg(regs, phys, SSPP13_SW_PIX_EXT_TB_ODX, cfg->sw_pix_ext_tb, "pixel extension tb odx");
	pipeWriteReg(regs, phys, SSPP13_SRC_SIZE, cfg->src_size, "source size");
	pipeWriteReg(regs, phys, SSPP13_SRC_XY, cfg->src_xy, "source xy");
	pipeWriteReg(regs, phys, SSPP13_SRC_YSTRIDE0, stride, "source stride");
	pipeWriteReg(regs, phys, QSEED13 + 0x04, cfg->qseed_op_mode, "qseed op mode");
}

bool
IOMobileFramebuffer::benchStopped(void) const
{
	return __atomic_load_n(&fFlipQuiescing, __ATOMIC_ACQUIRE) ||
	       __atomic_load_n(&fBenchStop, __ATOMIC_ACQUIRE);
}

void
IOMobileFramebuffer::benchStart(void)
{
	struct dpu13_bench_overrides ov;
	thread_t th;

	dpu13_bench_parse_args(&ov);
	if (ov.mode == 0 || !fDpu13 || fFlipCount == 0 || fPipeRegs == NULL || fCtlRegs == NULL) {
		return;
	}
	if (__atomic_load_n(&fBenchRunning, __ATOMIC_ACQUIRE) || benchStopped()) {
		return;
	}
	__atomic_store_n(&fBenchStop, false, __ATOMIC_RELEASE);
	__atomic_store_n(&fBenchRunning, true, __ATOMIC_RELEASE);
	if (kernel_thread_start(&IOMobileFramebuffer::benchMain, this, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "dpu13-bench");
		thread_deallocate(th);
	} else {
		__atomic_store_n(&fBenchRunning, false, __ATOMIC_RELEASE);
	}
}

struct BenchMmioMap {
	IOMemoryDescriptor * md;
	IOMemoryMap *        map;
	volatile uint32_t *  regs;

	bool open(uint32_t phys, uint32_t len)
	{
		md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress) phys, len, kIODirectionInOut);
		map = md != NULL ? md->map(kIOMapInhibitCache) : NULL;
		regs = map != NULL ? (volatile uint32_t *) map->getVirtualAddress() : NULL;
		if (regs == NULL) {
			close();
			return false;
		}
		return true;
	}

	void close(void)
	{
		regs = NULL;
		OSSafeReleaseNULL(map);
		OSSafeReleaseNULL(md);
	}
};

struct BenchSurfaceMap {
	IOMemoryDescriptor * md;
	IOMemoryMap *        map;
	uint8_t *            virt;

	bool open(uint64_t phys, uint64_t bytes)
	{
		md = IOMemoryDescriptor::withAddressRange(phys, bytes, kIODirectionInOut | kIOMemoryMapperNone, NULL);
		map = md != NULL ? md->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache) : NULL;
		virt = map != NULL ? (uint8_t *) map->getVirtualAddress() : NULL;
		if (virt == NULL) {
			close();
			return false;
		}
		return true;
	}

	void close(void)
	{
		virt = NULL;
		OSSafeReleaseNULL(map);
		OSSafeReleaseNULL(md);
	}
};

struct BenchRunGuard {
	bool * running;
	BenchSurfaceMap * surf;
	~BenchRunGuard()
	{
		if (surf != NULL) {
			surf->close();
		}
		if (running != NULL) {
			__atomic_store_n(running, false, __ATOMIC_RELEASE);
		}
	}
};

void
IOMobileFramebuffer::benchQuiesceCleanup(void)
{
	if (fBenchMisrArmed) {
		dpu13_bench_misr_disable(fBenchLm0Regs, fBenchLm1Regs, fIntfRegs, fIntfPhys);
		fBenchMisrArmed = false;
	}
	if (fBenchCwbArmed) {
		dpu13_bench_cwb_teardown(fCtlRegs, fCtlPhys, fFlipMask, fIntfIndex,
		    fBenchMdpTopRegs, fBenchCwbPageRegs, fBenchWb2Regs, &fBenchCwbSaved, true);
		fBenchCwbArmed = false;
	}
}

void
IOMobileFramebuffer::benchMain(void * param, wait_result_t)
{
	IOMobileFramebuffer * self = (IOMobileFramebuffer *) param;
	BenchSurfaceMap surfMap = {};
	BenchRunGuard runGuard = { &self->fBenchRunning, &surfMap };
	struct dpu13_bench_overrides ov;

	if (self->benchStopped()) {
		return;
	}
	dpu13_bench_parse_args(&ov);
	const uint32_t w = self->fWidth, h = self->fHeight;
	const uint32_t stride = (w * 4 + 63u) & ~63u;
	const uint64_t bytes = ((uint64_t) stride * h + 0xfffULL) & ~0xfffULL;

	/* Validate DPU 13 geometry BEFORE allocating lowdma memory or mapping kernel VA. */
	struct dpu13_pipe_cfg cfgL, cfgR;
	const bool dual = self->fPipeRightRegs != NULL;
	bool ok = dual
	    ? dpu13_calc_dual_pipe_cfg(w, h, self->fPanelWidth, self->fPanelHeight, self->fPipeSaved[8], self->fPipeRightSaved[8], &cfgL, &cfgR)
	    : dpu13_calc_pipe_cfg(w, h, 0, w, h, self->fPanelWidth, self->fPanelHeight, self->fPipeSaved[8], false, &cfgL);
	if (!ok) {
		IOLog("dpu13_bench: invalid geometry %ux%u -> %ux%u\n", w, h, self->fPanelWidth, self->fPanelHeight);
		return;
	}

	/* Reuse persistent lowdma surface owned by IOMobileFramebuffer across repeated runs. */
	uint64_t phys = self->fBenchSurfPhys;
	if (phys == 0 || self->fBenchSurfBytes < bytes) {
		phys = hakios_lowdma_alloc(bytes, PAGE_SIZE);
		if (phys != 0) {
			self->fBenchSurfPhys = phys;
			self->fBenchSurfBytes = bytes;
		}
	}
	if (phys == 0 || !surfMap.open(phys, bytes)) {
		IOLog("dpu13_bench: failed to allocate/map %llu KB lowdma surface\n", (unsigned long long) (bytes >> 10));
		return;
	}
	uint8_t * virt = surfMap.virt;
	IOLog("dpu13_bench: mode=%u surface=%ux%u stride=%u panel=%ux%u phys=%#llx misr=%u cwb=%u\n",
	    ov.mode, w, h, stride, self->fPanelWidth, self->fPanelHeight, (unsigned long long) phys, ov.misr, ov.cwb);
	if (ov.has_srcw0) { cfgL.src_size = (h << 16) | (ov.srcw0 & 0xffffu); }
	if (ov.has_srcw1) { cfgR.src_size = (h << 16) | (ov.srcw1 & 0xffffu); }
	if (ov.has_srcx1) { cfgR.src_xy = ov.srcx1; }
	if (ov.has_pe0)   { cfgL.sw_pix_ext_lr = ov.pe0; }
	if (ov.has_pe1)   { cfgR.sw_pix_ext_lr = ov.pe1; }
	if (ov.has_petb)  { cfgL.sw_pix_ext_tb = ov.petb; cfgR.sw_pix_ext_tb = ov.petb; }
	if (ov.has_qsrc0) {
		int32_t sw = (int32_t) (cfgL.src_size & 0xffffu) + ov.qsrc0;
		if (sw > 0) cfgL.qseed_src_size = (h << 16) | (uint32_t) sw;
	}
	if (ov.has_qsrc1) {
		int32_t sw = (int32_t) (cfgR.src_size & 0xffffu) + ov.qsrc1;
		if (sw > 0) cfgR.qseed_src_size = (h << 16) | (uint32_t) sw;
	}
	if (ov.has_ph0)   { cfgL.qseed_phase_init_x = ov.ph0; }
	if (ov.has_ph1)   { cfgR.qseed_phase_init_x = ov.ph1; }
	if (ov.has_phv)   { cfgL.qseed_phase_init_y = ov.phv; cfgR.qseed_phase_init_y = ov.phv; }
	if (ov.has_pre)   { cfgL.qseed_preload = ov.pre; cfgR.qseed_preload = ov.pre; }
	if (ov.has_pre0)  { cfgL.qseed_preload = ov.pre0; }
	if (ov.has_pre1)  { cfgR.qseed_preload = ov.pre1; }
	if (ov.has_qop)   { cfgL.qseed_op_mode = ov.qop; cfgR.qseed_op_mode = ov.qop; cfgL.bypass = (ov.qop == 0); cfgR.bypass = (ov.qop == 0); }

	uint8_t * cpuDst = self->fFlipCount > 1 && self->fFlipVirt[1] != NULL ? self->fFlipVirt[1] : self->fFlipVirt[0];
	unsigned cpuBufIdx = (cpuDst == self->fFlipVirt[1]) ? 1u : 0u;

	auto clearFlipPendingForHw = [&]() {
		if (!self->benchStopped() && self->fFlipLock != NULL) {
			IOLockLock(self->fFlipLock);
		}
		self->fPending = FLIP_NONE;
		self->fPendingSurface = NULL;
		self->fPendingAddr = 0;
		self->fFront = 0;
		if (!self->benchStopped() && self->fFlipLock != NULL) {
			IOLockUnlock(self->fFlipLock);
		}
	};

	auto latchHwSurface = [&]() -> bool {
		self->pipeApplyDpu13Cfg(self->fPipeRegs, self->fPipePhys, &cfgL, stride);
		if (dual) {
			self->pipeApplyDpu13Cfg(self->fPipeRightRegs, self->fPipeRightPhys, &cfgR, stride);
		}
		self->fPipeScaled = true;
		self->fScaledW = w;
		self->fScaledH = h;
		self->fScaledStride = stride;
		self->flushAddress(phys);
		clearFlipPendingForHw();
		for (uint32_t i = 0; i < 500; i++) {
			if (self->pipesLatched(phys)) return true;
			delay_for_interval(100, NSEC_PER_USEC);
		}
		return false;
	};

	auto latchCpuSurface = [&]() -> bool {
		self->flipShow(cpuBufIdx);
		for (uint32_t i = 0; i < 500; i++) {
			if (self->pipesLatched(self->fFlipPhys[cpuBufIdx])) return true;
			delay_for_interval(100, NSEC_PER_USEC);
		}
		return false;
	};

	/* Map LM_0 / LM_1 temporarily if MISR self-check is requested (cleanly unmapped on exit) */
	BenchMmioMap lm0Map = {}, lm1Map = {};
	bool misrMapped = false;
	if (ov.misr > 0) {
		if (lm0Map.open(DPU13_LM0_PHYS, 0x1000) && (!dual || lm1Map.open(DPU13_LM1_PHYS, 0x1000))) {
			misrMapped = true;
			self->fBenchLm0Regs = lm0Map.regs;
			self->fBenchLm1Regs = lm1Map.regs;
			__builtin_arm_dmb(0xf);
		} else {
			IOLog("dpu13_bench: MISR failed to map LM0/LM1 MMIO\n");
			lm0Map.close();
			lm1Map.close();
		}
	}

	auto runMisrOnce = [&](struct dpu13_bench_misr_result * out) -> bool {
		if (!misrMapped || self->benchStopped()) {
			memset(out, 0, sizeof(*out));
			return false;
		}
		self->fBenchMisrArmed = true;
		__builtin_arm_dmb(0xf);
		bool mOk = dpu13_bench_misr_capture_once(lm0Map.regs, lm1Map.regs,
		    self->fIntfRegs, self->fIntfPhys, &self->fBenchStop, out);
		self->fBenchMisrArmed = false;
		__builtin_arm_dmb(0xf);
		return mOk;
	};

	auto closeMisrMaps = [&]() {
		self->fBenchMisrArmed = false;
		__builtin_arm_dmb(0xf);
		self->fBenchLm0Regs = NULL;
		self->fBenchLm1Regs = NULL;
		__builtin_arm_dmb(0xf);
		lm0Map.close();
		lm1Map.close();
		misrMapped = false;
	};

	/* Optional Layer 1 solid-white seam-starvation pre-test (dpu_misr=2):
	 * If QSEED3lite drops/darkens even 1 pixel at the seam or borders, solid_hw != solid_cpu immediately. */
	struct dpu13_bench_misr_result solidHwMisr = {}, solidCpuMisr = {};
	bool solidMatch = false;
	if (ov.misr >= 2 && ov.mode != 3 && misrMapped && !self->benchStopped()) {
		dpu13_bench_fill_solid(virt, w, h, stride, 0xffffffffu);
		__builtin_arm_dsb(0xf);
		(void) latchHwSurface();
		delay_for_interval(25, NSEC_PER_MSEC);
		bool shOk = runMisrOnce(&solidHwMisr);

		dpu13_bench_fill_solid(cpuDst, self->fPanelWidth, self->fPanelHeight, self->fRowBytes, 0xffffffffu);
		__builtin_arm_dsb(0xf);
		(void) latchCpuSurface();
		delay_for_interval(25, NSEC_PER_MSEC);
		bool scOk = runMisrOnce(&solidCpuMisr);

		solidMatch = shOk && scOk &&
		    solidHwMisr.lm0 == solidCpuMisr.lm0 &&
		    (!dual || solidHwMisr.lm1 == solidCpuMisr.lm1);
	}

	/* Draw CPU-scaled 1:1 reference into fFlipVirt[1] (if available) or fFlipVirt[0] for A/B toggle & clean quiesce */
	dpu13_bench_draw_chart(virt, w, h, stride, false);
	__builtin_arm_dsb(0xf);
	for (uint32_t py = 0; py < self->fPanelHeight; py++) {
		int64_t sy = ((2 * (int64_t) py + 1) * (int64_t) h - (int64_t) self->fPanelHeight) * 128 / (int64_t) self->fPanelHeight;
		if (sy < 0) sy = 0;
		if (sy > ((int64_t) h - 1) * 256) sy = ((int64_t) h - 1) * 256;
		uint32_t y0 = (uint32_t) (sy >> 8), wy = (uint32_t) (sy & 255);
		uint32_t y1 = y0 + 1 < h ? y0 + 1 : y0;
		const uint32_t * r0 = (const uint32_t *) (virt + (size_t) y0 * stride);
		const uint32_t * r1 = (const uint32_t *) (virt + (size_t) y1 * stride);
		uint32_t * dst = (uint32_t *) (cpuDst + (size_t) py * self->fRowBytes);

		for (uint32_t px = 0; px < self->fPanelWidth; px++) {
			int64_t sx = ((2 * (int64_t) px + 1) * (int64_t) w - (int64_t) self->fPanelWidth) * 128 / (int64_t) self->fPanelWidth;
			if (sx < 0) sx = 0;
			if (sx > ((int64_t) w - 1) * 256) sx = ((int64_t) w - 1) * 256;
			uint32_t x0 = (uint32_t) (sx >> 8), wx = (uint32_t) (sx & 255);
			uint32_t x1 = x0 + 1 < w ? x0 + 1 : x0;
			uint32_t c0 = dpu13_bench_lerp(r0[x0], r0[x1], wx);
			uint32_t c1 = dpu13_bench_lerp(r1[x0], r1[x1], wx);
			dst[px] = dpu13_bench_lerp(c0, c1, wy);
		}
	}
	__builtin_arm_dsb(0xf);

	/* Now draw HW-badged chart into the lowdma scanout surface */
	dpu13_bench_draw_chart(virt, w, h, stride, true);
	__builtin_arm_dsb(0xf);

	if (ov.mode == 3) {
		(void) latchCpuSurface();
		loader_screen_shown_frame(self->fFlipPhys[cpuBufIdx],
		    self->fPanelWidth, self->fPanelHeight, self->fRowBytes);
		IOLog("dpu13_bench: CPU 1:1 reference latched (buf %u)\n", cpuBufIdx);
		if (ov.misr >= 1 && misrMapped && !self->benchStopped()) {
			struct dpu13_bench_misr_result cpuMisr = {};
			delay_for_interval(25, NSEC_PER_MSEC);
			(void) runMisrOnce(&cpuMisr);
			IOLog("dpu13_bench: MISR hw=(0x00000000,0x00000000) cpu=(0x%08x,0x%08x) solid_match=0 intf1=(0x00000000,0x%08x)\n",
			    cpuMisr.lm0, cpuMisr.lm1, cpuMisr.intf1);
		}
		closeMisrMaps();
		dpu13_bench_dump_pipe("pipe0", self->fPipeRegs, self->fPipePhys);
		if (dual) dpu13_bench_dump_pipe("pipe1", self->fPipeRightRegs, self->fPipeRightPhys);
		IOLog("=== DPU13_BENCH_DONE mode=3 underruns=0 ===\n");
		return;
	}

	/* Program HW DPU 13 scanout & latch */
	if (self->fIntfRegs != NULL) {
		dpu13_bench_mmio_wr(self->fIntfRegs, self->fIntfPhys, INTF_INTR_CLEAR, 1u, "intf intr clear");
	}
	self->pipeApplyDpu13Cfg(self->fPipeRegs, self->fPipePhys, &cfgL, stride);
	if (dual) {
		self->pipeApplyDpu13Cfg(self->fPipeRightRegs, self->fPipeRightPhys, &cfgR, stride);
	}
	self->fPipeScaled = true;
	self->fScaledW = w;
	self->fScaledH = h;
	self->fScaledStride = stride;
	self->flushAddress(phys);
	clearFlipPendingForHw();
	loader_screen_shown_frame(phys, w, h, stride);

	uint32_t waited = 0;
	bool latched = false;
	for (; waited < 500; waited++) {
		if (self->pipesLatched(phys)) {
			latched = true;
			break;
		}
		delay_for_interval(100, NSEC_PER_USEC);
	}
	dpu13_bench_dump_pipe("pipe0", self->fPipeRegs, self->fPipePhys);
	if (dual) {
		dpu13_bench_dump_pipe("pipe1", self->fPipeRightRegs, self->fPipeRightPhys);
	}
	/* Observe ~30 refreshes (250 ms) for underruns */
	if (self->fIntfRegs != NULL) {
		dpu13_bench_mmio_wr(self->fIntfRegs, self->fIntfPhys, INTF_INTR_CLEAR, 1u, "intf intr clear");
	}
	delay_for_interval(250, NSEC_PER_MSEC);
	uint32_t intr = self->fIntfRegs != NULL
	    ? dpu13_bench_mmio_rd(self->fIntfRegs, self->fIntfPhys, INTF_INTR_STATUS, "intf intr status")
	    : 0u;
	uint32_t underrun = intr & 1u;

	/* Layer 1: LM0 + LM1 (+ INTF_1) MISR CRC self-check on active HW chart vs CPU 1:1 chart */
	if (ov.misr >= 1 && misrMapped && !self->benchStopped()) {
		struct dpu13_bench_misr_result hwMisr = {}, cpuMisr = {};
		(void) runMisrOnce(&hwMisr);

		(void) latchCpuSurface();
		delay_for_interval(25, NSEC_PER_MSEC);
		(void) runMisrOnce(&cpuMisr);

		/* Restore HW QSEED3lite chart cleanly before CWB capture or holding on screen */
		(void) latchHwSurface();
		loader_screen_shown_frame(phys, w, h, stride);
		delay_for_interval(25, NSEC_PER_MSEC);

		IOLog("dpu13_bench: MISR hw=(0x%08x,0x%08x) cpu=(0x%08x,0x%08x) solid_match=%u intf1=(0x%08x,0x%08x)\n",
		    hwMisr.lm0, hwMisr.lm1, cpuMisr.lm0, cpuMisr.lm1, solidMatch ? 1u : 0u, hwMisr.intf1, cpuMisr.intf1);
		if (ov.misr >= 2) {
			IOLog("dpu13_bench: MISR solid hw=(0x%08x,0x%08x) cpu=(0x%08x,0x%08x) match=%u\n",
			    solidHwMisr.lm0, solidHwMisr.lm1, solidCpuMisr.lm0, solidCpuMisr.lm1, solidMatch ? 1u : 0u);
		}
	}
	closeMisrMaps();

	/* Layer 2 (opt-in dpu_cwb=1): Concurrent Writeback CWB_0/1 -> MERGE_3D_4 -> WB_2 into fFlipVirt[2] */
	if (ov.cwb != 0 && !self->benchStopped()) {
		if (!dual || self->fFlipCount < 3 || self->fFlipVirt[2] == NULL || self->fFlipPhys[2] == 0) {
			IOLog("dpu13_bench: CWB skipped (dual=%u flipCount=%u buf2=%#llx)\n",
			    dual ? 1u : 0u, self->fFlipCount,
			    (unsigned long long) (self->fFlipCount >= 3 ? self->fFlipPhys[2] : 0ULL));
		} else {
			BenchMmioMap mdpTopMap = {}, cwbPageMap = {}, wb2Map = {};
			if (mdpTopMap.open(DPU13_MDP_TOP_PHYS, 0x1000) &&
			    cwbPageMap.open(DPU13_CWB_PAGE_PHYS, 0x1000) &&
			    wb2Map.open(DPU13_WB2_PHYS, 0x1000)) {
				self->fBenchMdpTopRegs  = mdpTopMap.regs;
				self->fBenchCwbPageRegs = cwbPageMap.regs;
				self->fBenchWb2Regs     = wb2Map.regs;
				memset(&self->fBenchCwbSaved, 0, sizeof(self->fBenchCwbSaved));
				__builtin_arm_dmb(0xf);

				struct dpu13_bench_cwb_result cwbRes = {};
				bool cwbOk = dpu13_bench_cwb_capture_once(
				    self->fCtlRegs, self->fCtlPhys, self->fFlipMask, self->fIntfIndex,
				    mdpTopMap.regs, cwbPageMap.regs, wb2Map.regs,
				    self->fFlipVirt[2], self->fFlipPhys[2],
				    self->fPanelWidth, self->fPanelHeight, self->fRowBytes,
				    &self->fBenchCwbSaved, &self->fBenchCwbArmed, &self->fBenchStop, &cwbRes);

				self->fBenchCwbArmed = false;
				__builtin_arm_dmb(0xf);
				self->fBenchMdpTopRegs  = NULL;
				self->fBenchCwbPageRegs = NULL;
				self->fBenchWb2Regs     = NULL;
				__builtin_arm_dmb(0xf);

				if (cwbOk && !self->benchStopped()) {
					loader_screen_shown_frame(self->fFlipPhys[2],
					    self->fPanelWidth, self->fPanelHeight, self->fRowBytes);
					IOLog("dpu13_bench: CWB exposed post-DPU %ux%u (stride %u) to oem screenshot\n",
					    self->fPanelWidth, self->fPanelHeight, self->fRowBytes);
				}
			} else {
				IOLog("dpu13_bench: CWB failed to map MDP_TOP/CWB/WB2 MMIO\n");
			}
			mdpTopMap.close();
			cwbPageMap.close();
			wb2Map.close();
		}
	}

	IOLog("=== DPU13_BENCH_DONE mode=%u latched=%u wait_100us=%u intr=%#x underruns=%u ===\n",
	    ov.mode, latched ? 1u : 0u, waited, intr, underrun);

	if (ov.mode == 2) {
		bool showHw = true;
		while (!self->benchStopped()) {
			for (int t = 0; t < 150 && !self->benchStopped(); t++) {
				delay_for_interval(20, NSEC_PER_MSEC);
			}
			if (self->benchStopped()) break;
			showHw = !showHw;
			if (showHw) {
				self->pipeApplyDpu13Cfg(self->fPipeRegs, self->fPipePhys, &cfgL, stride);
				if (dual) self->pipeApplyDpu13Cfg(self->fPipeRightRegs, self->fPipeRightPhys, &cfgR, stride);
				self->fPipeScaled = true;
				self->flushAddress(phys);
				clearFlipPendingForHw();
				loader_screen_shown_frame(phys, w, h, stride);
			} else {
				self->flipShow(cpuBufIdx);
			}
		}
	}
}

bool
IOMobileFramebuffer::pipeScaledOne(volatile uint32_t * regs, uint32_t phys, uint32_t srcX, uint32_t srcW, uint32_t srcH, uint32_t dstW,
    uint32_t dstH, uint32_t stride)
{
	if (srcW == 0 || srcH == 0 || dstW == 0 || dstH == 0) {
		return false;
	}
	const uint32_t stepX = (uint32_t) (((uint64_t) 1 << 21) * srcW / dstW);
	const uint32_t stepY = (uint32_t) (((uint64_t) 1 << 21) * srcH / dstH);
	/* enable, Y/RGB filter bilinear (3 << 16), blend (bit 31), not a DX format (bit 14), alpha on (bit 10) filtered bilinear (1 << 29) */
	const uint32_t op = 1u | 3u << 16 | 1u << 31 | 1u << 14 | 1u << 10 | 1u << 29;

	for (uint32_t i = 0; i < 4; i++) {
		pipeWriteReg(regs, phys, QSEED + 0x90 + 4 * i, 0, "qseed phase init");
	}
	pipeWriteReg(regs, phys, QSEED + 0x10, stepX, "qseed phase step y h");
	pipeWriteReg(regs, phys, QSEED + 0x14, stepY, "qseed phase step y v");
	pipeWriteReg(regs, phys, QSEED + 0x18, stepX, "qseed phase step uv h");
	pipeWriteReg(regs, phys, QSEED + 0x1c, stepY, "qseed phase step uv v");
	pipeWriteReg(regs, phys, QSEED + 0x20, 4u | 3u << 8 | 4u << 16 | 3u << 24, "qseed preload");
	pipeWriteReg(regs, phys, QSEED + 0x40, srcW | srcH << 16, "qseed source size");
	pipeWriteReg(regs, phys, QSEED + 0x44, srcW | srcH << 16, "qseed source size uv");
	pipeWriteReg(regs, phys, QSEED + 0x48, dstW | dstH << 16, "qseed destination size");
	for (uint32_t c = 0; c < 3; c++) {
		pipeWriteReg(regs, phys, SSPP_SW_PIX_EXT + 0x10 * c, 0, "pixel extension lr");
		pipeWriteReg(regs, phys, SSPP_SW_PIX_EXT + 0x10 * c + 4, 0, "pixel extension tb");
		pipeWriteReg(regs, phys, SSPP_SW_PIX_EXT + 0x10 * c + 8, srcH << 16 | srcW, "pixel extension request");
	}
	pipeWriteReg(regs, phys, SSPP_SRC_SIZE, srcH << 16 | srcW, "source size");
	pipeWriteReg(regs, phys, SSPP_SRC_XY, srcX, "source xy");
	pipeWriteReg(regs, phys, SSPP_SRC_YSTRIDE0, stride, "source stride");
	pipeWriteReg(regs, phys, QSEED + 0x04, op, "qseed op mode");
	return true;
}

void
IOMobileFramebuffer::pipeUnscaledOne(volatile uint32_t * regs, uint32_t phys, const uint32_t * saved)
{
	if (fDpu13) {
		pipeWriteReg(regs, phys, SSPP13_SRC_OP_MODE, saved[8], "source op mode");
		pipeWriteReg(regs, phys, SSPP13_SRC_IMG_SIZE, saved[9], "source img size");
		pipeWriteReg(regs, phys, SSPP13_SRC_SIZE, saved[0], "source size");
		pipeWriteReg(regs, phys, SSPP13_SRC_XY, saved[1], "source xy");
		pipeWriteReg(regs, phys, SSPP13_SRC_YSTRIDE0, saved[2], "source stride");
		pipeWriteReg(regs, phys, SSPP13_SW_PIX_EXT_LR, saved[3], "pixel extension lr");
		pipeWriteReg(regs, phys, SSPP13_SW_PIX_EXT_TB, saved[4], "pixel extension tb");
		pipeWriteReg(regs, phys, SSPP13_SW_PIX_EXT_LR_ODX, saved[5], "pixel extension lr odx");
		pipeWriteReg(regs, phys, SSPP13_SW_PIX_EXT_TB_ODX, saved[6], "pixel extension tb odx");
		pipeWriteReg(regs, phys, QSEED13 + 0x04, saved[7], "qseed op mode");
	} else {
		pipeWriteReg(regs, phys, SSPP_SRC_SIZE, saved[0], "source size");
		pipeWriteReg(regs, phys, SSPP_SRC_XY, saved[1], "source xy");
		pipeWriteReg(regs, phys, SSPP_SRC_YSTRIDE0, saved[2], "source stride");
		for (uint32_t i = 0; i < 9; i++) {
			pipeWriteReg(regs, phys, SSPP_SW_PIX_EXT + 0x10 * (i / 3) + 4 * (i % 3), saved[3 + i], "pixel extension");
		}
		pipeWriteReg(regs, phys, QSEED_OP_MODE, saved[12], "qseed op mode");
	}
}

/*
 * The pipe(s) set to fetch a WxH surface (stride STRIDE) and stretch it to the panel with QSEED3/QSEED3lite:
 * what Linux's dpu_plane writes for an RGB plane scaled up (_dpu_plane_setup_scaler3, dpu_hw_setup_scaler3) --
 * bilinear, the phase steps the source's size over the panel's in 21 fractional bits, the default preload, the pixel
 * extension asking for the whole source -- the scaler's switch last, as there. On dual-pipe displays (split LM0/LM1),
 * the left pipe stretches [0, w/2) -> [0, panelW/2) and the right pipe stretches [w/2, w) -> [panelW/2, panelW).
 * The registers are double-buffered: they take with the address at the flush's refresh.
 */
bool
IOMobileFramebuffer::pipeScaledGeom(uint32_t w, uint32_t h, uint32_t stride)
{
	if (fPipeScaled && w == fScaledW && h == fScaledH && stride == fScaledStride) {
		return true;
	}
	if (fDpu13) {
		struct dpu13_pipe_cfg cfgL = {}, cfgR = {};

		if (fPipeRightRegs != NULL) {
			if (!dpu13_calc_dual_pipe_cfg(w, h, fPanelWidth, fPanelHeight, fPipeSaved[8], fPipeRightSaved[8], &cfgL, &cfgR)) {
				return false;
			}
		} else {
			if (!dpu13_calc_pipe_cfg(w, h, 0, w, h, fPanelWidth, fPanelHeight, fPipeSaved[8], false, &cfgL)) {
				return false;
			}
		}
		/* Mark hardware dirty before the first MMIO write so flipQuiesce()/pipeUnscaled() always restores saved registers */
		fPipeScaled = true;
		fScaledW = 0;
		fScaledH = 0;
		fScaledStride = 0;
		fDpu13CfgL = cfgL;
		fDpu13CfgR = cfgR;
		pipeApplyDpu13Cfg(fPipeRegs, fPipePhys, &cfgL, stride);
		if (fPipeRightRegs != NULL) {
			pipeApplyDpu13Cfg(fPipeRightRegs, fPipeRightPhys, &cfgR, stride);
		}
		fScaledW = w;
		fScaledH = h;
		fScaledStride = stride;
		return true;
	}
	if (w == 0 || h == 0 || fPanelWidth == 0 || fPanelHeight == 0 ||
	    (fPipeRightRegs != NULL && (w < 2 || fPanelWidth < 2))) {
		return false;
	}
	/* Mark hardware dirty before the first MMIO write so flipQuiesce()/pipeUnscaled() always restores saved registers */
	fPipeScaled = true;
	fScaledW = 0;
	fScaledH = 0;
	fScaledStride = 0;
	if (fPipeRightRegs != NULL) {
		const uint32_t srcWL = w / 2, srcWR = w - srcWL;
		const uint32_t dstWL = fPanelWidth / 2, dstWR = fPanelWidth - dstWL;

		if (!pipeScaledOne(fPipeRegs, fPipePhys, 0, srcWL, h, dstWL, fPanelHeight, stride) ||
		    !pipeScaledOne(fPipeRightRegs, fPipeRightPhys, srcWL, srcWR, h, dstWR, fPanelHeight, stride)) {
			return false;
		}
	} else {
		if (!pipeScaledOne(fPipeRegs, fPipePhys, 0, w, h, fPanelWidth, fPanelHeight, stride)) {
			return false;
		}
	}
	fScaledW = w;
	fScaledH = h;
	fScaledStride = stride;
	return true;
}

bool
IOMobileFramebuffer::pipeScaled(MiniIOSurface * s)
{
	const uint32_t w = s->info.width, h = s->info.height, stride = s->info.bytesPerRow;
	const bool wasScaled = fPipeScaled;

	if (!pipeScaledGeom(w, h, stride)) {
		return false;
	}
	if (!wasScaled && fStatScanned == 0) {
		const uint32_t stepX = (uint32_t) (((uint64_t) 1 << 21) * w / fPanelWidth);
		const uint32_t stepY = (uint32_t) (((uint64_t) 1 << 21) * h / fPanelHeight);
		IOLog("MiniIOMobileFramebuffer: scanout: the window server's %ux%u surfaces (stride %u) stretched to the panel by the %s "
		    "scaler, phase steps %#x %#x\n", w, h, stride, fPipeRightRegs != NULL ? "dual-pipe" : "pipe's", stepX, stepY);
		if (fDpu13) {
			const struct dpu13_pipe_cfg & l = fDpu13CfgL;
			const struct dpu13_pipe_cfg & r = fDpu13CfgR;
			const bool dual = fPipeRightRegs != NULL;

			IOLog("MiniIOMobileFramebuffer: scanout: DPU 13 pipe0 op %#x img %#x pe_lr %#x qseed %#x src %#x pre %#x ph %#x/%#x | "
			    "pipe1 op %#x img %#x pe_lr %#x qseed %#x src %#x pre %#x ph %#x/%#x\n",
			    l.src_op_mode, l.src_img_size, l.sw_pix_ext_lr, l.qseed_op_mode, l.qseed_src_size, l.qseed_preload,
			    l.qseed_phase_init_x, l.qseed_phase_init_y,
			    dual ? r.src_op_mode : 0u, dual ? r.src_img_size : 0u, dual ? r.sw_pix_ext_lr : 0u,
			    dual ? r.qseed_op_mode : 0u, dual ? r.qseed_src_size : 0u, dual ? r.qseed_preload : 0u,
			    dual ? r.qseed_phase_init_x : 0u, dual ? r.qseed_phase_init_y : 0u);
		}
	}
	return true;
}

/* ...and back as the firmware left it, for a frame of this driver's own buffers: the panel's size, unscaled */
void
IOMobileFramebuffer::pipeUnscaled(void)
{
	if (!fPipeScaled) {
		return;
	}
	pipeUnscaledOne(fPipeRegs, fPipePhys, fPipeSaved);
	if (fPipeRightRegs != NULL) {
		pipeUnscaledOne(fPipeRightRegs, fPipeRightPhys, fPipeRightSaved);
	}
	fPipeScaled = false;
	fScaledW = 0;
	fScaledH = 0;
	fScaledStride = 0;
}

/*
 * The frame flushed last taken by the panel: waited for until the flush's bit clears (the hardware clears it as the new
 * address takes, at a refresh), then what was on the panel before it leaves it -- a surface of the window server's let
 * go (its shownReading down: the GPU may draw into it again). One flip is outstanding at most, so the next frame can go
 * into any buffer but the one on the panel. With the lock held.
 */
bool
IOMobileFramebuffer::pipesLatched(uint64_t expectedAddr)
{
	hakios_mmio_watch("ctl0 CTL_FLUSH (pipesLatched)", fCtlPhys + CTL_FLUSH);
	const bool flushed = (fCtlRegs[CTL_FLUSH / 4] & fFlipMask) == 0;
	hakios_mmio_watch(NULL, 0);
	if (!flushed) {
		return false;
	}
	if (fDpu13 && expectedAddr != 0) {
		const uint32_t want = (uint32_t) expectedAddr;

		hakios_mmio_watch("pipe CURRENT_SRC0_ADDR", fPipePhys + SSPP13_CURRENT_SRC0_ADDR);
		const uint32_t left = fPipeRegs[SSPP13_CURRENT_SRC0_ADDR / 4];
		hakios_mmio_watch(NULL, 0);
		if (left != want) {
			return false;
		}
		if (fPipeRightRegs != NULL) {
			hakios_mmio_watch("right pipe CURRENT_SRC0_ADDR", fPipeRightPhys + SSPP13_CURRENT_SRC0_ADDR);
			const uint32_t right = fPipeRightRegs[SSPP13_CURRENT_SRC0_ADDR / 4];
			hakios_mmio_watch(NULL, 0);
			if (right != want) {
				return false;
			}
		}
	}
	return true;
}

bool
IOMobileFramebuffer::pollFlipSettle(void)
{
	MiniIOSurface * drop = NULL;

	if (fFlipQuiescing || fFlipLock == NULL || !fGraphics || fFlipCount == 0 || fCtlRegs == NULL) {
		return false;
	}
	IOLockLock(fFlipLock);
	if (fPending != FLIP_NONE || fPendingSurface != NULL) {
		const bool taken = pipesLatched(fPendingAddr);
		if (taken) {
			if (fFrontSurface != NULL) {
				OSDecrementAtomic((volatile SInt32 *) &fFrontSurface->shownReading);
				drop = fFrontSurface;
			}
			fFront = fPending;
			fFrontSurface = fPendingSurface;
			fPending = FLIP_NONE;
			fPendingSurface = NULL;
			fPendingAddr = 0;
		}
	}
	IOLockUnlock(fFlipLock);
	if (drop != NULL) {
		MiniIOSurfaceDrop(drop);
		return true;
	}
	return false;
}

bool
IOMobileFramebuffer::flipSettle(void)
{
	bool pending = false;
	uint64_t pendingAddr = 0;

	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockLock(fFlipLock);
		pending = fPending != FLIP_NONE || fPendingSurface != NULL;
		pendingAddr = fPendingAddr;
		IOLockUnlock(fFlipLock);
	} else {
		pending = fPending != FLIP_NONE || fPendingSurface != NULL;
		pendingAddr = fPendingAddr;
	}
	if (pending) {
		bool taken = pipesLatched(pendingAddr);

		if (!taken && !fFlipQuiescing && gPanel.ok && gPanel.period != 0) {
			/*
			 * Single targeted sleep to just before the next scanout start instead of
			 * 10 kHz (100 us) busy-polling across the entire frame interval.
			 */
			const uint64_t now = mach_absolute_time();
			const uint64_t next = scanNextStart(now);
			const uint64_t margin = usToAbs(SCAN_MARGIN_US);

			if (next > now + margin) {
				uint64_t waitNs = 0;

				absolutetime_to_nanoseconds(next - now - margin, &waitNs);
				if (waitNs > 8000000ULL) {
					waitNs = 8000000ULL;
				}
				if (waitNs >= 200000ULL) {
					delay_for_interval((uint32_t) (waitNs / NSEC_PER_USEC), NSEC_PER_USEC);
				}
			}
		}
		for (uint32_t waited = 0; waited < 250 && !taken && !fFlipQuiescing; waited++) {          /* (25 ms: three refreshes) */
			taken = pipesLatched(pendingAddr);
			if (!taken && !fFlipQuiescing) {
				delay_for_interval(100, NSEC_PER_USEC);
			}
		}
		if (fFlipQuiescing) {
			return false;
		}
		if (!taken) {
			fStatFlushLate++;
			return false;
		}
		MiniIOSurface * drop = NULL;
		if (!fFlipQuiescing && fFlipLock != NULL) {
			IOLockLock(fFlipLock);
		}
		if (fPending != FLIP_NONE || fPendingSurface != NULL) {
			if (fFrontSurface != NULL) {
				OSDecrementAtomic((volatile SInt32 *) &fFrontSurface->shownReading);
				drop = fFrontSurface;
			}
			fFront = fPending;
			fFrontSurface = fPendingSurface;
			fPending = FLIP_NONE;
			fPendingSurface = NULL;
			fPendingAddr = 0;
		}
		if (!fFlipQuiescing && fFlipLock != NULL) {
			IOLockUnlock(fFlipLock);
		}
		if (drop != NULL) {
			MiniIOSurfaceDrop(drop);
		}
	}
	if (fFlipQuiescing) {
		return false;
	}
	/* the interface starved since the last look (its underrun): counted, and in the first frames after the first flips the
	 * sign that the controller cannot fetch this kernel's memory -- flipping undone */
	hakios_mmio_watch("intf INTR_STATUS (flipSettle)", fIntfPhys + INTF_INTR_STATUS);
	const uint32_t intr = fIntfRegs != NULL ? fIntfRegs[INTF_INTR_STATUS / 4] : 0;
	hakios_mmio_watch(NULL, 0);
	if (fIntfRegs != NULL && (intr & 1) != 0) {
		fIntfRegs[INTF_INTR_CLEAR / 4] = 1;
		fStatUnderruns++;
		if (fFlipChecks < 30) {
			IOLog("MiniIOMobileFramebuffer: flipping: AN UNDERRUN after %u flips (%s on the panel): undone, the firmware's buffer shown "
			    "again\n", fFlipChecks, fFrontSurface != NULL ? "the window server's surface" : "a buffer of this driver's");
			IOLockLock(fLock);
			pipeUnscaled();
			flushAddress(fFlipPhys[0]);
			IOLockUnlock(fLock);
			for (uint32_t w = 0; w < 250 && !fFlipQuiescing && !pipesLatched(fFlipPhys[0]); w++) {
				delay_for_interval(100, NSEC_PER_USEC);
			}
			MiniIOSurface * frontDrop = NULL;
			if (!fFlipQuiescing && fFlipLock != NULL) {
				IOLockLock(fFlipLock);
			}
			if (fFrontSurface != NULL) {
				OSDecrementAtomic((volatile SInt32 *) &fFrontSurface->shownReading);
				frontDrop = fFrontSurface;
				fFrontSurface = NULL;
			}
			fFront = 0;
			if (!fFlipQuiescing && fFlipLock != NULL) {
				IOLockUnlock(fFlipLock);
			}
			if (frontDrop != NULL) {
				MiniIOSurfaceDrop(frontDrop);
			}
			IOLockLock(fLock);
			fBase = fFlipVirt[0];
			fFlipCount = 0;
			IOLockUnlock(fLock);
			loader_screen_shown(0);
			return true;
		}
	}
	fFlipChecks++;
	return true;
}

/* The buffer the next frame is drawn into: not the one on the panel (flipSettle first). With the lock held. */
unsigned
IOMobileFramebuffer::flipBack(void)
{
	for (unsigned i = 1; i <= fFlipCount; i++) {
		const unsigned b = (fFront == FLIP_NONE ? 0 : fFront + i) % fFlipCount;

		if (b != fFront) {
			return b;
		}
	}
	return 0;
}

/* the new address into the pipe(s) and its flush: the pipe's bit(s) and the interface's (a video interface takes the flush at
 * its frame start: dpu_encoder_phys_vid flushes its interface with every frame, CTL_INTF_FLUSH first, then CTL_FLUSH) */
void
IOMobileFramebuffer::flushAddress(uint64_t address)
{
	const uint32_t src0 = fDpu13 ? SSPP13_SRC0_ADDR : SSPP_SRC0_ADDR;

	__builtin_arm_dsb(0xf); /* (the frame in memory before the pipe is told to fetch it) */
	hakios_mmio_watch("the scanout pipe's SRC0_ADDR", fPipePhys + src0);
	fPipeRegs[src0 / 4] = (uint32_t) address;
	if (fPipeRightRegs != NULL) {
		hakios_mmio_watch("the right scanout pipe's SRC0_ADDR", fPipeRightPhys + src0);
		fPipeRightRegs[src0 / 4] = (uint32_t) address;
	}
	hakios_mmio_watch("ctl0 CTL_INTF_FLUSH", fCtlPhys + CTL_INTF_FLUSH);
	fCtlRegs[CTL_INTF_FLUSH / 4] = 1u << fIntfIndex;
	hakios_mmio_watch("ctl0 CTL_FLUSH", fCtlPhys + CTL_FLUSH);
	if (fDpu13) {
		hakios_display_ctl_flush_or(&fCtlRegs[CTL_FLUSH / 4], fFlipMask | CTL_FLUSH_INTF);
	} else {
		fCtlRegs[CTL_FLUSH / 4] = fFlipMask | CTL_FLUSH_INTF;
	}
	__builtin_arm_dsb(0xf);
	hakios_mmio_watch(NULL, 0);
}

/* BUFFER, drawn, to the panel at the next refresh */
void
IOMobileFramebuffer::flipShow(unsigned buffer)
{
	pipeUnscaled();
	flushAddress(fFlipPhys[buffer]);
	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockLock(fFlipLock);
	}
	fPending = buffer;
	fPendingSurface = NULL;
	fPendingAddr = fFlipPhys[buffer];
	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockUnlock(fFlipLock);
	}
	fStatFlips++;
	loader_screen_shown(fFlipPhys[buffer]);
}

/* the window server's surface S itself (at ADDRESS) to the panel at the next refresh, stretched by the pipe: held, and its
 * shownReading up, until another frame has taken its place on the panel (flipSettle) */
void
IOMobileFramebuffer::flipShowSurface(MiniIOSurface * s, uint64_t address)
{
	MiniIOSurface * held = MiniIOSurfaceCopy(s->sid);

	if (held == NULL) {
		return;
	}
	OSIncrementAtomic((volatile SInt32 *) &held->shownReading);
	if (!pipeScaled(held)) {
		OSDecrementAtomic((volatile SInt32 *) &held->shownReading);
		MiniIOSurfaceDrop(held);
		return;
	}
	flushAddress(address);
	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockLock(fFlipLock);
	}
	fPending = FLIP_NONE;
	fPendingSurface = held;
	fPendingAddr = address;
	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockUnlock(fFlipLock);
	}
	fStatFlips++;
	fStatScanned++;
	/* (the loader's screenshot is of this surface then, at its own size: "oem screenshot") */
	loader_screen_shown_frame(address, s->info.width, s->info.height, s->info.bytesPerRow);
}

/*
 * Whether this swap's frame can be shown as it is: the one layer, at the bottom, a surface of the window server's made in
 * one piece for the controller (BGRA, its whole picture over the whole display), and nothing that reads the frame as
 * drawn here (a recording, fb_diff; a video's layer of two planes is one more layer). Its address, or NULL.
 */
MiniIOSurface *
IOMobileFramebuffer::scanoutOf(const uint8_t * swap, MiniIOSurface ** surfaces, uint64_t * address)
{
	MiniIOSurface * s = surfaces[0];
	int32_t src[4], dst[4];

	if (!fScanoutOK || fRecBase != NULL || fDiff || s == NULL || swapWord(swap, SWAP_SURFACE(0)) == 0) {
		return NULL;
	}
	for (unsigned layer = 1; layer < SWAP_LAYERS; layer++) {
		if (swapWord(swap, SWAP_SURFACE(layer)) != 0) {
			return NULL;
		}
	}
	if (s->info.pixelFormat != FOURCC('B', 'G', 'R', 'A') ||
	    s->info.bytesPerElement != 4 || s->info.planeCount != 0 ||
	    s->info.elementWidth != 1 || s->info.elementHeight != 1 || s->info.offset != 0) {
		return NULL;
	}
	if (s->info.width == 0 || s->info.height == 0 ||
	    s->info.bytesPerRow < (uint64_t) s->info.width * 4 || (s->info.bytesPerRow & 3u) != 0 ||
	    s->info.bytesPerRow > 0xffffu) {
		return NULL;
	}
	if (!s->holds((uint64_t) (s->info.height - 1) * s->info.bytesPerRow, (uint64_t) s->info.width * 4)) {
		return NULL;
	}
	memcpy(src, swap + SWAP_SOURCE(0), sizeof(src));
	memcpy(dst, swap + SWAP_DEST(0), sizeof(dst));
	if (!((src[2] <= 0 || src[3] <= 0) || (src[0] == 0 && src[1] == 0 && src[2] == (int32_t) s->info.width && src[3] == (int32_t) s->info.height)) ||
	    !((dst[2] <= 0 || dst[3] <= 0) || (dst[0] == 0 && dst[1] == 0 && dst[2] == (int32_t) fWidth && dst[3] == (int32_t) fHeight))) {
		return NULL;
	}
	if (fDpu13) {
		struct dpu13_pipe_cfg cfgL, cfgR;
		const bool ok = fPipeRightRegs != NULL
		    ? dpu13_calc_dual_pipe_cfg(s->info.width, s->info.height, fPanelWidth, fPanelHeight, fPipeSaved[8], fPipeRightSaved[8], &cfgL, &cfgR)
		    : dpu13_calc_pipe_cfg(s->info.width, s->info.height, 0, s->info.width, s->info.height, fPanelWidth, fPanelHeight, fPipeSaved[8], false, &cfgL);
		if (!ok) {
			return NULL;
		}
	} else if (fPanelWidth == 0 || fPanelHeight == 0 ||
	    (fPipeRightRegs != NULL && (s->info.width < 2 || fPanelWidth < 2))) {
		return NULL;
	}
	*address = MiniIOSurfaceScanoutAddress(s);
	return *address != 0 && (*address & 63) == 0 ? s : NULL;
}

/* Before the kernel gives the phone back to the loader: the frame on the panel put into the firmware's buffer, which is
 * shown again -- the loader and the UEFI draw into that one (loader_return.c) */
void
IOMobileFramebuffer::flipQuiesce(void)
{
	MiniIOSurface * surface;
	unsigned shown;

	if (fFlipCount == 0) {
		return;
	}
	__atomic_store_n(&fBenchStop, true, __ATOMIC_RELEASE);
	__atomic_store_n(&fFlipQuiescing, true, __ATOMIC_RELEASE);
	if (ml_get_interrupts_enabled()) {
		for (unsigned ms = 0; ms < 2000 && __atomic_load_n(&fBenchRunning, __ATOMIC_ACQUIRE); ms += 5) {
			delay_for_interval(5, NSEC_PER_MSEC);
		}
	}
	if (!__atomic_load_n(&fBenchRunning, __ATOMIC_ACQUIRE) || !ml_get_interrupts_enabled()) {
		benchQuiesceCleanup();
	}
	surface = fPendingSurface != NULL ? fPendingSurface : fPending == FLIP_NONE ? fFrontSurface : NULL;
	shown = fPending != FLIP_NONE ? fPending : fFront;
	if (surface != NULL) {
		/* (the window server's surface on the panel: drawn into the firmware's buffer, scaled, as a frame was before) */
		int32_t whole[4] = { 0, 0, 0, 0 };

		fBase = fFlipVirt[0];
		/*
		 * by this thread alone: the other processors are stopped by now and nothing may wait here (preemption is off) --
		 * handed out to the helpers, the rows waited on a lock, and the end of every run that the clock ended
		 * (loader_return_after, two hours) was a panic, "Attempt to take mutex with preemption disabled", and a hung phone
		 */
		fThreads = 1;
		drawLayer(surface, whole, whole);
	} else if (shown != 0 && shown != FLIP_NONE) {
		for (uint32_t y = 0; y < fPanelHeight; y++) {
			const volatile uint64_t * from = (const volatile uint64_t *) (fFlipVirt[shown] + (size_t) y * fRowBytes);
			volatile uint64_t * to = (volatile uint64_t *) (fFlipVirt[0] + (size_t) y * fRowBytes);

			for (uint32_t x = 0; x < fPanelWidth / 2; x++) {
				to[x] = from[x];
			}
		}
	}
	flipShow(0);
	/* Wait until DPU latches the firmware framebuffer (both pipes on dual-pipe DPU 13) before
	 * loader_return() hands memory back to UEFI/loader so hardware is no longer fetching kernel DRAM. */
	{
		bool quiesced = false;

		for (uint32_t waited = 0; waited < 1000 && !quiesced; waited++) {
			if (waited == 250) {
				flushAddress(fFlipPhys[0]);
			}
			quiesced = pipesLatched(fFlipPhys[0]);
			if (!quiesced) {
				delay_for_interval(100, NSEC_PER_USEC);
			}
		}
		if (!quiesced) {
			loader_log_line("MiniIOMobileFramebuffer: flipQuiesce: firmware framebuffer did not latch within 100 ms\n");
		}
	}
	fBase = fFlipVirt[0];
	fFlipCount = 0;
	loader_screen_shown(0);
}

extern "C" void
hakios_display_poll_settle(void)
{
	if (gFlipping != NULL) {
		gFlipping->pollFlipSettle();
	}
}

extern "C" void
hakios_display_quiesce(void)
{
	if (gFlipping != NULL) {
		gFlipping->flipQuiesce();
	}
}

void
IOMobileFramebuffer::record(MiniIOSurface * s)
{
	struct rec_header * header = (struct rec_header *) fRecBase;
	uint64_t now = mach_absolute_time(), since_first, since_start = 0, frame_size;
	struct rec_frame * frame;
	uint8_t * to;

	if (fFirstFrame == 0) {
		fFirstFrame = now;
	}
	if (fRecBase == NULL || fRecDone || s->info.width < fWidth || s->info.height < fHeight) {
		return;
	}
	absolutetime_to_nanoseconds(now - fFirstFrame, &since_first);
	if (since_first < (uint64_t) gRecStart * NSEC_PER_SEC) {
		return;
	}
	if (fRecFirst == 0) {
		uint64_t began;

		fRecFirst = now;
		absolutetime_to_nanoseconds(now, &began);
		header->began = began;
		IOLog("MiniIOMobileFramebuffer: the recording begins at %llu.%03llu s of the kernel's time (mach_absolute_time)\n",
		    began / NSEC_PER_SEC, began / NSEC_PER_MSEC % 1000);
	}
	absolutetime_to_nanoseconds(now - fRecFirst, &since_start);
	frame_size = sizeof(*frame) + (uint64_t) header->width * header->height * 3;
	if (since_start > (uint64_t) gRecSeconds * NSEC_PER_SEC || (fRecUsed + frame_size > fRecSize && !gRecRing)) {
		fRecDone = true;
		IOLog("MiniIOMobileFramebuffer: recording finished: %u frames, %llu MB\n", header->frames, fRecUsed >> 20);
		return;
	}
	if (fRecUsed + frame_size > fRecSize) {
		/* (rec_ring) round again: over the oldest, which is the next one */
		fRecUsed = sizeof(*header);
		fRecWrapped = true;
	}
	frame = (struct rec_frame *) (fRecBase + fRecUsed);
	/*
	 * The surface it came from and the low bits of its last GPU submission ride in the time's top bits -- a run is far
	 * shorter than 2^40 ns -- for telling which buffer a frame that flickers was: tools/recording.py writes them to tags.txt
	 */
	frame->nanoseconds = (since_start & ((1ull << 40) - 1)) | (uint64_t) (s->sid & 0xffff) << 40 | (uint64_t) (os_atomic_load(&s->drawn, acquire) & 0xff) << 56;
	to = (uint8_t *) (frame + 1);
	/* (a frame of another surface than the first, smaller, or one whose rows are not in its memory: not recorded) */
	if (header->width == 0 || header->height == 0 ||
	    !s->holds((uint64_t) ((header->height - 1) * REC_STEP + 1) * s->info.bytesPerRow,
	    (uint64_t) ((header->width - 1) * REC_STEP + 2) * 4)) {
		return;
	}
	IOMemoryMap * recPxMap = NULL;
	const uint8_t * px = MiniIOSurfaceMapPixels(s, &recPxMap);
	if (px == NULL) {
		return;
	}
	const bool isL10r = s->info.pixelFormat == FOURCC('l', '1', '0', 'r');

	for (uint32_t y = 0; y < header->height; y++) {
		const uint32_t * from = (const uint32_t *) (px + (size_t) (y * REC_STEP + 1) * s->info.bytesPerRow);

		for (uint32_t x = 0; x < header->width; x++) {
			uint32_t pixel = from[x * REC_STEP + 1];        /* B G R A in memory */

			if (isL10r) {
				uint32_t b = ((pixel & 0x3ffu) * 255u + 511u) / 1023u;
				uint32_t g = (((pixel >> 10) & 0x3ffu) * 255u + 511u) / 1023u;
				uint32_t r = (((pixel >> 20) & 0x3ffu) * 255u + 511u) / 1023u;
				pixel = (r << 16) | (g << 8) | b;
			}
			*to++ = (uint8_t) (pixel >> 16);
			*to++ = (uint8_t) (pixel >> 8);
			*to++ = (uint8_t) pixel;
		}
	}
	OSSafeReleaseNULL(recPxMap);
	fRecUsed += frame_size;
	if (!fRecWrapped) {
		header->frames++;
		loader_recording[1] = fRecUsed;
	} else {
		/* the memory full of frames: all of them are handed over, from the one after this */
		header->oldest = (uint32_t) ((fRecUsed - sizeof(*header)) / frame_size);
		if (header->oldest >= header->frames) {
			header->oldest = 0;
		}
		loader_recording[1] = sizeof(*header) + (uint64_t) header->frames * frame_size;
	}
}

MiniIOSurface *
IOMobileFramebuffer::defaultSurface(void)
{
	IOLockLock(fLock);
	if (fDefaultSurface == NULL) {
		fDefaultSurface = MiniIOSurfaceCreateSimple(fWidth, fHeight, FOURCC('B', 'G', 'R', 'A'));
	}
	IOLockUnlock(fLock);
	return fDefaultSurface;
}

/*
 * Two pixels mixed: `w` of 256 of the second. Two of the four channels at a time, in one word.
 */
static inline uint32_t
blend(uint32_t a, uint32_t b, uint32_t w)
{
	uint32_t rb = ((a & 0xff00ff) * (256 - w) + (b & 0xff00ff) * w) >> 8 & 0xff00ff;
	uint32_t ga = ((a >> 8 & 0xff00ff) * (256 - w) + (b >> 8 & 0xff00ff) * w) & 0xff00ff00;

	return rb | ga;
}

/* A premultiplied pixel `s` over `d` (fb_yuv). */
static inline uint32_t
over(uint32_t s, uint32_t d)
{
	uint32_t a = s >> 24, k = 255 - a;

	if (a == 255) {
		return s;
	}
	if (a == 0 && (s & 0xffffff) == 0) {
		return d;
	}
	uint32_t rb = (s & 0xff00ff) + (((d & 0xff00ff) * k + 0x800080) >> 8 & 0xff00ff);
	uint32_t ga = (s >> 8 & 0xff00ff) + (((d >> 8 & 0xff00ff) * k + 0x800080) >> 8 & 0xff00ff);

	/* (premultiplied: a channel is at most the alpha, so each sum stays within its byte) */
	return (rb & 0xff00ff) | (ga & 0xff00ff) << 8;
}

/*
 * Where the middle of the `i`th of `out` pixels falls among `in` of them, in 256ths of a pixel,
 * kept within the first and the last.
 */
static inline int64_t
sample_at(int64_t i, int64_t in, int64_t out)
{
	int64_t at = ((2 * i + 1) * in - out) * 128 / out;

	return at < 0 ? 0 : at > (in - 1) * 256 ? (in - 1) * 256 : at;
}

/* Unpack Apple 'l10r' (MTLPixelFormatBGR10A2Unorm: B10[9:0], G10[19:10], R10[29:20], A2[31:30]) to 8-bit BGRA. */
static inline uint32_t
unpackL10r(uint32_t p)
{
	return hakios_unpack_l10r_bgra8(p);
}

/*
 * The rows of one layer, from `y0` to `y1` (panel rows), as drawLayer() has worked them out:
 * scaling a whole frame takes one processor some 9 ms, so with boot-arg fb_threads=N it is shared
 * out between N of them, each with rows of its own and a row of blending of its own.
 */
struct RowJob {
	const uint8_t * pixels;
	uint32_t        stride;
	int32_t         sx, sy, sw, sh, px0, py0, px1, py1, cx0, cx1;
	int32_t         cy0, cy1;               /* the rows of [py0, py1) that are on the panel (as cx0, cx1 its columns) */
	bool            filter, unscaled, over, l10r;
	uint64_t        target;                 /* the panel's readout it is for (scanWaitRows()) */
};

/*
 * Copy `n` 32-bit pixels from cached RAM to the framebuffer using strictly aligned 64-bit stores
 * (and aligned 32-bit stores for odd leading/trailing pixels). Safe for device-mapped framebuffers
 * under hypervisors where unaligned or DC ZVA stores fault, while halving device bus transactions.
 */
static inline void
writePixelsDevice(uint32_t * dst, const uint32_t * src, uint32_t n)
{
	if (n == 0) {
		return;
	}
	if (((uintptr_t) dst & 4u) != 0) {
		*(volatile uint32_t *) dst = *src++;
		dst++;
		n--;
	}
	if (((uintptr_t) src & 4u) == 0) {
		volatile uint64_t * d64 = (volatile uint64_t *) dst;
		const uint64_t * s64 = (const uint64_t *) src;
		uint32_t pairs = n >> 1;

		for (uint32_t i = 0; i < pairs; i++) {
			d64[i] = s64[i];
		}
		dst += pairs << 1;
		src += pairs << 1;
	} else {
		volatile uint64_t * d64 = (volatile uint64_t *) dst;
		uint32_t pairs = n >> 1;

		for (uint32_t i = 0; i < pairs; i++) {
			d64[i] = (uint64_t) src[0] | ((uint64_t) src[1] << 32);
			src += 2;
		}
		dst += pairs << 1;
	}
	if ((n & 1u) != 0) {
		*(volatile uint32_t *) dst = *src;
	}
}

void
IOMobileFramebuffer::drawRows(const RowJob * job, int32_t y0, int32_t y1, uint32_t * blendRow, uint32_t * outRow)
{
	const uint8_t * pixels = job->pixels;
	uint32_t stride = job->stride;
	int32_t sx = job->sx, sy = job->sy, sw = job->sw, sh = job->sh;
	int32_t px0 = job->px0, py0 = job->py0, py1 = job->py1, cx0 = job->cx0, cx1 = job->cx1;
	bool filter = job->filter;
	bool l10r = job->l10r;
	bool directDevice = fBackBuffer == NULL && !job->over && !fDiff && outRow != NULL;
	bool timely = scanWaitRows(y0 > 0 ? y0 : 0, y1, job->target);

	for (int32_t y = y0; y < y1; y++) {
		const uint32_t * from;
		uint32_t * to;

		if (y < 0 || (uint32_t) y >= fPanelHeight) {
			continue;
		}
		to = (uint32_t *) ((fBackBuffer ? fBackBuffer : fBase) + (size_t) y * fRowBytes);
		if (job->unscaled) {
			/* not scaled at all */
			const uint32_t * row = (const uint32_t *) (pixels + (size_t) (sy + y - py0) * stride) + sx;

			if (l10r) {
				if (job->over) {
					for (int32_t x = 0; x < sw; x++) {
						to[px0 + x] = over(unpackL10r(row[x]), to[px0 + x]);
					}
				} else if (fBackBuffer == NULL && outRow != NULL) {
					for (int32_t x = 0; x < sw; x++) {
						outRow[x] = unpackL10r(row[x]);
					}
					writePixelsDevice(to + px0, outRow, (uint32_t) sw);
				} else {
					for (int32_t x = 0; x < sw; x++) {
						to[px0 + x] = unpackL10r(row[x]);
					}
				}
				continue;
			}
			if (job->over) {
				for (int32_t x = 0; x < sw; x++) {
					to[px0 + x] = over(row[x], to[px0 + x]);
				}
				continue;
			}
			if (fBackBuffer == NULL) {
				writePixelsDevice(to + px0, row, (uint32_t) sw);
			} else {
				memcpy(to + px0, row, (size_t) sw * 4);
			}
			continue;
		}
		if (filter) {
			int64_t at = sample_at(y - py0, sh, py1 - py0);
			uint32_t row = (uint32_t) (at >> 8), weight = (uint32_t) (at & 255);
			const uint32_t * upper = (const uint32_t *) (pixels + (size_t) (sy + row) * stride) + sx;

			if (weight == 0 || row + 1 >= (uint32_t) sh) {
				if (l10r) {
					uint32_t first = fColumn[cx0], last = fColumn[cx1 - 1] + 1 < (uint32_t) sw ? fColumn[cx1 - 1] + 1 : fColumn[cx1 - 1];
					uint32_t * __restrict mixed = blendRow;

					for (uint32_t c = first; c <= last; c++) {
						mixed[c] = unpackL10r(upper[c]);
					}
					from = blendRow;
				} else {
					from = upper;
				}
			} else {
				const uint32_t * lower = (const uint32_t *) (pixels + (size_t) (sy + row + 1) * stride) + sx;
				uint32_t first = fColumn[cx0], last = fColumn[cx1 - 1] + 1 < (uint32_t) sw ? fColumn[cx1 - 1] + 1 : fColumn[cx1 - 1];

				uint32_t * __restrict mixed = blendRow;

				if (l10r) {
					for (uint32_t c = first; c <= last; c++) {
						uint32_t a = unpackL10r(upper[c]), b = unpackL10r(lower[c]);

						mixed[c] = a == b ? a : blend(a, b, weight);
					}
				} else {
					for (uint32_t c = first; c <= last; c++) {
						uint32_t a = upper[c], b = lower[c];

						mixed[c] = a == b ? a : blend(a, b, weight);           /* (most of a screen is the same as next to it) */
					}
				}
				from = blendRow;
			}
		} else {
			from = (const uint32_t *) (pixels + (size_t) (sy + (int64_t) (y - py0) * sh / (py1 - py0)) * stride);
		}
		if (fDiff) {
			for (int32_t x = cx0; x < cx1; x++) {
				uint32_t value = filter ? blend(from[fColumn[x]], from[fColumn[x] + (fColumnWeight[x] != 0)], fColumnWeight[x]) :
				    (l10r ? unpackL10r(from[fColumn[x]]) : from[fColumn[x]]);

				if (to[x] != value) {
					fDiffPixels++;
					fDiffLeft = (uint32_t) x < fDiffLeft ? (uint32_t) x : fDiffLeft;
					fDiffRight = (uint32_t) x > fDiffRight ? (uint32_t) x : fDiffRight;
					fDiffTop = (uint32_t) y < fDiffTop ? (uint32_t) y : fDiffTop;
					fDiffBottom = (uint32_t) y > fDiffBottom ? (uint32_t) y : fDiffBottom;
				}
			}
		}
		if (filter) {
			const uint32_t * __restrict column = fColumn + cx0;
			const uint16_t * __restrict weights = fColumnWeight + cx0;
			uint32_t n = (uint32_t) (cx1 - cx0);
			uint32_t * __restrict out = directDevice ? outRow : (to + cx0);

			if (job->over) {
				for (uint32_t i = 0; i < n; i++) {
					uint32_t c = column[i], w = weights[i], a = from[c];
					uint32_t value = w == 0 || a == from[c + 1] ? a : blend(a, from[c + 1], w);

					out[i] = over(value, out[i]);
				}
			} else {
				for (uint32_t i = 0; i < n; i++) {
					uint32_t c = column[i], w = weights[i], a = from[c];

					out[i] = w == 0 || a == from[c + 1] ? a : blend(a, from[c + 1], w);
				}
				if (directDevice) {
					writePixelsDevice(to + cx0, outRow, n);
				}
			}
		} else if (job->over) {
			if (l10r) {
				for (int32_t x = cx0; x < cx1; x++) {
					to[x] = over(unpackL10r(from[fColumn[x]]), to[x]);
				}
			} else {
				for (int32_t x = cx0; x < cx1; x++) {
					to[x] = over(from[fColumn[x]], to[x]);
				}
			}
		} else if (directDevice) {
			uint32_t n = (uint32_t) (cx1 - cx0);
			const uint32_t * __restrict column = fColumn + cx0;
			uint32_t * __restrict out = outRow;

			if (l10r) {
				for (uint32_t i = 0; i < n; i++) {
					out[i] = unpackL10r(from[column[i]]);
				}
			} else {
				for (uint32_t i = 0; i < n; i++) {
					out[i] = from[column[i]];
				}
			}
			writePixelsDevice(to + cx0, outRow, n);
		} else if (l10r) {
			for (int32_t x = cx0; x < cx1; x++) {
				to[x] = unpackL10r(from[fColumn[x]]);
			}
		} else {
			for (int32_t x = cx0; x < cx1; x++) {
				to[x] = from[fColumn[x]];
			}
		}
	}
	if (!timely || !scanInTime(y0 > 0 ? y0 : 0, job->target)) {
		__atomic_fetch_add(&fScanLate, 1, __ATOMIC_RELAXED);
	}
}

/*
 * Share `share` of fThreads of a layer's rows. Written for a readout of the panel (job->target), the
 * shares are stripes taken in turn, so that all the drawers go down the frame together, top first,
 * ahead of the readout that comes down after them: the top of the frame is done almost at once and
 * the frame needs to be begun only a little before its readout. Without, each share is one block.
 */
#define SCAN_STRIPE     64

void
IOMobileFramebuffer::drawShare(const RowJob * job, unsigned share, uint32_t * blendRow, uint32_t * outRow)
{
	int32_t rows = job->cy1 - job->cy0;

	if (job->target == 0) {
		drawRows(job, job->cy0 + (int32_t) ((int64_t) rows * share / fThreads),
		    job->cy0 + (int32_t) ((int64_t) rows * (share + 1) / fThreads), blendRow, outRow);
		return;
	}
	for (int32_t y = job->cy0 + (int32_t) share * SCAN_STRIPE; y < job->cy1; y += (int32_t) fThreads * SCAN_STRIPE) {
		drawRows(job, y, y + SCAN_STRIPE < job->cy1 ? y + SCAN_STRIPE : job->cy1, blendRow, outRow);
	}
}

/* A helper of the scaling (fb_threads): waits for rows to do, does them, says so. */
void
IOMobileFramebuffer::helperMain(void * self, wait_result_t result __unused)
{
	IOMobileFramebuffer * fb = (IOMobileFramebuffer *) self;
	unsigned index;
	uint64_t done = 0;
	bool bound = false;

	IOLockLock(fb->fHelperLock);
	index = fb->fHelpersStarted++;
	IOLockUnlock(fb->fHelperLock);
	for (;;) {
		const RowJob * job;
		uint32_t * blend;

		IOLockLock(fb->fHelperLock);
		while (fb->fHelperGeneration == done) {
			IOLockSleep(fb->fHelperLock, &fb->fHelperGeneration, THREAD_UNINT);
		}
		done = fb->fHelperGeneration;
		job = fb->fHelperJob;
		IOLockUnlock(fb->fHelperLock);
		if (!bound) {
			bound = true;           /* (at the first frame: every core is up by then) */
			bindDrawer(index + 1, "a helper");
		}
		if (job->pixels == NULL) {
			int32_t y0 = (int32_t) ((int64_t) fb->fPanelHeight * (index + 1) / fb->fThreads);
			int32_t y1 = (int32_t) ((int64_t) fb->fPanelHeight * (index + 2) / fb->fThreads);
			if (y1 > y0 && fb->fBackBuffer != NULL && fb->fBase != NULL) {
				bool timely = scanWaitRows(y0, y1, job->target);

				toPanel(fb->fBase + (size_t) y0 * fb->fRowBytes, fb->fBackBuffer + (size_t) y0 * fb->fRowBytes, (size_t) (y1 - y0) * fb->fRowBytes);
				if (!timely || !scanInTime(y0, job->target)) {
					__atomic_fetch_add(&fb->fScanLate, 1, __ATOMIC_RELAXED);
				}
			}
		} else {
			blend = fb->fHelperBlend[index];
			fb->drawShare(job, index + 1, blend, fb->fHelperOut[index]);
		}
		IOLockLock(fb->fHelperLock);
		fb->fHelpersBusy--;
		if (fb->fHelpersBusy == 0) {
			IOLockWakeup(fb->fHelperLock, &fb->fHelpersBusy, true);
		}
		IOLockUnlock(fb->fHelperLock);
	}
}

/*
 * The model of the panel's readouts (gPanel), from its counters, watched for up to a tenth of a second:
 * two lines of one readout give the time a line takes, the beginnings of two readouts the period.
 * Anything that does not look like a command-mode panel's readout leaves the model off, and this
 * driver as it was without one.
 */
void
IOMobileFramebuffer::scanCalibrate(void)
{
	uint64_t deadline = mach_absolute_time() + usToAbs(100000), at[2] = { 0, 0 }, start = 0, now;
	uint32_t frame, line, frames[2] = { 0, 0 }, lines[2] = { 0, 0 }, firstFrame = 0;
	bool counting = false;

	if (!hakios_display_scan_start()) {
		IOLog("MiniIOMobileFramebuffer: panel scan: no readout counters on this board: frames written at once\n");
		return;
	}
	gPanel.lines = fPanelHeight;
	while ((now = mach_absolute_time()) < deadline) {
		if (!hakios_display_scan(&frame, &line)) {
			return;
		}
		now = mach_absolute_time();
		if (line >= 100 && line + 100 < fPanelHeight) {
			if (!counting || frame != frames[0] || line < lines[0]) {
				at[0] = now, lines[0] = line, frames[0] = frame, counting = true;    /* (a readout of its own) */
			} else if (line >= lines[0] + 400) {
				at[1] = now, lines[1] = line, frames[1] = frame;
				gPanel.line_ticks = (at[1] - at[0]) / (lines[1] - lines[0]);
				start = at[1] - (uint64_t) lines[1] * gPanel.line_ticks;
				firstFrame = frame;
				break;
			}
		}
		IODelay(40);
	}
	if (start == 0) {
		IOLog("MiniIOMobileFramebuffer: panel scan: no readout seen in 100 ms: frames written at once\n");
		return;
	}
	/* the beginning of a later readout, for the period */
	while ((now = mach_absolute_time()) < deadline) {
		if (!hakios_display_scan(&frame, &line)) {
			return;
		}
		now = mach_absolute_time();
		if (frame != firstFrame && line >= 100 && line + 100 < fPanelHeight) {
			uint64_t later = now - (uint64_t) line * gPanel.line_ticks, period = (later - start) / (frame - firstFrame);
			uint64_t ns;

			absolutetime_to_nanoseconds(period, &ns);
			/* (a command-mode panel's readout takes half a refresh or so; a video panel's is the refresh but its blanking) */
			if (ns < NSEC_PER_SEC / 130 || ns > NSEC_PER_SEC / 45 ||
			    gPanel.line_ticks * fPanelHeight >= (hakios_display_scan_video() ? period : period * 9 / 10)) {
				IOLog("MiniIOMobileFramebuffer: panel scan: implausible (%llu us a refresh, %llu us a readout): "
				    "frames written at once\n", ns / 1000, micros(gPanel.line_ticks * fPanelHeight));
				return;
			}
			gPanel.period = period;
			gPanel.start = gPanel.ref_start = later;
			gPanel.frame = gPanel.ref_frame = frame;
			gPanel.ok = true;
			IOLog("MiniIOMobileFramebuffer: panel scan: a refresh every %llu us, read out in %llu us (%llu ns a line): "
			    "frames go to the panel between its readouts, the window server's refresh is the panel's\n", ns / 1000,
			    micros(gPanel.line_ticks * fPanelHeight), micros(gPanel.line_ticks * 1000));
			return;
		}
		IODelay(40);
	}
	IOLog("MiniIOMobileFramebuffer: panel scan: no second readout in 100 ms: frames written at once\n");
}
/*
 * (backend soft) The light has changed: the frame in memory shown again, darkened as it now is, at
 * once and not only with the next frame (a still screen may not get one for minutes). Under the lock
 * show() draws under, one processor: the helpers belong to show().
 */
void
IOMobileFramebuffer::lightChanged(void)
{
	if (gLightFramebuffer != NULL && gLightFramebuffer->fLightCall != NULL) {
		thread_call_enter(gLightFramebuffer->fLightCall);
	}
}

void
IOMobileFramebuffer::lightCall(thread_call_param_t self, thread_call_param_t unused __unused)
{
	((IOMobileFramebuffer *) self)->redrawForLight();
}

void
IOMobileFramebuffer::redrawForLight(void)
{
	IOLockLock(fLock);
	if (fBackBuffer != NULL && fGraphics) {
		toPanel(fBase, fBackBuffer, (size_t) fPanelHeight * fRowBytes);
	}
	IOLockUnlock(fLock);
}

void
IOMobileFramebuffer::copyBackBuffer(void)
{
	if (fBackBuffer == NULL || !fGraphics) {
		return;
	}
	if (fThreads <= 1 || fHelpersStarted + 1 < fThreads) {
		bool timely = scanWaitRows(0, (int32_t) fPanelHeight, fScanTarget);

		toPanel(fBase, fBackBuffer, (size_t) fPanelHeight * fRowBytes);
		if (!timely || !scanInTime(0, fScanTarget)) {
			__atomic_fetch_add(&fScanLate, 1, __ATOMIC_RELAXED);
		}
		return;
	}
	RowJob copyJob;
	bzero(&copyJob, sizeof(copyJob));
	copyJob.pixels = NULL;
	copyJob.target = fScanTarget;

	IOLockLock(fHelperLock);
	fHelperJob = &copyJob;
	fHelpersBusy = fThreads - 1;
	fHelperGeneration++;
	IOLockWakeup(fHelperLock, &fHelperGeneration, false);
	IOLockUnlock(fHelperLock);

	/* Thread 0 takes partition 0 */
	int32_t y0 = 0;
	int32_t y1 = (int32_t) ((int64_t) fPanelHeight / fThreads);
	bool timely = scanWaitRows(y0, y1, fScanTarget);

	toPanel(fBase, fBackBuffer, (size_t) (y1 - y0) * fRowBytes);
	if (!timely || !scanInTime(y0, fScanTarget)) {
		__atomic_fetch_add(&fScanLate, 1, __ATOMIC_RELAXED);
	}

	IOLockLock(fHelperLock);
	while (fHelpersBusy != 0) {
		IOLockSleep(fHelperLock, &fHelpersBusy, THREAD_UNINT);
	}
	IOLockUnlock(fHelperLock);
}


/* A layer whose rows would be read past its surface's memory (MiniIOSurface::holds()): said, a few times, and not drawn. */
static void
outside(MiniIOSurface * s, const char * what, bool quiescing)
{
	static uint32_t told;

	if (!quiescing && ml_get_interrupts_enabled() &&
	    os_atomic_load(&told, relaxed) < 8 && os_atomic_inc_orig(&told, relaxed) < 8) {
		IOLog("MiniIOMobileFramebuffer: %s of surface %u (%ux%u, %u bytes a row, at %u of %u bytes) would be read past its "
		    "memory: not drawn\n", what, s->sid, s->info.width, s->info.height, s->info.bytesPerRow, s->info.offset,
		    s->info.allocSize);
	}
}

/*
 * A span of a layer's destination on the display, `at` and `length` long, as a span of the panel, [*p0, *p1). Worked out in
 * 64 bits, and a span more than 2^30 pixels off is not drawn: what is worked out from it (x - px0, px1 - px0) stays within
 * 32 bits, where a span of the client's numbers wrapped round onto the panel in 32 bits would read past the layer's rows
 * (fb_filter=0) when the panel is larger than the display (fbscale=). Whether there is a span at all.
 */
static bool
panelSpan(int32_t at, int32_t length, uint32_t display, uint32_t panel, int32_t * p0, int32_t * p1)
{
	int64_t from = (int64_t) at * panel / display, to = ((int64_t) at + length) * panel / display;

	if (to <= from || from < -(1LL << 30) || to > (1LL << 30)) {
		return false;
	}
	*p0 = (int32_t) from;
	*p1 = (int32_t) to;
	return true;
}

/*
 * fb_yuv: a rectangle of a two-plane YCbCr surface ('420f' full range, '420v' video range: luma, then interleaved
 * Cb Cr at half size each way) on the screen, by nearest neighbour, on this thread, BT.601 as CoreVideo's camera
 * buffers say. Where the layer's numbers do not make sense nothing is drawn. Whether it drew anything.
 */
bool
IOMobileFramebuffer::drawYUV(MiniIOSurface * s, const int32_t * src, const int32_t * dst)
{
	const struct minisurf_plane * luma = &s->planes[0], * chroma = &s->planes[1];
	const bool video = s->info.pixelFormat == FOURCC('4', '2', '0', 'v');
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	int32_t px0, py0, px1, py1;

	if (s->info.planeCount != 2 || luma->width == 0 || luma->height == 0 || chroma->width == 0 ||
	    chroma->height == 0) {
		return false;
	}
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) luma->width;
		sh = (int32_t) luma->height;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) fWidth;
		dh = (int32_t) fHeight;
	}
	{
		static unsigned told;

		if (told < 3) {
			told++;
			IOLog("MiniIOMobileFramebuffer: fb_yuv: surface %u '%c%c%c%c' %ux%u row %u, planes: %ux%u row %u at %u, %ux%u row %u at "
			    "%u (%u bytes an element); from %d,%d %dx%d to %d,%d %dx%d\n", s->sid, (int) (s->info.pixelFormat >> 24 & 0xff),
			    (int) (s->info.pixelFormat >> 16 & 0xff), (int) (s->info.pixelFormat >> 8 & 0xff), (int) (s->info.pixelFormat & 0xff),
			    s->info.width, s->info.height, s->info.bytesPerRow, luma->width, luma->height, luma->bytesPerRow, luma->offset,
			    chroma->width, chroma->height, chroma->bytesPerRow, chroma->offset, chroma->bytesPerElement, sx, sy, sw, sh, dx, dy,
			    dw, dh);
		}
	}
	if (sx < 0 || sy < 0 || (uint32_t) (sx + sw) > luma->width || (uint32_t) (sy + sh) > luma->height) {
		return false;
	}
	/* (the luma rows read, and the chroma rows -- half as many, the last one again past its height -- in the surface's memory) */
	{
		uint64_t chroma_row = MIN((uint32_t) (sy + sh - 1) / 2, chroma->height - 1);
		uint64_t chroma_bytes = (uint64_t) MIN((uint32_t) (sx + sw - 1) / 2, chroma->width - 1) * 2 + 2;

		if (!s->holds(luma->offset + (uint64_t) (sy + sh - 1) * luma->bytesPerRow, (uint64_t) (sx + sw)) ||
		    !s->holds(chroma->offset + chroma_row * chroma->bytesPerRow, chroma_bytes)) {
			outside(s, "a YCbCr layer", fFlipQuiescing);
			return false;
		}
	}
	if (!panelSpan(dx, dw, fWidth, fPanelWidth, &px0, &px1) || !panelSpan(dy, dh, fHeight, fPanelHeight, &py0, &py1)) {
		return false;
	}
	IOMemoryMap * yuvPxMap = NULL;
	const uint8_t * base = MiniIOSurfaceMapPixels(s, &yuvPxMap);
	if (base == NULL) {
		OSSafeReleaseNULL(yuvPxMap);
		return false;
	}
	for (int32_t y = py0 > 0 ? py0 : 0; y < py1 && (uint32_t) y < fPanelHeight; y++) {
		const int32_t row = sy + (int32_t) ((int64_t) (y - py0) * sh / (py1 - py0));
		const uint8_t * yl = base + luma->offset + (size_t) row * luma->bytesPerRow;
		const uint8_t * cl = base + chroma->offset + (size_t) (row / 2 < (int32_t) chroma->height ? row / 2 :
		    (int32_t) chroma->height - 1) * chroma->bytesPerRow;
		uint32_t * to = (uint32_t *) ((fBackBuffer ? fBackBuffer : fBase) + (size_t) y * fRowBytes);

		for (int32_t x = px0 > 0 ? px0 : 0; x < px1 && (uint32_t) x < fPanelWidth; x++) {
			const int32_t column = sx + (int32_t) ((int64_t) (x - px0) * sw / (px1 - px0));
			const int32_t c2 = (column / 2 < (int32_t) chroma->width ? column / 2 : (int32_t) chroma->width - 1) * 2;
			int32_t yv = yl[column], cb = cl[c2] - 128, cr = cl[c2 + 1] - 128;
			int32_t r, g, b;

			if (video) {
				yv = (yv - 16) * 298 >> 8;
				cb = cb * 255 / 224;
				cr = cr * 255 / 224;
			}
			r = yv + (359 * cr >> 8);
			g = yv - ((88 * cb + 183 * cr) >> 8);
			b = yv + (454 * cb >> 8);
			r = r < 0 ? 0 : r > 255 ? 255 : r;
			g = g < 0 ? 0 : g > 255 ? 255 : g;
			b = b < 0 ? 0 : b > 255 ? 255 : b;
			to[x] = 0xff000000u | (uint32_t) r << 16 | (uint32_t) g << 8 | (uint32_t) b;
		}
	}
	OSSafeReleaseNULL(yuvPxMap);
	return true;
}

/*
 * Put a rectangle of a 32-bit surface on the screen. `dst` is in display coordinates; the
 * panel may be of another size, and the layer itself may be scaled: both are done in one
 * step, bilinear (or nearest neighbour: fb_filter=0).
 */
void
IOMobileFramebuffer::drawLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst)
{
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	int32_t px0, py0, px1, py1, cx0, cx1, cy0, cy1;
	bool filter = gFilter != 0;
	RowJob job;

	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) s->info.width;
		sh = (int32_t) s->info.height;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) fWidth;
		dh = (int32_t) fHeight;
	}
	if (sx < 0 || sy < 0 || (uint32_t) (sx + sw) > s->info.width || (uint32_t) (sy + sh) > s->info.height) {
		return;
	}
	/* (the rows read are in the surface's memory: its last row's last pixel, four bytes a pixel, is) */
	if (!s->holds((uint64_t) (sy + sh - 1) * s->info.bytesPerRow, (uint64_t) (sx + sw) * 4)) {
		outside(s, "a layer", fFlipQuiescing);
		return;
	}
	/* the rectangle on the panel, and the part of it that is on the panel: none, nothing is drawn */
	if (!panelSpan(dx, dw, fWidth, fPanelWidth, &px0, &px1) || !panelSpan(dy, dh, fHeight, fPanelHeight, &py0, &py1)) {
		return;
	}
	/*
	 * (a layer wholly left or right of the panel has no columns, cx1 <= cx0: drawRows() would blend its rows from
	 * fColumn[cx0] to fColumn[cx1 - 1], read outside fColumn or left there by another layer -- past the surface's rows
	 * and blendRow both. One above or below the panel has no rows; of a tall one only those on the panel are gone through.)
	 */
	cx0 = px0 < 0 ? 0 : px0;
	cx1 = px1 > (int32_t) fPanelWidth ? (int32_t) fPanelWidth : px1;
	cy0 = py0 < 0 ? 0 : py0;
	cy1 = py1 > (int32_t) fPanelHeight ? (int32_t) fPanelHeight : py1;
	if (cx1 <= cx0 || cy1 <= cy0) {
		return;
	}
	/* (blending, a row of the picture mixed from two: room for it, for every one who draws rows) */
	if (filter && fBlendRowSize < (uint32_t) sw) {
		if (fFlipQuiescing || !ml_get_interrupts_enabled()) {
			filter = false;
		} else {
			if (fBlendRow != NULL) {
				IODelete(fBlendRow, uint32_t, fBlendRowSize);
			}
			for (unsigned i = 0; i + 1 < fThreads; i++) {
				if (fHelperBlend[i] != NULL) {
					IODelete(fHelperBlend[i], uint32_t, fBlendRowSize);
				}
			}
			fBlendRowSize = (uint32_t) sw;
			fBlendRow = IONew(uint32_t, fBlendRowSize);
			for (unsigned i = 0; i + 1 < fThreads; i++) {
				fHelperBlend[i] = IONew(uint32_t, fBlendRowSize);
				if (fHelperBlend[i] == NULL && fBlendRow != NULL) {
					IODelete(fBlendRow, uint32_t, fBlendRowSize);
					fBlendRow = NULL;
				}
			}
			if (fBlendRow == NULL) {
				fBlendRowSize = 0;
			}
		}
	}
	filter = filter && fBlendRow != NULL;
	/* which pixel of a source row each pixel of a panel row takes: worked out once, not 2.6 million times */
	for (int32_t x = cx0; x < cx1; x++) {
		if (filter) {
			int64_t at = sample_at(x - px0, sw, px1 - px0);

			fColumn[x] = (uint32_t) (at >> 8);              /* (in the blended row: from sx on) */
			fColumnWeight[x] = (uint16_t) (fColumn[x] + 1 < (uint32_t) sw ? at & 255 : 0);
		} else {
			fColumn[x] = (uint32_t) (sx + (int64_t) (x - px0) * sw / (px1 - px0));
		}
	}
	IOMemoryMap * layerPxMap = NULL;
	uint8_t * layerPx = MiniIOSurfaceMapPixels(s, &layerPxMap);
	if (layerPx == NULL) {
		OSSafeReleaseNULL(layerPxMap);
		return;
	}
	job.pixels = layerPx;
	job.stride = s->info.bytesPerRow;
	job.sx = sx;
	job.sy = sy;
	job.sw = sw;
	job.sh = sh;
	job.px0 = px0;
	job.py0 = py0;
	job.px1 = px1;
	job.py1 = py1;
	job.cx0 = cx0;
	job.cx1 = cx1;
	job.cy0 = cy0;
	job.cy1 = cy1;
	job.filter = filter;
	job.unscaled = px1 - px0 == sw && py1 - py0 == sh && px0 >= 0 && (uint32_t) px1 <= fPanelWidth;
	job.target = fComposing ? 0 : fScanTarget;      /* (into RAM: no readout to keep pace with until the copy) */
	job.over = fOver;
	job.l10r = s->info.pixelFormat == FOURCC('l', '1', '0', 'r');
	if (fThreads <= 1 || fDiff || fHelpersStarted + 1 < fThreads) {
		drawRows(&job, cy0, cy1, fBlendRow, fOutRow);
		OSSafeReleaseNULL(layerPxMap);
		return;
	}
	/* shared out: the helpers take their rows, this thread the first share, then waits for them */
	IOLockLock(fHelperLock);
	fHelperJob = &job;
	fHelpersBusy = fThreads - 1;
	fHelperGeneration++;
	IOLockWakeup(fHelperLock, &fHelperGeneration, false);
	IOLockUnlock(fHelperLock);
	drawShare(&job, 0, fBlendRow, fOutRow);
	IOLockLock(fHelperLock);
	while (fHelpersBusy != 0) {
		IOLockSleep(fHelperLock, &fHelpersBusy, THREAD_UNINT);
	}
	IOLockUnlock(fHelperLock);
	OSSafeReleaseNULL(layerPxMap);
}

/*
 * How evenly the frames of the last seconds came: how many followed the one before within the
 * time of one refresh at 120, 60, 40 and 30 a second, and the times half and 95 in 100 of them
 * stayed under. With the lock held.
 */
void
IOMobileFramebuffer::reportFrameTimes(void)
{
	static const uint32_t limits[] = { 10, 18, 26, 35, FRAME_TIMES + 1 };
	uint32_t within[sizeof(limits) / sizeof(limits[0])] = { 0 }, total = 0, sum = 0, half = 0, most = 0;

	for (uint32_t ms = 0; ms <= FRAME_TIMES; ms++) {
		for (uint32_t i = 0; i < sizeof(limits) / sizeof(limits[0]); i++) {
			if (ms < limits[i]) {
				within[i] += fFrameTimes[ms];
				break;
			}
		}
		total += fFrameTimes[ms];
	}
	for (uint32_t ms = 0; ms <= FRAME_TIMES && total != 0; ms++) {
		sum += fFrameTimes[ms];
		if (half == 0 && 2 * sum >= total) {
			half = ms + 1;
		}
		if (most == 0 && 100 * sum >= 95 * total) {
			most = ms + 1;
		}
	}
	if (total != 0) {
		IOLog("MiniIOMobileFramebuffer: from one frame to the next: %u times under 10 ms, %u under 18, %u under 26, %u under 35, "
		    "%u longer (the longest %u ms); half under %u ms, 95 in 100 under %u ms; %u pauses\n", within[0], within[1],
		    within[2], within[3], within[4], fFrameLongest, half, most, fFramePauses);
	}
	bzero(fFrameTimes, sizeof(fFrameTimes));
	fFramePauses = fFrameLongest = 0;
}

/* SwapEnd: the swap is handed to the thread that puts frames on the panel, as soon as that has no other waiting. */
void
IOMobileFramebuffer::present(const uint8_t * swap)
{
	AbsoluteTime deadline;

	uint64_t now = mach_absolute_time(), period, pause;

	/* (a frame that is late on the panel was late here already, or it was not: for telling whose it is) */
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz() * 5 / 4, &period);
	nanoseconds_to_absolutetime(FRAME_PAUSE * NSEC_PER_MSEC, &pause);
	clock_interval_to_deadline(SWAP_HELD_MS, kMillisecondScale, &deadline);
	if (gTouchLat) {
		hakios_tl("tl: s %u at %llu\n", swapWord(swap, SWAP_ID), micros(now));
	}
	IOLockLock(fSwapLock);
	fStatSwapsLate += fSwapTime != 0 && now - fSwapTime > period && now - fSwapTime < pause;
	fReportLate += fSwapTime != 0 && now - fSwapTime > period && now - fSwapTime < pause;
	fSwapTime = now;
	const unsigned queueDepth = swapQueue(fFlipCount);
	fStatHeld += fSwapsWaiting >= queueDepth;
	while (fSwapsWaiting >= queueDepth) {
		if (IOLockSleepDeadline(fSwapLock, &fSwapsWaiting, deadline, THREAD_UNINT) == THREAD_TIMED_OUT &&
		    fSwapsWaiting >= queueDepth) {
			fStatLost++;                    /* (the GPU has stopped answering: the frame before is waiting for it) */
			fReportLost++;
			IOLockUnlock(fSwapLock);
			return;
		}
	}
	unsigned slot = (fSwapFirst + fSwapsWaiting) % SWAP_QUEUE;
	uint32_t set = swapWord(swap, SWAP_LAYERS_SET), cleared = swapWord(swap, SWAP_LAYERS_CLEARED);

	/* the layers as this swap leaves them (fLayers), and the swap queued as all of them */
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		static const struct { uint32_t at, size; } words[] = {
			{ SWAP_SURFACE(0), 4 }, { SWAP_SOURCE(0), 16 }, { SWAP_ENABLED(0), 4 }, { SWAP_DEST(0), 16 },
		};
		static const uint32_t stride[] = { 4, 16, 4, 16 };

		for (unsigned w = 0; w < sizeof(words) / sizeof(words[0]); w++) {
			uint32_t at = words[w].at + stride[w] * layer;

			if (cleared & (1u << layer)) {
				bzero(fLayers + at, words[w].size);
			} else if (set & (1u << layer)) {
				memcpy(fLayers + at, swap + at, words[w].size);
			}
		}
	}
	memcpy(fSwap[slot], swap, SWAP_SIZE);
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		memcpy(fSwap[slot] + SWAP_SURFACE(layer), fLayers + SWAP_SURFACE(layer), 4);
		memcpy(fSwap[slot] + SWAP_SOURCE(layer), fLayers + SWAP_SOURCE(layer), 16);
		memcpy(fSwap[slot] + SWAP_ENABLED(layer), fLayers + SWAP_ENABLED(layer), 4);
		memcpy(fSwap[slot] + SWAP_DEST(layer), fLayers + SWAP_DEST(layer), 16);
	}
	{
		uint32_t all = (1u << SWAP_LAYERS) - 1;

		memcpy(fSwap[slot] + SWAP_LAYERS_SET, &all, 4);
	}
	fSwapFresh[slot] = set & ~cleared;
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		uint32_t sid = swapWord(fSwap[slot], SWAP_SURFACE(layer));

		fSwapSurfaces[slot][layer] = sid != 0 ? MiniIOSurfaceCopy(sid) : NULL;
	}
	fSwapsWaiting++;
	IOLockWakeup(fSwapLock, fSwap, true);
	IOLockUnlock(fSwapLock);
}

void
IOMobileFramebuffer::presenterMain(void * self, wait_result_t result __unused)
{
	((IOMobileFramebuffer *) self)->presenter();
}

void
IOMobileFramebuffer::presenter(void)
{
	static uint8_t swap[SWAP_SIZE];         /* (one thread) */
	MiniIOSurface * surfaces[SWAP_LAYERS];
	bool bound = false;

	for (;;) {
		IOLockLock(fSwapLock);
		while (fSwapsWaiting == 0) {
			IOLockSleep(fSwapLock, fSwap, THREAD_UNINT);
		}
		memcpy(swap, fSwap[fSwapFirst], SWAP_SIZE);
		memcpy(surfaces, fSwapSurfaces[fSwapFirst], sizeof(surfaces));
		bzero(fSwapSurfaces[fSwapFirst], sizeof(fSwapSurfaces[fSwapFirst]));
		fShowFresh = fSwapFresh[fSwapFirst];
		IOLockUnlock(fSwapLock);
		if (!bound) {
			bound = true;           /* (at the first frame: every core is up by then) */
			bindDrawer(0, "the presenter");
		}
		show(swap, surfaces);
		/*
		 * Release the queue slot only after show() has finished its GPU wait, flipSettle(), and
		 * swap handoff, so backboardd cannot queue 3 in-flight swaps over 3 triple-buffered surfaces.
		 */
		IOLockLock(fSwapLock);
		fSwapFirst = (fSwapFirst + 1) % SWAP_QUEUE;
		fSwapsWaiting--;
		IOLockWakeup(fSwapLock, &fSwapsWaiting, true);
		IOLockUnlock(fSwapLock);
		for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
			if (surfaces[layer] != NULL) {
				MiniIOSurfaceDrop(surfaces[layer]);
			}
		}
		MiniIOSurfaceClearKept();               /* (the next frame is some milliseconds away) */
	}
}

/* A swap's surfaces onto the panel, once the GPU is done with them. */
void
IOMobileFramebuffer::show(const uint8_t * swap, MiniIOSurface ** surfaces)
{
	uint32_t set = swapWord(swap, SWAP_LAYERS_SET);
	uint64_t began = mach_absolute_time(), nanos, ready, shown, composed, drawn;
	uint32_t layers = 0;
	MiniIOSurface * recorded = NULL;
	bool report;

	/*
	 * Hint the CPU governor and GPU only while swaps are genuinely high-rate (>= 3 consecutive swaps
	 * with gap < 25 ms, i.e. >= 40 fps animation) or while touch input was recently active (< 500 ms).
	 * Background 22-30 fps wallpaper/spinner swaps must not pin CPU/GPU clocks; touch input already
	 * calls hakios_cpufreq_hint() immediately on first finger contact (board/input.c).
	 */
	if (fLastHintSwap != 0) {
		uint64_t gapNs = 0;

		absolutetime_to_nanoseconds(began - fLastHintSwap, &gapNs);
		uint32_t gapMs = gapNs >= (uint64_t)UINT32_MAX * NSEC_PER_MSEC ? UINT32_MAX : (uint32_t)(gapNs / NSEC_PER_MSEC);
		if (gapMs < 25u) {
			if (fFastSwapStreak < UINT32_MAX) {
				fFastSwapStreak++;
			}
		} else {
			fFastSwapStreak = 0;
		}
		if (fFastSwapStreak >= 3u || (gapMs < 45u && hakios_cpufreq_touch_recent(500u))) {
			hakios_cpufreq_frame_hint(gapMs);
			if (hakios_gpu_boost) {
				hakios_gpu_boost();
			}
		}
	}
	fLastHintSwap = began;

	/*
	 * A swap can come before the GPU work that draws its surface has reached the kernel (the render server swaps once its
	 * command buffer is scheduled, and the runtime or Turnip may hand it over later): the surface's last submission is then the one
	 * of its frame two or three swaps ago, long done, and that old picture went on the panel -- the flicker of everything that moves
	 * (still frames are the same picture). A surface whose last submission has not changed since it was last shown is waited for, up
	 * to SWAP_NEW_MS, to be named by a newer one; then for the GPU, as before.
	 */
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		MiniIOSurface * s = surfaces[layer];
		unsigned slot;

		/* (a layer this swap did not give anew is the picture that stands: nothing newer is coming for it) */
		if (s == NULL || !(fShowFresh & (1u << layer))) {
			continue;
		}
		for (slot = 0; slot < SHOWN_SLOTS && fShown[slot].sid != s->sid; slot++) {
		}
		uint32_t curDrawn = os_atomic_load(&s->drawn, acquire);
		if (slot < SHOWN_SLOTS && fShown[slot].drawn == curDrawn && curDrawn != 0) {
			if (__atomic_load_n(&fFlipQuiescing, __ATOMIC_ACQUIRE) ||
			    (hakios_gpu_ready && !hakios_gpu_ready())) {
				return;
			}
			uint64_t waitedUs = 0;

			while ((curDrawn = os_atomic_load(&s->drawn, acquire)) == fShown[slot].drawn && waitedUs < SWAP_NEW_MS * 1000) {
				if (__atomic_load_n(&fFlipQuiescing, __ATOMIC_ACQUIRE) ||
				    (hakios_gpu_ready && !hakios_gpu_ready())) {
					return;
				}
				delay_for_interval(200, NSEC_PER_USEC);
				waitedUs += 200;
			}
			if (__atomic_load_n(&fFlipQuiescing, __ATOMIC_ACQUIRE) ||
			    (hakios_gpu_ready && !hakios_gpu_ready())) {
				return;
			}
			fStatStale++;
			if (curDrawn == fShown[slot].drawn) {
				fStatStaleShown++;
			}
		}
		if (slot == SHOWN_SLOTS) {
			slot = fShownNext++ % SHOWN_SLOTS;
			fShown[slot].sid = s->sid;
		}
		fShown[slot].drawn = os_atomic_load(&s->drawn, acquire);
	}
	if (fFlipCount != 0 && fGraphics) {
		pollFlipSettle();
	}
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		if (surfaces[layer] != NULL && !MiniIOSurfaceDrawn(surfaces[layer], SWAP_GPU_MS)) {
			if (__atomic_load_n(&fFlipQuiescing, __ATOMIC_ACQUIRE) ||
			    (hakios_gpu_ready && !hakios_gpu_ready())) {
				return;
			}
			static unsigned unfinishedReports;

			if (unfinishedReports < 4) {
				unfinishedReports++;
				/* (printf, as the swap lines below: a serial console shows them) */
				printf("MiniIOMobileFramebuffer: swap %u: the GPU is not done with surface %u after %u ms; dropped, the "
				    "frame on the panel stays\n", swapWord(swap, SWAP_ID), swapWord(swap, SWAP_SURFACE(layer)), SWAP_GPU_MS);
			}
			fStatWaiting += mach_absolute_time() - began;
			/* presenter() releases the swap queue slot and drops surfaces on return */
			IOLockLock(fSwapLock);
			fStatLost++;
			fReportLost++;
			IOLockUnlock(fSwapLock);
			return;
		}
	}
	fStatWaiting += mach_absolute_time() - began;
	began = ready = mach_absolute_time();
	if (gOnTheBeat) {
		uint64_t period, aim, next;

		nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &period);
		aim = period * 3 / 8;
		next = fReady;
		fReady = began;
		if (fBeat == 0 || began - next > period * 3 / 2) {
			fBeat = began;
		} else {
			for (next = fBeat + period; next < began; next += period) {
			}
			if (next - began > aim) {
				next -= (next - began - aim) / 8;
			} else {
				next += (aim - (next - began)) / 8;
			}
			clock_delay_until(next);
			fBeat = next;
			fStatOnBeat++;
			fStatBeatWait += mach_absolute_time() - began;
			began = mach_absolute_time();
		}
	}
	shown = began;
	/*
	 * The panel's readout this frame is for: the first that begins a lead after now. The lead grows
	 * by half a millisecond after a frame with a stripe written too late for it, and shrinks by a
	 * tenth of one after 60 frames in a row in time (a video panel: after 10): as little delay as
	 * there is room for. (A video panel's next readout begins as this one ends; a lead grown to 4.9 ms
	 * by 4 late frames in 1591 had every other frame miss the readout after it: the home screen's pages
	 * at 56 frames a second, logs/103400-run.log.)
	 */
	fScanTarget = 0;
	fScanLate = 0;
	/* (with flipping, a frame drawn here goes into a buffer the panel is not reading -- but for the firmware's buffer alone,
	 * no other made, and that one on the panel: then, as without flipping, behind the readout) */
	uint64_t unusedAddress;
	const bool intoShown = fFlipCount == 1 && fFrontSurface == NULL && fPendingSurface == NULL &&
	    (fPending == FLIP_NONE || fPending == 0) && scanoutOf(swap, surfaces, &unusedAddress) == NULL;
	if (gPanel.ok && fGraphics && (fFlipCount == 0 || intoShown)) {
		scanObserve();
		if (gPanel.ok) {
			uint64_t target = scanNextStart(began + fScanLead);

			/*
			 * Never the readout the frame before is for: that one would never be seen, written over
			 * before its readout. The one after it, then -- its stripes wait for that readout to
			 * pass, and the window server, its swap held meanwhile, keeps to the panel's pace.
			 */
			if (fScanLastTarget != 0 && target < fScanLastTarget + gPanel.period / 2) {
				target = fScanLastTarget + gPanel.period;
			}
			fScanTarget = fScanLastTarget = target;
		}
	}
	/*
	 * Wait for the previous flip to latch OUTSIDE fLock so fLock is never held across the 3-6 ms VSync
	 * polling loop, and exclude the VSync settle wait from fStatDrawing (driver CPU time).
	 */
	if (!fFlipQuiescing && fFlipCount != 0 && fGraphics) {
		if (!flipSettle()) {
			/* Previous flip has not latched on hardware yet (or quiescing): keep front/pending buffers pinned and skip. */
			return;
		}
	}
	if (fFlipQuiescing) {
		return;
	}
	uint64_t drawBegan = mach_absolute_time();
	IOLockLock(fLock);
	if (gFps && (fSecStart == 0 || began - fSecStart >= usToAbs(1000000))) {
		/* a second over: said when anything moved in it (a still screen draws nothing, which is no frame rate) */
		if (fSecMovingFrames >= 2) {
			uint64_t moving_us = micros(fSecMoving), start_ms;

			absolutetime_to_nanoseconds(fSecStart, &start_ms);
			start_ms /= NSEC_PER_MSEC;
			IOLog("fps: %llu.%03llu: %u frames, %u.%u a second while moving (%u in %llu ms), longest %u ms, %u over 20 ms, %u over 34\n",
			    start_ms / 1000, start_ms % 1000, fSecFrames, moving_us ? (uint32_t) (fSecMovingFrames * 1000000ull / moving_us) : 0,
			    moving_us ? (uint32_t) (fSecMovingFrames * 10000000ull / moving_us % 10) : 0, fSecMovingFrames, moving_us / 1000,
			    fSecLongest, fSecLate, fSecLate2);
		}
		fSecStart = began;
		fSecMoving = 0;
		fSecFrames = fSecMovingFrames = fSecLongest = fSecLate = fSecLate2 = 0;
	}
	fSecFrames++;
	if (fLastFrame != 0) {
		absolutetime_to_nanoseconds(began - fLastFrame, &nanos);
		nanos /= NSEC_PER_MSEC;
		if (nanos >= FRAME_PAUSE) {
			fFramePauses++;
		} else {
			fFrameTimes[nanos < FRAME_TIMES ? nanos : FRAME_TIMES]++;
			fFrameLongest = nanos > fFrameLongest ? (uint32_t) nanos : fFrameLongest;
			fSecMoving += began - fLastFrame;
			fSecMovingFrames++;
			fSecLongest = nanos > fSecLongest ? (uint32_t) nanos : fSecLongest;
			fSecLate += nanos > 20;
			fSecLate2 += nanos > 34;
		}
	}
	fLastFrame = began;
	report = fSwapsShown < 8;
	if (report) {
		printf("MiniIOMobileFramebuffer: swap %u (#%u): surfaces %u %u %u %u, layers set 0x%x cleared 0x%x\n",
		    swapWord(swap, SWAP_ID), fSwapsShown, swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)),
		    swapWord(swap, SWAP_SURFACE(2)), swapWord(swap, SWAP_SURFACE(3)), set, swapWord(swap, SWAP_LAYERS_CLEARED));
	}
	fOver = false;
	/* flipping: the frame goes into a buffer the panel is not reading (flipBack), whole and at once -- or, the window server's
	 * one surface over the display, is not drawn here at all: the pipe shows the surface itself (scanoutOf) */
	unsigned flipTo = FLIP_NONE;
	MiniIOSurface * scanned = NULL;
	uint64_t scannedAt = 0;
	if (!fFlipQuiescing && fFlipCount != 0 && fGraphics) {
		scanned = scanoutOf(swap, surfaces, &scannedAt);
		if (scanned == NULL) {
			flipTo = flipBack();
			fBase = fFlipVirt[flipTo];
		}
	}
	/* more than one layer of pixels: the frame is put together in RAM first (fComposeBuffer) */
	fComposing = false;
	if (scanned != NULL) {
		layers = 1;
	} else {
	if (fBackBuffer == NULL) {
		unsigned drawn = 0;
		bool whole = false;

		for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
			MiniIOSurface * s = surfaces[layer];
			int32_t dst[4];

			if (s == NULL || swapWord(swap, SWAP_SURFACE(layer)) == 0) {
				continue;
			}
			drawn++;
			memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
			whole = whole || (dst[0] <= 0 && dst[1] <= 0 && dst[2] >= (int32_t) fWidth && dst[3] >= (int32_t) fHeight) ||
			    (dst[2] <= 0 || dst[3] <= 0);
		}
		if (drawn > 1 && fComposeBuffer == NULL) {
			IOBufferMemoryDescriptor * memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut,
			    (vm_size_t) fPanelHeight * fRowBytes, 64);

			if (memory != NULL) {
				fComposeDescriptor = memory;
				fComposeBuffer = (uint8_t *) memory->getBytesNoCopy();
				bzero(fComposeBuffer, (size_t) fPanelHeight * fRowBytes);
				IOLog("MiniIOMobileFramebuffer: frames of more than one layer are put together in RAM (%u KB)\n",
				    (unsigned) (((size_t) fPanelHeight * fRowBytes) >> 10));
			}
		}
		if (drawn > 1 && fComposeBuffer != NULL) {
			fComposing = true;
			fBackBuffer = fComposeBuffer;
			if (!whole) {
				/* (no layer covers the screen: what none covers is black, not the frame before) */
				bzero(fComposeBuffer, (size_t) fPanelHeight * fRowBytes);
			}
		}
	}
	/* fb_yuv: the video layers first, under the rest (see gYUV) */
	for (unsigned layer = 0; gYUV != 0 && layer < SWAP_LAYERS; layer++) {
		MiniIOSurface * s = surfaces[layer];
		int32_t src[4], dst[4];

		if (s == NULL || s->info.planeCount != 2) {
			continue;
		}
		memcpy(src, swap + SWAP_SOURCE(layer), sizeof(src));
		memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
		OSIncrementAtomic((volatile SInt32 *) &s->shownReading);
		(void) MiniIOSurfaceDrawn(s, SWAP_GPU_MS);
		MiniIOSurfaceSyncForCPU(s);
		if (drawYUV(s, src, dst)) {
			fOver = true;
		}
		OSDecrementAtomic((volatile SInt32 *) &s->shownReading);
	}
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		uint32_t sid = swapWord(swap, SWAP_SURFACE(layer));
		int32_t src[4], dst[4];
		MiniIOSurface * s;

		layers |= sid != 0 ? 1u << layer : 0;
		/* the frames' surfaces: is it a few, in turn? */
		for (unsigned i = 0; layer == 0 && sid != 0 && i < 8; i++) {
			if (fStatSurfaces[i] == 0 || fStatSurfaces[i] == sid) {
				fStatSurfaces[i] = sid;
				break;
			}
		}
		if (sid == 0) {
			/* the bottom layer taken away: nothing is shown, the screen is black */
			if (layer == 0 && (set & 1) && fGraphics && !fOver) {        /* (fb_yuv: not over the video drawn) */
				/*
				 * Plain aligned stores, not bzero: the panel's memory is device memory under the phone's
				 * hypervisor, and bzero's DC ZVA and unaligned stores fault there ("Unaligned kernel data
				 * abort" in IOMobileFramebuffer::show, the first time SpringBoard dropped the bottom layer).
				 */
				for (uint32_t y = 0; y < fPanelHeight; y++) {
					if (fBackBuffer != NULL) {
						bzero(fBackBuffer + (size_t) y * fRowBytes, (size_t) fPanelWidth * 4);
					} else {
						volatile uint64_t *row = (volatile uint64_t *) (fBase + (size_t) y * fRowBytes);
						for (uint32_t x = 0; x < fPanelWidth / 2; x++) {
							row[x] = 0;
						}
					}
				}
			}
			continue;
		}
		memcpy(src, swap + SWAP_SOURCE(layer), sizeof(src));
		memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
		s = surfaces[layer];
		if (report) {
			printf("MiniIOMobileFramebuffer: swap %u layer %u: surface %u%s (%ux%u '%c%c%c%c') "
			    "from %d,%d %dx%d to %d,%d %dx%d, layers set 0x%x\n", swapWord(swap, SWAP_ID), layer, sid,
			    s ? "" : " MISSING", s ? s->info.width : 0, s ? s->info.height : 0,
			    s ? (int) (s->info.pixelFormat >> 24 & 0xff) : '?', s ? (int) (s->info.pixelFormat >> 16 & 0xff) : '?',
			    s ? (int) (s->info.pixelFormat >> 8 & 0xff) : '?', s ? (int) (s->info.pixelFormat & 0xff) : '?',
			    src[0], src[1], src[2], src[3], dst[0], dst[1], dst[2], dst[3], set);
		}
		if (s == NULL) {
			continue;
		}
		if (s->info.bytesPerElement == 4 && s->info.planeCount == 0 && fOver) {
			/* fb_yuv: how much of this layer lets the video through, row by row, for the first swaps with one */
			static unsigned profiled;

			if (profiled < 3 && s->info.height != 0 &&
			    s->holds((uint64_t) (s->info.height - 1) * s->info.bytesPerRow, (uint64_t) s->info.width * 4)) {
				char line[512];
				size_t n = 0;
				IOMemoryMap * profPxMap = NULL;
				const uint8_t * px = MiniIOSurfaceMapPixels(s, &profPxMap);

				profiled++;
				for (uint32_t y = 0; px != NULL && y < s->info.height && n + 16 < sizeof(line); y += s->info.height >= 24 ? s->info.height / 24 : 1) {
					const uint32_t * row = (const uint32_t *) (px + (size_t) y * s->info.bytesPerRow);
					uint32_t clear = 0, solid = 0;

					for (uint32_t x = 0; x < s->info.width; x += 8) {
						uint32_t a = s->info.pixelFormat == FOURCC('l', '1', '0', 'r') ? ((row[x] >> 30) & 3u) * 85u : row[x] >> 24;
						clear += a == 0;
						solid += a == 255;
					}
					n += (size_t) snprintf(line + n, sizeof(line) - n, " %u:%u/%u", y, clear, solid);
				}
				OSSafeReleaseNULL(profPxMap);
				IOLog("MiniIOMobileFramebuffer: fb_yuv: layer %u over the video (%ux%u), row: clear/opaque of every 8th pixel:%s\n",
				    layer, s->info.width, s->info.height, line);
			}
		}
		if (s->info.bytesPerElement == 4 && s->info.planeCount == 0) {
			if (!fGraphics) {
				/* the first picture: the kernel's text console must stop drawing over it */
				fGraphics = true;
				PE_initialize_console(NULL, kPEGraphicsMode);
				PE_initialize_console(NULL, kPEReleaseScreen);
			}
			OSIncrementAtomic((volatile SInt32 *) &s->shownReading);
			(void) MiniIOSurfaceDrawn(s, SWAP_GPU_MS);
			MiniIOSurfaceSyncForCPU(s);
			drawLayer(s, src, dst);
			OSDecrementAtomic((volatile SInt32 *) &s->shownReading);
			/*
			 * Every layer above goes over this one by its alpha (premultiplied), as the display's planes do: the window
			 * server leaves a hole in its frame where the layer below shows through. Copied as it was, the frame put
			 * black where Maps' map was.
			 */
			fOver = true;
			if (layer == 0) {
				recorded = s;   /* (recorded once the frame is in the panel's memory: see below) */
			}
		}
	}
	}       /* (scanned == NULL) */
	composed = mach_absolute_time();
	if (scanned == NULL) {
		copyBackBuffer();
	}
	if (fComposing) {
		fBackBuffer = NULL;
		fComposing = false;
	}
	if (!fFlipQuiescing) {
		if (scanned != NULL) {
			flipShowSurface(scanned, scannedAt);
		} else if (flipTo != FLIP_NONE) {
			flipShow(flipTo);
		}
	}
	if (fScanTarget != 0) {
		uint64_t up = usToAbs(500), down = usToAbs(100), floor = usToAbs(1000), ceiling = usToAbs(8000);

		fStatScanFrames++;
		if (fScanLate != 0) {
			fStatScanLate++;
			fScanCleanFrames = 0;
			fScanLead = fScanLead + up < ceiling ? fScanLead + up : ceiling;
		} else if (++fScanCleanFrames >= (hakios_display_scan_video() ? 10u : 60u)) {
			fScanCleanFrames = 0;
			fScanLead = fScanLead > floor + down ? fScanLead - down : floor;
		}
		scanObserve();
	}
	drawn = mach_absolute_time();
	if (recorded != NULL) {
		record(recorded);
	}
	fSwapsShown++;
	if (gTouchLat) {
		hakios_tl("tl: v %u ready %llu shown %llu done %llu composed %llu target %llu late %u lead %llu\n",
		    swapWord(swap, SWAP_ID), micros(ready), micros(shown), micros(drawn), micros(composed),
		    fScanTarget != 0 ? micros(fScanTarget) : 0, fScanLate, micros(fScanLead));
	}
	if (layers != fLayersShown) {
		printf("MiniIOMobileFramebuffer: swap #%u: surfaces in layers 0x%x now (0x%x before): %u %u %u %u\n", fSwapsShown, layers,
		    fLayersShown, swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)), swapWord(swap, SWAP_SURFACE(2)),
		    swapWord(swap, SWAP_SURFACE(3)));
		fLayersShown = layers;
	}

	/* every five seconds in which something was drawn: how many frames, and what each cost here */
	fStatFrames++;
	fStatDrawing += mach_absolute_time() - drawBegan;
	if (fStatSince == 0) {
		fStatSince = began;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - fStatSince, &nanos);
	if (nanos >= 5 * NSEC_PER_SEC) {
		uint64_t drawing, waiting, beat;
		unsigned different;

		absolutetime_to_nanoseconds(fStatDrawing, &drawing);
		absolutetime_to_nanoseconds(fStatWaiting, &waiting);
		absolutetime_to_nanoseconds(fStatBeatWait, &beat);
		IOLog("MiniIOMobileFramebuffer: %u frames in %llu ms (%llu a second), %llu us each in the driver, after %llu us "
		    "waiting for the GPU and, %u of them, %llu us for the next refresh; %u swaps waited for the frame before, "
		    "%u gave up; %u swaps came a refresh late themselves\n", fStatFrames, nanos / NSEC_PER_MSEC,
		    fStatFrames * NSEC_PER_SEC / nanos, drawing / fStatFrames / NSEC_PER_USEC,
		    waiting / fStatFrames / NSEC_PER_USEC, fStatOnBeat, fStatOnBeat ? beat / fStatOnBeat / NSEC_PER_USEC : 0,
		    fStatHeld, fStatLost, fStatSwapsLate);
		IOLog("MiniIOMobileFramebuffer: %u swaps came before the GPU work of their surface, %u of them shown without it\n",
		    fStatStale, fStatStaleShown);
		if (fFlipCount != 0) {
			IOLog("MiniIOMobileFramebuffer: flipping: %u frames shown by address, %u of them the window server's surfaces as they are "
			    "(scanout); %u flushes not taken in 25 ms; %u underruns\n", fStatFlips, fStatScanned, fStatFlushLate, fStatUnderruns);
			fStatFlips = fStatFlipsOver = fStatUnderruns = fStatScanned = fStatFlushLate = 0;
		}
		if (surfaces[0] != NULL) {
			IOLog("MiniIOMobileFramebuffer: the last swap's surface %u: its last GPU submission %u (0: none ever named it)\n",
			    surfaces[0]->sid, os_atomic_load(&surfaces[0]->drawn, acquire));
		}
		fStatSwapsLate = fStatStale = fStatStaleShown = 0;
		/*
		 * The last swap as it came, every five seconds rather than for the first eight: the
		 * first ones are lost from a long run's log, and with CoreAnimation's GPU renderer the
		 * panel stayed on the loader's picture through hundreds of swaps that each cost 0 us
		 * here -- swaps with no surface in them, or with one not found. The words of the header
		 * that are not zero, offset:value, for what the window server put where.
		 */
		{
			char words[400];
			unsigned at = 0;

			for (unsigned off = 0; off < 0x110 && at < sizeof(words) - 24; off += 4) {
				uint32_t w = swapWord(swap, off);

				if (w != 0) {
					at += (unsigned) snprintf(words + at, sizeof(words) - at, " %x:%x", off, w);
				}
			}
			words[at] = '\0';
			IOLog("MiniIOMobileFramebuffer: the last swap: surfaces %u %u %u %u (found %d %d %d %d); words%s\n",
			    swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)), swapWord(swap, SWAP_SURFACE(2)),
			    swapWord(swap, SWAP_SURFACE(3)), surfaces[0] != NULL, surfaces[1] != NULL, surfaces[2] != NULL,
			    surfaces[3] != NULL, words);
		}
		for (different = 0; different < 8 && fStatSurfaces[different] != 0; different++) {
		}
		if (different == 8 && fStatFrames > 8) {
			uint32_t made, freed, again;
			uint64_t making, freeing;

			/* (CoreAnimation has made itself a new surface for every frame: see "the frames' surfaces" above) */
			MiniIOSurfaceCost(&made, &making, &freed, &freeing, &again);
			IOLog("MiniIOMobileFramebuffer: the frames came in surfaces %u, %u, %u, %u, %u and on, none twice; in that time "
			    "%u surfaces of all kinds were made, in %llu us each (%u of them of memory kept from one before), and %u "
			    "freed, in %llu us each\n", fStatSurfaces[0], fStatSurfaces[1], fStatSurfaces[2], fStatSurfaces[3],
			    fStatSurfaces[4], made, making, again, freed, freeing);
		}
		bzero(fStatSurfaces, sizeof(fStatSurfaces));
		fStatHeld = fStatLost = fStatOnBeat = 0;
		fStatWaiting = fStatBeatWait = 0;
		reportFrameTimes();
		if (fDiff) {
			IOLog("MiniIOMobileFramebuffer: %llu pixels of the panel changed a frame, all within %u,%u to %u,%u\n",
			    fDiffPixels / fStatFrames, fDiffLeft, fDiffTop, fDiffRight, fDiffBottom);
			fDiffPixels = 0;
			fDiffLeft = fDiffTop = ~0u;
			fDiffRight = fDiffBottom = 0;
		}
		fStatFrames = 0;
		fStatDrawing = 0;
		fStatSince = 0;
	}
	IOLockUnlock(fLock);
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

class IOMobileFramebufferUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(IOMobileFramebufferUserClient);

	task_t                  fTask;
	IOMobileFramebuffer *   fOwner;
	IOLock *                fLock;
	mach_port_t             fPorts[kFBNotifyTypes];
	mach_vm_address_t       fCallbacks[kFBNotifyTypes];
	io_user_reference_t     fRefcons[kFBNotifyTypes];
	thread_call_t           fVSyncCall;
	uint64_t                fVSyncCount;
	uint64_t                fVSyncTime;             /* when the refresh being waited for is due */
	bool                    fVSyncRunning;
	bool                    fVSyncPaused;           /* paused while backlight is off; re-armed immediately on wake */
	bool                    fClosed;
	IOMobileFramebufferUserClient * fVSyncNext;

	static void vsyncFired(thread_call_param_t self, thread_call_param_t unused);
	void vsync(void);
	void armVSync(void);
	bool registerVSyncClient(void);
	void unregisterVSyncClient(void);

public:
	static void resumeAllVSyncOnWake(void);
	void resumeVSyncOnWake(void);
	virtual bool initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
private:
	IOReturn method(uint32_t selector, IOExternalMethodArguments * args);
};

OSDefineMetaClassAndStructors(IOMobileFramebufferUserClient, IOUserClient);

/* Lock order: gVSyncClientsLock -> client->fLock (never reverse). */
static IOLock * gVSyncClientsLock;
static IOMobileFramebufferUserClient * gVSyncClients;

static IOLock *
vsyncClientsLock(void)
{
	IOLock * lock = __atomic_load_n(&gVSyncClientsLock, __ATOMIC_ACQUIRE);

	if (lock == NULL) {
		IOLock * fresh = IOLockAlloc();

		if (fresh == NULL) {
			return NULL;
		}
		if (!OSCompareAndSwapPtr(NULL, fresh, (void * volatile *) &gVSyncClientsLock)) {
			IOLockFree(fresh);
			lock = __atomic_load_n(&gVSyncClientsLock, __ATOMIC_ACQUIRE);
		} else {
			lock = fresh;
		}
	}
	return lock;
}

bool
IOMobileFramebufferUserClient::registerVSyncClient(void)
{
	IOLock * lock = vsyncClientsLock();

	if (lock == NULL) {
		return false;
	}
	IOLockLock(lock);
	fVSyncNext = gVSyncClients;
	gVSyncClients = this;
	IOLockUnlock(lock);
	return true;
}

void
IOMobileFramebufferUserClient::unregisterVSyncClient(void)
{
	IOLock * lock = __atomic_load_n(&gVSyncClientsLock, __ATOMIC_ACQUIRE);

	if (lock == NULL) {
		return;
	}
	IOLockLock(lock);
	for (IOMobileFramebufferUserClient ** pp = &gVSyncClients; *pp != NULL; pp = &(*pp)->fVSyncNext) {
		if (*pp == this) {
			*pp = fVSyncNext;
			fVSyncNext = NULL;
			break;
		}
	}
	IOLockUnlock(lock);
}

void
IOMobileFramebufferUserClient::resumeVSyncOnWake(void)
{
	if (fLock == NULL) {
		return;
	}
	IOLockLock(fLock);
	if (!fClosed && fVSyncPaused && !fVSyncRunning &&
	    fCallbacks[kFBNotifyVSync] != 0 && fPorts[kFBNotifyVSync] != NULL) {
		fVSyncPaused = false;
		fVSyncRunning = true;
		fVSyncTime = 0;
		armVSync();
	}
	IOLockUnlock(fLock);
}

void
IOMobileFramebufferUserClient::resumeAllVSyncOnWake(void)
{
	IOLock * lock = __atomic_load_n(&gVSyncClientsLock, __ATOMIC_ACQUIRE);

	if (lock == NULL) {
		return;
	}
	IOLockLock(lock);
	for (IOMobileFramebufferUserClient * c = gVSyncClients; c != NULL; c = c->fVSyncNext) {
		c->resumeVSyncOnWake();
	}
	IOLockUnlock(lock);
}

extern "C" void
hakios_display_backlight_changed(bool off)
{
	if (!off) {
		IOMobileFramebufferUserClient::resumeAllVSyncOnWake();
	}
}

bool
IOMobileFramebufferUserClient::initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) {
		return false;
	}
	/*
	 * (held, not only named: the send rights it makes go into this task's space. A program that hands its connection to
	 * another and exits is gone before the connection is, and the other's calls must not find a task that has been freed)
	 */
	fTask = owningTask;
	task_reference(fTask);
	{
		char procname[32] = "?";
		proc_selfname(procname, sizeof(procname));
		IOLog("MiniIOMobileFramebuffer: opened by %s[%d], type %u\n", procname, proc_selfpid(), (unsigned) type);
	}
	return true;
}

bool
IOMobileFramebufferUserClient::start(IOService * provider)
{
	fOwner = OSDynamicCast(IOMobileFramebuffer, provider);
	if (fOwner == NULL || !IOUserClient::start(provider)) {
		return false;
	}
	fLock = IOLockAlloc();
	fVSyncCall = thread_call_allocate(&IOMobileFramebufferUserClient::vsyncFired, this);
	if (fLock == NULL || fVSyncCall == NULL) {
		return false;
	}
	if (!registerVSyncClient()) {
		return false;
	}
	return true;
}

IOReturn
IOMobileFramebufferUserClient::clientClose(void)
{
	if (fLock != NULL) {
		IOLockLock(fLock);
		fClosed = true;
		fVSyncPaused = false;
		IOLockUnlock(fLock);
	}
	unregisterVSyncClient();
	if (fVSyncCall != NULL) {
		thread_call_cancel_wait(fVSyncCall);
	}
	if (!isInactive()) {
		terminate();
	}
	return kIOReturnSuccess;
}

void
IOMobileFramebufferUserClient::free(void)
{
	unregisterVSyncClient();
	if (fVSyncCall != NULL) {
		thread_call_cancel_wait(fVSyncCall);
		thread_call_free(fVSyncCall);
		fVSyncCall = NULL;
	}
	for (unsigned i = 0; i < kFBNotifyTypes; i++) {
		if (fPorts[i] != NULL) {
			releaseNotificationPort(fPorts[i]);
			fPorts[i] = NULL;
		}
	}
	if (fLock != NULL) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	if (fTask != NULL) {
		task_deallocate(fTask);
		fTask = NULL;
	}
	IOUserClient::free();
}

IOReturn
IOMobileFramebufferUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
	mach_port_t old;

	IOLog("MiniIOMobileFramebuffer: notification port for type %u\n", (unsigned) type);
	if (type >= kFBNotifyTypes) {
		return kIOReturnBadArgument;
	}
	IOLockLock(fLock);
	old = fPorts[type];
	fPorts[type] = port;
	if (type == kFBNotifyVSync && port != NULL && fCallbacks[type] != 0 && !fVSyncRunning && !fClosed) {
		/* (the refreshes asked for before there was a port to send them to stopped at the first: started again) */
		fVSyncRunning = true;
		armVSync();
	}
	IOLockUnlock(fLock);
	if (old != NULL) {
		releaseNotificationPort(old);
	}
	return kIOReturnSuccess;
}

void
IOMobileFramebufferUserClient::vsyncFired(thread_call_param_t self, thread_call_param_t unused)
{
	((IOMobileFramebufferUserClient *) self)->vsync();
}

/* With the lock held. */
void
IOMobileFramebufferUserClient::armVSync(void)
{
	uint64_t period, now = mach_absolute_time();

	/* one refresh after the last, not after whenever we got round to this: the rate does not drift */
	if (gPanel.ok) {
		/*
		 * The panel's own refresh: the next of its readouts to begin, at least half a refresh after
		 * the one told last (none twice, and none left out for a timer that ran late)
		 */
		scanObserve();
		period = gPanel.period;
		if (gPanel.ok) {
			uint64_t next = scanNextStart(now + usToAbs(500));

			if (fVSyncTime != 0 && next < fVSyncTime + period / 2) {
				next += period;
			}
			fVSyncTime = next;
			thread_call_enter_delayed(fVSyncCall, fVSyncTime);
			return;
		}
	}
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &period);
	fVSyncTime += period;
	if (fVSyncTime <= now || fVSyncTime > now + 2 * period) {
		fVSyncTime = now + period;
	}
	thread_call_enter_delayed(fVSyncCall, fVSyncTime);
}

/*
 * One refresh: tell the client, which gets three 64-bit numbers as six 32-bit halves --
 * the time of this refresh, the same again (the time it was presented), and a counter.
 */
void
IOMobileFramebufferUserClient::vsync(void)
{
	OSAsyncReference64 ref;
	io_user_reference_t args[6];
	uint64_t now;
	bool send = false;

	IOLockLock(fLock);
	now = fVSyncTime;
	if (fClosed || fCallbacks[kFBNotifyVSync] == 0 || fPorts[kFBNotifyVSync] == NULL) {
		fVSyncRunning = false;
		fVSyncPaused = false;
	} else if (hakios_backlight_is_off != NULL && hakios_backlight_is_off()) {
		/*
		 * Display is off: pause vsync Mach IPC notifications to avoid 120 Hz backboardd wakeups.
		 * Checked under fLock so bl_set_off(false) -> hakios_display_backlight_changed(false)
		 * cannot race past us and leave vsync paused after screen wake.
		 */
		fVSyncRunning = false;
		fVSyncPaused = true;
	} else {
		fVSyncPaused = false;
		fVSyncCount++;
		setAsyncReference64(ref, fPorts[kFBNotifyVSync], fCallbacks[kFBNotifyVSync], fRefcons[kFBNotifyVSync], fTask);
		args[0] = (uint32_t) now;
		args[1] = now >> 32;
		args[2] = (uint32_t) now;
		args[3] = now >> 32;
		args[4] = (uint32_t) fVSyncCount;
		args[5] = fVSyncCount >> 32;
		send = true;
		armVSync();
		/*
		 * sent with the lock held: registerNotificationPort() swaps the port under it and lets the old one go after, and
		 * a send after the lock was let go could be to a port freed meanwhile. (The send drops rather than waits: it does
		 * not hold the lock for long.)
		 */
		sendAsyncResult64WithOptions(ref, kIOReturnSuccess, args, 6, kIOUserNotifyOptionCanDrop);
	}
	IOLockUnlock(fLock);
	if (send) {
		uint64_t late;

		absolutetime_to_nanoseconds(mach_absolute_time() - now, &late);
		if (gTouchLat && late > NSEC_PER_MSEC) {
			/* tl: y COUNT due DUE late US: a refresh told to the window server over a millisecond late */
			hakios_tl("tl: y %llu due %llu late %llu\n", fVSyncCount, micros(now), late / NSEC_PER_USEC);
		}
	} else if (gTouchLat) {
		hakios_tl("tl: Y off at %llu\n", micros(mach_absolute_time()));
	}
}

/*
 * A call made asynchronously hands over a send right to its wake port, which is the driver's once the call succeeds
 * (MIG takes it back only on an error). None of these calls keeps it -- the answers go to the notification ports -- so it
 * is given back here, or every such call would leave a port behind for good.
 */
IOReturn
IOMobileFramebufferUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	IOReturn result;

	/*
	 * (closed: its program is gone, or let go of it. Whoever else has the connection still -- it was handed on -- is not
	 * served in its place: the answers would be made in the space of the task that opened it)
	 */
	IOLockLock(fLock);
	result = fClosed ? kIOReturnNotOpen : kIOReturnSuccess;
	IOLockUnlock(fLock);
	if (result == kIOReturnSuccess) {
		result = method(selector, args);
	}

	(void) dispatch;
	(void) target;
	(void) reference;
	if (result == kIOReturnSuccess && args->asyncWakePort != MACH_PORT_NULL) {
		releaseAsyncReference64(args->asyncReference);
	}
	return result;
}

IOReturn
IOMobileFramebufferUserClient::method(uint32_t selector, IOExternalMethodArguments * args)
{
	const uint64_t * in = args->scalarInput;
	uint64_t * out = args->scalarOutput;
	MiniIOSurface * s;

	if (selector < 128 && gFBCalls[selector] < gFBTrace) {
		char procname[32] = "?";

		gFBCalls[selector]++;
		proc_selfname(procname, sizeof(procname));
		/* printf and not IOLog: both reach the kernel's log, which the loader brings back from the
		 * phone, and only printf reaches a serial console -- QEMU's, where these lines are how one
		 * sees whether the window server swaps at all */
		printf("MiniIOMobileFramebuffer: %s[%d] selector %u (scalars %u in [0x%llx 0x%llx 0x%llx 0x%llx], %u out; "
		    "structure %u in, %u out)\n", procname, proc_selfpid(), selector, args->scalarInputCount,
		    args->scalarInputCount > 0 ? in[0] : 0, args->scalarInputCount > 1 ? in[1] : 0,
		    args->scalarInputCount > 2 ? in[2] : 0, args->scalarInputCount > 3 ? in[3] : 0, args->scalarOutputCount,
		    args->structureInputSize, args->structureOutputSize);
	}

	switch (selector) {
	case kFBMethodGetDisplaySize:                   /* out: width, height */
		if (args->scalarOutputCount < 2) {
			return kIOReturnBadArgument;
		}
		out[0] = fOwner->fWidth;
		out[1] = fOwner->fHeight;
		args->scalarOutputCount = 2;
		return kIOReturnSuccess;

	case kFBMethodGetID:
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodGetDotPitch:                      /* out: pixels per inch */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = kFBDotsPerInch * fOwner->fWidth / kFBDefaultWidth;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodGetLayerDefaultSurface:           /* in: size wanted (or 0, 0); out: a send right for the surface */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		s = fOwner->defaultSurface();
		if (s == NULL) {
			return kIOReturnNoMemory;
		}
		out[0] = MiniIOSurfaceMakeSendRight(fTask, s);
		args->scalarOutputCount = 1;
		return out[0] != 0 ? kIOReturnSuccess : kIOReturnNoMemory;

	case kFBMethodSwapBegin:                        /* out: the number of the new swap */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = OSIncrementAtomic(&fOwner->fSwapID) + 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodSwapEnd:
		if (args->structureInput == NULL || args->structureInputSize < SWAP_SIZE) {
			IOLog("MiniIOMobileFramebuffer: swap request of %u bytes, expected %u\n", args->structureInputSize, SWAP_SIZE);
			return kIOReturnBadArgument;
		}
		if (args->structureInputSize >= SWAP26_SIZE) {
			/*
			 * Darwin 26's request (0x588 bytes) is Darwin 16.5's with 0x48 bytes more ahead of the swap's own
			 * fields: the ID, the layers' surfaces, source rectangles, flags, destination rectangles and the
			 * masks of the layers set and cleared all sit 0x48 further on (kern_SwapBegin/SwapSetLayer in
			 * IOMobileFramebuffer.framework). Seen from there it is the old one.
			 */
			uint8_t old[SWAP_SIZE];

			memcpy(old, (const uint8_t *) args->structureInput + SWAP26_SHIFT, SWAP_SIZE);
			fOwner->present(old);
			return kIOReturnSuccess;
		}
		fOwner->present((const uint8_t *) args->structureInput);
		return kIOReturnSuccess;

	case kFBMethodSwapWait:                         /* a swap is on the screen as soon as it is made */
		if (gTouchLat) {
			hakios_tl("tl: w %llu %#llx %#llx at %llu\n", args->scalarInputCount > 0 ? in[0] : 0,
			    args->scalarInputCount > 1 ? in[1] : 0, args->scalarInputCount > 2 ? in[2] : 0, micros(mach_absolute_time()));
		}
		return kIOReturnSuccess;
	case kFBMethodSwapSignal:
	case kFBMethodSwapCancel:
	case kFBMethodSwapCancelAll:
	case kFBMethodRequestPowerChange:
	case kFBMethodChangeFrameInfo:
		return kIOReturnSuccess;

	case kFBMethodNotifications:                    /* in: callback (0 = off), its argument, type, 0 */
		if (args->scalarInputCount < 3 || in[2] >= kFBNotifyTypes) {
			return kIOReturnBadArgument;
		}
		IOLockLock(fLock);
		fCallbacks[in[2]] = in[0];
		fRefcons[in[2]] = in[1];
		if (in[2] == kFBNotifyVSync && gTouchLat) {
			hakios_tl("tl: Y %s at %llu\n", in[0] != 0 ? (fVSyncRunning ? "on-running" : "on") : "asked-off",
			    micros(mach_absolute_time()));
		}
		if (in[2] == kFBNotifyVSync && in[0] != 0 && !fVSyncRunning && !fClosed) {
			fVSyncRunning = true;
			armVSync();
		}
		IOLockUnlock(fLock);
		return kIOReturnSuccess;

	case kFBMethodSupportedFrameInfo:               /* in: type; out: how many, and their tags: none */
		if (args->scalarOutputCount >= 1) {
			out[0] = 0;
			args->scalarOutputCount = 1;
		}
		if (args->structureOutput != NULL) {
			bzero(args->structureOutput, args->structureOutputSize);
		}
		return kIOReturnSuccess;

	case kFBMethodGetBlock:                         /* in: which block; out: its bytes */
		if (args->structureOutput == NULL) {
			return kIOReturnBadArgument;
		}
		bzero(args->structureOutput, args->structureOutputSize);
		if (args->scalarInputCount >= 1 && in[0] == 0x40 && args->structureOutputSize >= 12) {
			/* the current mode: its colour and timing identifiers */
			uint32_t ids[2] = { kFBColorID, kFBTimingID };

			memcpy((uint8_t *) args->structureOutput + 4, ids, sizeof(ids));
		}
		return kIOReturnSuccess;

	case kFBMethodSetMatrix:                        /* in: 9; the nine numbers (Night Shift, True Tone: board/colour_core.h) */
		if (args->scalarInputCount >= 1 && in[0] == 9 && args->structureInput != NULL &&
		    args->structureInputSize == 9 * sizeof(int64_t)) {
			int64_t matrix[9];

			memcpy(matrix, args->structureInput, sizeof(matrix));
			(void) hakios_display_colour(matrix);
		}
		return kIOReturnSuccess;

	case kFBMethodGetCurrentAbsoluteTime:
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = mach_absolute_time();
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodIsMainDisplay:                    /* IOMobileFramebufferIsMainDisplay: out: 1 (disp0 is main) */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodGetDigitalOutState:               /* IOMobileFramebufferGetDigitalOutState: out: 0 (internal panel) */
	case kFBMethodGetColorRemapMode:                /* IOMobileFramebufferGetColorRemapMode: out: 0 (normal) */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = 0;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodSetDebugFlags:                    /* IOMobileFramebufferSetDebugFlags: in: mask, value; out: prev (0) */
		if (args->scalarInputCount < 2) {
			return kIOReturnBadArgument;
		}
		if (args->scalarOutputCount >= 1) {
			out[0] = 0;
			args->scalarOutputCount = 1;
		}
		return kIOReturnSuccess;

	case kFBMethodSetDisplayDevice:                 /* IOMobileFramebufferSetDisplayDevice: in: device (0 = primary) */
	case kFBMethodSetVideoPowerSavings:             /* IOMobileFramebufferEnableDisableVideoPowerSavings: in: enable */
	case kFBMethodBindDisplay:                      /* IOMobileFramebufferOpenByName: in: displayID */
		if (args->scalarInputCount < 1) {
			return kIOReturnBadArgument;
		}
		return kIOReturnSuccess;

	case kFBMethodSetBrightnessCorrection:          /* IOMobileFramebufferSetBrightnessCorrection: in: correction, displayID */
		if (args->scalarInputCount < 2) {
			return kIOReturnBadArgument;
		}
		return kIOReturnSuccess;

	case kFBMethodSetGammaTable:                    /* 3084-byte hardware LUT: unsupported */
	case kFBMethodGetGammaTable:                    /* 3084-byte hardware LUT: unsupported (caller frees buffer on error) */
	case kFBMethodGetDisplayArea:                   /* 8-byte struct output: unsupported rather than guessing layout */
	case kFBMethodSetParameter:                     /* Tritium/VRR/panel calibration parameters: unsupported */
	case kFBMethodSetContrast:                      /* 4-byte float contrast LUT helper: unsupported */
		return kIOReturnUnsupported;

	default:
		break;
	}

	if (selector < 128 && !(gFBLogged[selector / 64] & (1ULL << (selector % 64)))) {
		gFBLogged[selector / 64] |= 1ULL << (selector % 64);
		IOLog("MiniIOMobileFramebuffer: selector %u not implemented (scalars %u in [0x%llx 0x%llx 0x%llx], %u out; "
		    "structure %u in, %u out)\n", selector, args->scalarInputCount, args->scalarInputCount > 0 ? in[0] : 0,
		    args->scalarInputCount > 1 ? in[1] : 0, args->scalarInputCount > 2 ? in[2] : 0, args->scalarOutputCount,
		    args->structureInputSize, args->structureOutputSize);
	}
	/* a request that only sets something is accepted; one that wants an answer gets zeros */
	if (args->scalarOutputCount != 0) {
		bzero(out, args->scalarOutputCount * sizeof(out[0]));
	}
	if (args->structureOutput != NULL && args->structureOutputSize != 0) {
		bzero(args->structureOutput, args->structureOutputSize);
	}
	return kIOReturnSuccess;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

/*
 * IOMobileFramebuffer.framework counts the displays it should wait for by looking for
 * children of /arm-io in the device tree whose device_type is "display-subsystem".
 */
static void
publishDisplayNode(void)
{
	IORegistryEntry * armio = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
	IORegistryEntry * node;
	OSDictionary * props;
	OSData * data;

	if (armio == NULL) {
		IOLog("MiniIOMobileFramebuffer: no /arm-io in the device tree\n");
		return;
	}
	node = OSTypeAlloc(IORegistryEntry);
	props = OSDictionary::withCapacity(4);
	if (node != NULL && props != NULL) {
		data = OSData::withBytes("display-subsystem", sizeof("display-subsystem"));
		props->setObject("device_type", data);
		OSSafeReleaseNULL(data);
		data = OSData::withBytes("hakios,framebuffer", sizeof("hakios,framebuffer"));
		props->setObject("compatible", data);
		OSSafeReleaseNULL(data);
		data = OSData::withBytes("disp0", sizeof("disp0"));
		props->setObject("name", data);
		OSSafeReleaseNULL(data);
		if (node->init(props)) {
			node->setName("disp0");
			node->attachToParent(armio, gIODTPlane);
		}
	}
	OSSafeReleaseNULL(props);
	OSSafeReleaseNULL(node);
	armio->release();
}

/*
 * The graphics accelerator. There is none, but CoreAnimation waits half a minute for a
 * service of this class to appear before it looks for a GPU at all (once per process). An
 * accelerator without the properties that name its Metal and OpenGL ES drivers is passed
 * over by both, which leaves CoreAnimation with its software renderer, as before.
 *
 * With boot-arg metal=1 the service names our Metal plug-in from the start: MetalPluginName
 * "HakiosMetal", MetalPluginClassName "HakiosMetalDevice" (components/metal/plugin/plugin/HakiosMetalCA.m, installed as
 * /System/Library/Extensions/HakiosMetal.bundle), and a program that asks Metal for a device gets
 * ours -- CoreAnimation in backboardd among them, which then draws the screen with the GPU. A user
 * process may also remove the two, or put them back as they were (setProperties below): removing
 * them is the way back to the software renderer without a reboot. Without metal=1 (the default)
 * nothing changes: CoreAnimation keeps its software renderer, as in the RAM-only release. See
 * Documentation/metal-glass.md.
 */

/* Metal's step 2 reads exactly these two, in this order, off this service (docs/metal.md 1). */
#define kAcceleratorPluginNameKey      "MetalPluginName"
#define kAcceleratorPluginClassNameKey "MetalPluginClassName"
/* ... and the only values they take here: Arcturus Engine's plug-in (components/metal/plugin).
 * Keep kAcceleratorPluginName as "HakiosMetal" so existing flashed system volumes (/System/Library/Extensions/HakiosMetal.bundle)
 * resolve via /hakios/lib/HakiosMetal.bundle -> ArcturusEngine.bundle and instantiate ArcturusDevice. */
#define kAcceleratorPluginName         "HakiosMetal"
#define kAcceleratorPluginClassName    "ArcturusDevice"
#define kAcceleratorGen8ClassName      "HakiosMetalDevice"

static const char *
acceleratorPluginClassName(void)
{
	return hakios_board_has(HAKIOS_HAS_GPU_GEN8) ? kAcceleratorGen8ClassName : kAcceleratorPluginClassName;
}

static bool gAcceleratorTakesProperties;        /* boot-arg metal=1 */

class IOAcceleratorES : public IOService
{
	OSDeclareDefaultStructors(IOAcceleratorES);

public:
	virtual IOReturn setProperties(OSObject * properties) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(IOAcceleratorES, IOService);

/*
 * Switch Metal's own device discovery on, from user space: IORegistryEntrySetCFProperties() with
 * MetalPluginName and MetalPluginClassName. Metal reads the first (getMetalPluginClassForService,
 * 0x181a39ba4), builds "/System/Library/Extensions/" + it + ".bundle", opens that with NSBundle
 * and takes the class the second names; with the first missing it returns nil before it even
 * reads the second, and that single `cbz` is where the chain breaks on this port today.
 *
 * This method is the only thing that was in the way. IORegistryEntry::setProperties is
 * "return kIOReturnUnsupported" (IORegistryEntry.cpp) and IOService does not override it; the
 * MAC check in front of the call has no policy to ask, because this kernel registers no iokit
 * hook (bsd/kern/kern_minimac.c); and this service carries no property whitelist.
 *
 * Why it is gated on a boot-arg, which is a measured risk and not caution in general
 * (docs/metal.md 10.14): the conditions Metal puts on a device object are asserts, not soft
 * refusals (10.2-10.3). A process that asks Metal and is handed a half-made device does not
 * degrade to another renderer -- it aborts ("Assertion failed: ([self
 * conformsToProtocol:@protocol(MTLDeviceSPI)])", "failed assertion _limits.maxColorAttachments
 * > 0"), and an aborting daemon is restarted by launchd, which is a loop. Published instead at
 * registerService() time, the properties would exist before launchd, backboardd and SpringBoard
 * are born, so each of the three would take the Metal road on its first call, with nobody left
 * to read the log. Behind a boot-arg, a machine that has them is a machine booted on purpose to
 * have them, and the first such boot is meant to be RC=rc.darwin, where launchd is never born.
 *
 * An empty string removes a property rather than setting it. That is the way out of the loop
 * above without a reboot: the properties live only in the registry, so processes started after
 * they are gone go back to the software road.
 *
 * Everything else is refused, and refused whole, before anything is set: every process on the
 * machine can reach this method and the only thing it exists for is this one switch. That goes for
 * the values too: each property is either our plug-in's own name (kAcceleratorPluginName,
 * kAcceleratorPluginClassName) or empty. Metal makes a path of the first, so any other string
 * -- "../../../tmp/x", say -- would have every process that asks Metal for a device afterwards
 * load a bundle of the sender's choosing; compared whole with our name, no "/" or ".." gets by.
 */
IOReturn
IOAcceleratorES::setProperties(OSObject * properties)
{
	OSDictionary * dict = OSDynamicCast(OSDictionary, properties);
	OSCollectionIterator * keys;
	OSObject * next;
	char who[32] = "?";

	if (!gAcceleratorTakesProperties) {
		static unsigned said;

		if (said++ < 4) {
			proc_selfname(who, sizeof(who));
			IOLog("IOAcceleratorES: %s asks to set properties on it; boot-arg arcturus=1 was not given\n", who);
		}
		return kIOReturnUnsupported;
	}
	if (dict == NULL || dict->getCount() == 0) {
		return kIOReturnBadArgument;
	}
	keys = OSCollectionIterator::withCollection(dict);
	if (keys == NULL) {
		return kIOReturnNoMemory;
	}
	proc_selfname(who, sizeof(who));
	while ((next = keys->getNextObject()) != NULL) {
		const OSSymbol * key = OSDynamicCast(OSSymbol, next);

		if (key == NULL || (!key->isEqualTo(kAcceleratorPluginNameKey) &&
		    !key->isEqualTo(kAcceleratorPluginClassNameKey))) {
			IOLog("IOAcceleratorES: refusing what %s sent: only " kAcceleratorPluginNameKey " and "
			    kAcceleratorPluginClassNameKey " are taken here\n", who);
			keys->release();
			return kIOReturnUnsupported;
		}
		OSString * value = OSDynamicCast(OSString, dict->getObject(key));

		if (value == NULL) {
			IOLog("IOAcceleratorES: refusing \"%s\" from %s: ArcturusEngine reads it as a CFString\n",
			    key->getCStringNoCopy(), who);
			keys->release();
			return kIOReturnBadArgument;
		}
		const char * expectedClass = acceleratorPluginClassName();
		if (value->getLength() != 0 && !value->isEqualTo(key->isEqualTo(kAcceleratorPluginNameKey) ?
		    kAcceleratorPluginName : expectedClass)) {
			IOLog("IOAcceleratorES: refusing %s from %s: it is \"%s\" or nothing\n", key->getCStringNoCopy(), who,
			    key->isEqualTo(kAcceleratorPluginNameKey) ? kAcceleratorPluginName : expectedClass);
			keys->release();
			return kIOReturnBadArgument;
		}
	}
	keys->reset();
	while ((next = keys->getNextObject()) != NULL) {
		const OSSymbol * key = OSDynamicCast(OSSymbol, next);
		OSString * value = OSDynamicCast(OSString, dict->getObject(key));

		if (value->getLength() == 0) {
			removeProperty(key);
			IOLog("IOAcceleratorES: %s removed by %s\n", key->getCStringNoCopy(), who);
		} else if (setProperty(key, value)) {
			IOLog("IOAcceleratorES: %s = %s, set by %s\n", key->getCStringNoCopy(),
			    value->getCStringNoCopy(), who);
		} else {
			IOLog("IOAcceleratorES: %s could not be set\n", key->getCStringNoCopy());
			keys->release();
			return kIOReturnNoMemory;
		}
	}
	keys->release();
	return kIOReturnSuccess;
}

static void
publishAccelerator(IOService * provider)
{
	IOAcceleratorES * accelerator = OSTypeAlloc(IOAcceleratorES);
	uint32_t metal = 0;
	bool hasMetal = PE_parse_boot_argn("metal", &metal, sizeof(metal)) && metal != 0;
	bool hasArcturus = !hasMetal && PE_parse_boot_argn("arcturus", &metal, sizeof(metal)) && metal != 0;

	gAcceleratorTakesProperties = hasMetal || hasArcturus;
	if (accelerator != NULL && accelerator->init() && accelerator->attach(provider)) {
		const bool isGen8 = hakios_board_has(HAKIOS_HAS_GPU_GEN8);
		const char * pluginClass = acceleratorPluginClassName();
		accelerator->setName("sgx");
		if (!isGen8) {
			accelerator->setProperty("ArcturusEngineVersion", "2.0-arcturus");
			accelerator->setProperty("ArcturusRenderer", "Adreno 642L Tile-First");
		}
		/* (before registerService: whoever finds the service finds it with them) */
		if (gAcceleratorTakesProperties) {
			accelerator->setProperty(kAcceleratorPluginNameKey, kAcceleratorPluginName);
			accelerator->setProperty(kAcceleratorPluginClassNameKey, pluginClass);
			/* the first line to look for in the log of such a boot */
			if (isGen8) {
				IOLog("IOAcceleratorES: %s=%u: Metal's plug-in is %s (%s, Adreno Gen8); "
				    "user space may remove or restore " kAcceleratorPluginNameKey " and " kAcceleratorPluginClassNameKey "\n",
				    hasArcturus ? "arcturus" : "metal", metal, kAcceleratorPluginName, pluginClass);
			} else {
				IOLog("ArcturusEngine: %s=%u: bound ArcturusDevice via ArcturusEngine.bundle (SM7325 Adreno 642L); "
				    "user space may remove or restore " kAcceleratorPluginNameKey " and " kAcceleratorPluginClassNameKey "\n",
				    hasArcturus ? "arcturus" : "metal", metal);
			}
		}
		accelerator->registerService();
	}
	OSSafeReleaseNULL(accelerator);
}

/*
 * A picture from inside the kernel (the GPU driver's first ones): rows of 32-bit pixels, put at
 * the top left corner of the panel as they are and cut to its size.
 */
extern "C" void
MiniIOMobileFramebufferShow(const uint8_t * pixels, uint32_t width, uint32_t height, uint32_t rowBytes)
{
	static bool graphics = false;
	uint32_t columns = width < vinfo.v_width ? width : (uint32_t) vinfo.v_width;
	uint32_t rows = height < vinfo.v_height ? height : (uint32_t) vinfo.v_height;

	if (vinfo.v_baseaddr == 0 || vinfo.v_depth != 32) {
		return;
	}
	if (!graphics) {
		/* Direct GPU presentation bypasses drawLayer's console handover. */
		graphics = true;
		PE_initialize_console(NULL, kPEGraphicsMode);
		PE_initialize_console(NULL, kPEReleaseScreen);
	}
	for (uint32_t y = 0; y < rows; y++) {
		memcpy((void *) (vinfo.v_baseaddr + (size_t) y * vinfo.v_rowbytes), pixels + (size_t) y * rowBytes,
		    (size_t) columns * 4);
	}
}

/* The panel's size in pixels, as MiniIOMobileFramebufferShow() cuts to it (0 x 0: there is no framebuffer to show on). */
extern "C" void
MiniIOMobileFramebufferPanel(uint32_t * width, uint32_t * height)
{
	bool usable = vinfo.v_baseaddr != 0 && vinfo.v_depth == 32;

	*width = usable ? (uint32_t) vinfo.v_width : 0;
	*height = usable ? (uint32_t) vinfo.v_height : 0;
}

void
MiniIOMobileFramebufferStart(IOService * provider)
{
	IOMobileFramebuffer * fb = OSTypeAlloc(IOMobileFramebuffer);

	if (fb == NULL || !fb->init() || !fb->attach(provider)) {
		OSSafeReleaseNULL(fb);
		return;
	}
	if (fb->start(provider)) {
		publishDisplayNode();
		publishAccelerator(provider);
	} else {
		fb->detach(provider);
	}
	fb->release();
}
