/*
 * libhakios-timebase.dylib: 19.2 MHz CoreAudio / CoreHaptics / AVFAudio timebase patcher.
 * Ported from lopro104/hakios_kernel_google_sunfish (components/audio/inject_timebase.c).
 *
 * Apple's audio and haptics code takes the Mach clock to tick at 24 MHz, as every Apple processor's does:
 * CoreHaptics' -[AVHapticPlayer currentMediaTime] is mach_absolute_time() * (1 / 24e6), and CoreAudio,
 * AudioToolbox(Core), AVFAudio, the audio DSP libraries, caulk, PHASE and a few more keep the doubles 24e6
 * and 1/24e6 in their read-only constants. A Qualcomm's counter ticks at 19.2 MHz (mach_timebase_info says
 * so, rightly), so their clock ran at 0.8 of real time: a haptic came 43-57 s late, more the longer the phone
 * had been up.
 *
 * In each program this is inserted into (etc/inject.conf), every image of those libraries gets its two
 * constants -- exact 8-byte doubles, 8-aligned, in its __TEXT __const and __literal8 -- replaced by the real
 * frequency and its inverse, from mach_timebase_info, in a private copy of the page. Nothing is done on a
 * 24 MHz clock.
 */
#include <mach-o/dyld.h>
#include <mach-o/getsect.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static const char *const libraries[] = {
	"CoreAudio", "AudioToolbox", "AudioToolboxCore", "AVFAudio", "CoreHaptics", "AudioDSPGraph",
	"libAudioDSP.dylib", "libAudioDSPCore.dylib", "libEmbeddedSystemAUs.dylib", "caulk", "PHASE",
	"VoiceProcessor", "CoreMIDI", "CMCapture", "AppleMSG", "MSGExternalSync", "TrustedClockingServices",
	"GameControllerServer",
};

static double frequency, inverse;
static unsigned replaced;

static void
say(const char *format, ...)
{
	char line[256];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 1) {
		n = sizeof(line) - 1;
	}
	if (n > 0) {
		write(2, line, (size_t)n);
	}
}

static int
wanted(const char *path)
{
	const char *base = strrchr(path, '/');

	base = base != NULL ? base + 1 : path;
	for (size_t i = 0; i < sizeof(libraries) / sizeof(libraries[0]); i++) {
		if (strcmp(base, libraries[i]) == 0) {
			return 1;
		}
	}
	return 0;
}

static int
put(double *where, double value)
{
	vm_address_t page = (vm_address_t)where & ~(vm_address_t)(vm_page_size - 1), region = page;
	vm_size_t region_size = 0;
	vm_region_basic_info_data_64_t info;
	mach_msg_type_number_t count = VM_REGION_BASIC_INFO_COUNT_64;
	mach_port_t object = MACH_PORT_NULL;

	/* what the page allows now (a page of constants can be a page of code as well): given back after */
	if (vm_region_64(mach_task_self(), &region, &region_size, VM_REGION_BASIC_INFO_64, (vm_region_info_t)&info, &count,
	    &object) != KERN_SUCCESS) {
		return 0;
	}
	if (object != MACH_PORT_NULL) {
		mach_port_deallocate(mach_task_self(), object);
	}
	if (region > page) {
		return 0;
	}
	/* the shared cache's read-only memory: a private writable copy of the page */
	if (vm_protect(mach_task_self(), page, vm_page_size, FALSE, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY) != KERN_SUCCESS) {
		return 0;
	}
	*where = value;
	(void)vm_protect(mach_task_self(), page, vm_page_size, FALSE, info.protection);
	return 1;
}

static void
added(const struct mach_header *header, intptr_t slide)
{
	const struct mach_header_64 *mh = (const struct mach_header_64 *)header;
	unsigned long size = 0;
	uint8_t *text;
	const char *path = NULL;

	for (uint32_t i = 0; i < _dyld_image_count(); i++) {
		if (_dyld_get_image_header(i) == header) {
			path = _dyld_get_image_name(i);
			break;
		}
	}
	if (path == NULL || !wanted(path)) {
		return;
	}
	(void)slide;
	for (int s = 0; s < 2; s++) {
		text = getsectiondata(mh, "__TEXT", s == 0 ? "__const" : "__literal8", &size);
		if (text == NULL) {
			continue;
		}
		for (unsigned long at = ((uintptr_t)text & 7) != 0 ? 8 - ((uintptr_t)text & 7) : 0; at + sizeof(double) <= size;
		    at += sizeof(double)) {
			double *d = (double *)(void *)(text + at), v = *d;

			if (v == 24e6 && put(d, frequency)) {
				replaced++;
			} else if (v == 1.0 / 24e6 && put(d, inverse)) {
				replaced++;
			}
		}
	}
}

__attribute__((constructor)) static void
start(void)
{
	mach_timebase_info_data_t timebase;
	const char *program = getprogname();

	if (mach_timebase_info(&timebase) != KERN_SUCCESS || timebase.numer == 0) {
		return;
	}
	frequency = 1e9 * timebase.denom / timebase.numer;
	if (frequency == 24e6) {
		return;
	}
	inverse = 1.0 / frequency;
	/* called at once for every image already there, and later for every one loaded */
	_dyld_register_func_for_add_image(added);
	say("hakios: %s: the audio libraries' 24 MHz clock made %.0f Hz (%u constants so far)\n", program, frequency, replaced);
}
