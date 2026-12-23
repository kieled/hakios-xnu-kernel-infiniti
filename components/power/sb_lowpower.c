/*
 * Low Power Mode bridge from SpringBoard to the kernel (built into libhakios-sb.dylib).
 * Ported from melvincarroz/ios-hyper (components/power/sb_lowpower.c).
 *
 * iOS's Low Power Mode switch (Settings > Battery, Control Center) updates the Darwin notification
 * com.apple.system.lowpowermode (state 1 = on, 0 = off). This constructor watches that notification
 * and forwards state changes to sysctl kern.hakios.low_power (drivers/board/thermal.c), which parks
 * prime cores and applies thermal-guard frequency ceilings to CPU/GPU governors.
 */
#include <dispatch/dispatch.h>
#include <fcntl.h>
#include <notify.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <unistd.h>

#define LP_NAME         "com.apple.system.lowpowermode"

static void
lp_say(int on, int error)
{
	char line[120];
	int n = error == 0 ? snprintf(line, sizeof(line), "lowpower: Low Power Mode %s\n", on ? "on" : "off") :
	    snprintf(line, sizeof(line), "lowpower: Low Power Mode %s: the kernel did not take it (errno %d)\n",
	        on ? "on" : "off", error);
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);

	if (fd >= 0) {
		(void)write(fd, line, (size_t)n);
		close(fd);
	}
}

static void
lp_tell(int token)
{
	static int told = -1;
	uint64_t state = 0;
	int on;

	if (notify_get_state(token, &state) != NOTIFY_STATUS_OK) {
		return;
	}
	on = state != 0;
	if (on == told) {
		return;
	}
	told = on;
	lp_say(on, sysctlbyname("kern.hakios.low_power", NULL, NULL, &on, sizeof(on)) == 0 ? 0 : errno);
}

__attribute__((constructor)) static void
lp_start(void)
{
	static int token;

	/* Serial queue so transitions stay ordered and SpringBoard's main thread never blocks. */
	dispatch_queue_t queue = dispatch_queue_create("com.hakios.lowpower", DISPATCH_QUEUE_SERIAL);

	if (notify_register_dispatch(LP_NAME, &token, queue, ^(int t) { lp_tell(t); }) == NOTIFY_STATUS_OK) {
		dispatch_async(queue, ^{ lp_tell(token); });
	}
}
