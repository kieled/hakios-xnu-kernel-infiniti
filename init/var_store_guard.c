/*
 * The data volume saved when the system shuts down ("slide to power off", or a restart): launchd sends SIGTERM to
 * every process first, and on it this asks the saver (var_store watch, which ignores SIGTERM) for a last save through
 * kern.hakios.var_save -- the handshake the kernel uses on its own way back to the loader -- and waits for it, at most
 * VAR_GUARD_MS, before it lets itself end. A job of the boot's list, beside the saver; nothing without var_store=1.
 *
 *   var_store_guard                         wait for SIGTERM
 *   boot-arg var_store_halt_after=SECS      (a test) after SECS seconds ask launchd to shut the system down, as
 *                                           SpringBoard's power-off does (reboot3, RB_HALT)
 *
 * Linked with libSystem (a signal handler wants its trampoline), where var_store is not.
 */
#include <errno.h>
#include <notify.h>
#include <signal.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <unistd.h>

#define VAR_SAVE_IDLE   1
#define VAR_SAVE_WANTED 2
#define VAR_SAVE_DONE   3
#define VAR_GUARD_MS    50000   /* a save takes ~20 s; the job's ExitTimeOut is 60 (varsave.plist), the kernel waits 55 */

extern int reboot3(uint64_t how, ...);     /* libSystem (libxpc): launchd's own shutdown */

static volatile sig_atomic_t asked;

static void
on_term(int sig)
{
	(void)sig;
	asked = 1;
}

static long
boot_arg(const char *name)
{
	static char args[2048];
	size_t len = sizeof(args) - 1, n = strlen(name);

	if (sysctlbyname("kern.bootargs", args, &len, NULL, 0) != 0) {
		return -1;
	}
	args[len < sizeof(args) ? len : sizeof(args) - 1] = 0;
	for (char *p = args; *p;) {
		while (*p == ' ') {
			p++;
		}
		if (strncmp(p, name, n) == 0 && p[n] == '=') {
			return strtol(p + n + 1, NULL, 0);
		}
		while (*p && *p != ' ') {
			p++;
		}
	}
	return -1;
}

static uint64_t
now_ms(void)
{
	struct timeval tv;

	gettimeofday(&tv, NULL);
	return (uint64_t)tv.tv_sec * 1000 + (uint64_t)tv.tv_usec / 1000;
}

/* a last save asked of var_store and waited for, at most VAR_GUARD_MS: 1 when it is done */
static int
save_now(const char *why)
{
	int value = VAR_SAVE_WANTED, state = 0;
	size_t size = sizeof(state);
	uint64_t t0 = now_ms();

	printf("var_store_guard: %s: asking for a last save\n", why);
	if (sysctlbyname("kern.hakios.var_save", NULL, NULL, &value, sizeof(value)) != 0) {
		printf("var_store_guard: no saver to ask (%s)\n", strerror(errno));
		return 0;
	}
	while (now_ms() - t0 < VAR_GUARD_MS) {
		size = sizeof(state);
		if (sysctlbyname("kern.hakios.var_save", &state, &size, NULL, 0) == 0 && state == VAR_SAVE_DONE) {
			printf("var_store_guard: saved in %llu ms\n", (unsigned long long)(now_ms() - t0));
			return 1;
		}
		usleep(50000);
	}
	printf("var_store_guard: the save did not finish in %d ms\n", VAR_GUARD_MS);
	return 0;
}

/*
 * iOS 27's launchd gives every job the same ~3 s between SIGTERM and SIGKILL at a shutdown, whatever its ExitTimeOut
 * (the Pixel 4a, 2026-11-24: the guard and the saver both killed 3 s into the teardown, nothing saved). So SpringBoard,
 * when it is asked to shut down or restart (libhakios-sb, SBRestartManager), posts VAR_SAVE_NOW and holds the shutdown
 * until VAR_SAVE_DONE_NOTE (or its own limit): the save is done before launchd begins. SpringBoard runs as mobile, the
 * handshake is root's: this guard is the go-between. SIGTERM after such a save: nothing more to do.
 */
#define VAR_SAVE_NOW            "com.hakios.var_save.now"
#define VAR_SAVE_DONE_NOTE      "com.hakios.var_save.done"

int
main(void)
{
	struct sigaction sa;
	long halt_after = boot_arg("var_store_halt_after");
	uint64_t began = now_ms();

	if (boot_arg("var_store") != 1) {
		return 0;
	}
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = on_term;
	sigaction(SIGTERM, &sa, NULL);
	sigaction(SIGHUP, &sa, NULL);
	printf("var_store_guard: the data volume is saved when the system shuts down%s\n",
	    halt_after > 0 ? " (and the system is shut down as a test)" : "");
	int token = -1, check = 0, saved = 0;

	if (notify_register_check(VAR_SAVE_NOW, &token) == NOTIFY_STATUS_OK) {
		(void)notify_check(token, &check);     /* (the first check always says yes) */
	}
	while (!asked) {
		if (token >= 0 && notify_check(token, &check) == NOTIFY_STATUS_OK && check) {
			saved = save_now("SpringBoard shuts the system down");
			notify_post(VAR_SAVE_DONE_NOTE);
		}
		if (halt_after > 0 && now_ms() - began >= (uint64_t)halt_after * 1000) {
			printf("var_store_guard: var_store_halt_after=%ld: asking launchd to shut down (reboot3 RB_HALT)\n", halt_after);
			halt_after = 0;
			if (reboot3(0x8 /* RB_HALT */) != 0) {
				printf("var_store_guard: reboot3: %s\n", strerror(errno));
			}
		}
		usleep(100000);
	}
	if (!saved) {
		(void)save_now("shutting down");
	}
	return 0;
}
