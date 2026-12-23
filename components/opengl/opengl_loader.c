/*
 * Enable OpenGL's loader (the tweak itself, 2026-11-13). Run 1 of the tweak: Geometry Dash died with SIGSEGV 117 ms after
 * its start, inside the tweak loader's dlopen of the tweak -- before a single line was written: in Mesa's own start-up or
 * the tweak's. There are no crash reports on this phone (osanalyticshelper does not run). So the tweak is now this small
 * dylib, linked to nothing of Mesa, which first takes SIGSEGV / SIGBUS / SIGILL / SIGTRAP / SIGABRT -- on a fault it writes
 * the registers and the frame-pointer chain, each address as library + symbol + offset (dladdr) -- and only then opens
 * the real one, /var/jb/usr/lib/EnableOpenGL/EnableOpenGLCore.dylib (EnableOpenGL.c + gl_osmesa.c + Mesa).
 * The handler stays for the game's life (a crash while it draws is said the same way) unless the game puts its own.
 */
#include <dlfcn.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/ucontext.h>
#include <unistd.h>

#define CORE "/hakios/lib/libhakios-openglcore.dylib"

static int log_fd = -1;

static void
say(const char *format, ...)
{
	char line[512];
	va_list ap;
	int n = snprintf(line, sizeof(line), "EnableOpenGL[%s %d]: ", getprogname(), getpid());

	va_start(ap, format);
	if (vsnprintf(line + n, sizeof(line) - (size_t)n, format, ap) >= (int)(sizeof(line) - (size_t)n)) {
		line[sizeof(line) - 2] = '\n';
	}
	va_end(ap);
	(void)!write(log_fd, line, strlen(line));
}

static void
where(const char *what, uint64_t address)
{
	Dl_info info;

	if (address != 0 && dladdr((void *)address, &info) != 0 && info.dli_fname != NULL) {
		const char *file = strrchr(info.dli_fname, '/');

		file = file != NULL ? file + 1 : info.dli_fname;
		if (info.dli_sname != NULL) {
			say("  %s %#llx  %s  %s + %llu\n", what, (unsigned long long)address, file, info.dli_sname,
			    (unsigned long long)(address - (uint64_t)info.dli_saddr));
		} else {
			say("  %s %#llx  %s + %#llx\n", what, (unsigned long long)address, file,
			    (unsigned long long)(address - (uint64_t)info.dli_fbase));
		}
	} else {
		say("  %s %#llx\n", what, (unsigned long long)address);
	}
}

static void
crashed(int signal_number, siginfo_t *info, void *context)
{
	ucontext_t *uc = context;
	uint64_t pc = uc->uc_mcontext->__ss.__pc, lr = uc->uc_mcontext->__ss.__lr, fp = uc->uc_mcontext->__ss.__fp;

	say("CRASH: signal %d (%s), fault address %p\n", signal_number, strsignal(signal_number), info->si_addr);
	where("pc", pc);
	where("lr", lr);
	for (int i = 0; i < 24 && fp != 0 && (fp & 7) == 0 && fp > 0x100000000ULL; i++) {
		uint64_t next = ((uint64_t *)fp)[0], ret = ((uint64_t *)fp)[1];

		where("<-", ret);
		if (next <= fp) {
			break;
		}
		fp = next;
	}
	for (int r = 0; r < 4; r++) {
		say("  x%d %#llx\n", r, (unsigned long long)uc->uc_mcontext->__ss.__x[r]);
	}
	signal(signal_number, SIG_DFL);         /* (back from here, the instruction faults again: the default kills) */
}

__attribute__((constructor)) static void
load(void)
{
	static const int signals[] = { SIGSEGV, SIGBUS, SIGILL, SIGTRAP, SIGABRT };
	struct sigaction action;
	struct stat err, null;
	void *core;

	log_fd = 2;
	if (fstat(2, &err) == 0 && stat("/dev/null", &null) == 0 && S_ISCHR(err.st_mode) && err.st_rdev == null.st_rdev) {
		int console = open("/dev/console", O_WRONLY | O_NOCTTY);

		if (console >= 0) {
			log_fd = console;
		}
	}
	memset(&action, 0, sizeof(action));
	action.sa_sigaction = crashed;
	action.sa_flags = SA_SIGINFO | SA_RESETHAND;
	sigemptyset(&action.sa_mask);
	for (unsigned i = 0; i < sizeof(signals) / sizeof(signals[0]); i++) {
		sigaction(signals[i], &action, NULL);
	}
	say("loader: crash handler in; opening %s\n", CORE);
	if ((core = dlopen(CORE, RTLD_NOW | RTLD_GLOBAL)) == NULL) {
		say("loader: %s\n", dlerror());
		return;
	}
	say("loader: the core is open\n");
}
