/*
 * Darwin's side of Bluetooth (drivers/board/bt_host.c), run as a host program: its kernel control
 * com.apple.uart.sk.bluetooth, called as XNU's sockets call it, in front of a controller that keeps what it is sent.
 * Skywalk is a stand-in that never opens a channel (fakekernel/skywalk), so what reaches the controller is what was
 * written to the socket. What is tested: one socket at a time -- a second is refused while one is connected, and the
 * first one's half-written packet is not touched by it; what comes from a socket that is not the connected one is
 * refused, and changes nothing.
 *
 *   bt_host_test SCENARIO      one scenario a process: the file keeps its state in statics
 */
#include <unistd.h>

#include "fakekernel.h"
#include <sys/kern_control.h>
#include <sys/board/bt.h>

extern char log_text[];
static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)
#define WAIT_FOR(cond, ms) do { for (int waited = 0; !(cond) && waited < (ms); waited += 5) usleep(5000); } while (0)

/* an mbuf: the bytes of one write, in one piece */
struct fake_mbuf {
	const uint8_t   *data;
	size_t          length;
};
mbuf_t mbuf_next(mbuf_t m __unused) { return NULL; }
size_t mbuf_len(mbuf_t m) { return m->length; }
void *mbuf_data(mbuf_t m) { return __DECONST(void *, m->data); }
void mbuf_freem(mbuf_t m __unused) { }

void read_random(void *buffer, u_int size) { memset(buffer, 0x5a, size); }

/* the service bluetoothd finds the controller by (iokit/Kernel/BoardBluetooth.cpp): nothing here */
int board_bt_publish(void) { return 0; }
void board_bt_unpublish(void) { }

/* ---- the kernel control, kept as registered, and a socket's calls into it as XNU makes them -------------------- */

static struct kern_ctl_reg registered;

errno_t
ctl_register(struct kern_ctl_reg *reg, kern_ctl_ref *ref)
{
	registered = *reg;
	*ref = &registered;
	return 0;
}

errno_t ctl_deregister(kern_ctl_ref ref __unused) { return 0; }

/* a socket of UNIT connects: 0 or the control's errno -- and, refused, its disconnect called all the same, with its own
 * unit (XNU's ctl_connect does so) */
static errno_t
connect_unit(u_int32_t unit)
{
	struct sockaddr_ctl address = { .sc_len = sizeof(address), .sc_unit = unit };
	void *context = NULL;
	errno_t error = registered.ctl_connect(&registered, &address, &context);

	if (error != 0) {
		(void)registered.ctl_disconnect(&registered, unit, context);
	}
	return error;
}

static errno_t disconnect_unit(u_int32_t unit) { return registered.ctl_disconnect(&registered, unit, NULL); }

static errno_t
write_unit(u_int32_t unit, const uint8_t *bytes, size_t length)
{
	struct fake_mbuf m = { bytes, length };

	return registered.ctl_send(&registered, unit, NULL, &m, 0);
}

/* ---- the controller: what it is sent, kept; it says nothing ------------------------------------------------- */

static pthread_mutex_t sent_lock = PTHREAD_MUTEX_INITIALIZER;
static uint8_t sent_bytes[1024];
static volatile unsigned sent_length, sent_packets;
static volatile bool slow_send_active;
static volatile bool slow_send_entered;
static volatile bool slow_send_release;

static int
controller_send(const uint8_t *h4, unsigned length)
{
	if (__atomic_load_n(&slow_send_active, __ATOMIC_ACQUIRE)) {
		__atomic_store_n(&slow_send_entered, true, __ATOMIC_RELEASE);
		for (unsigned i = 0; i < 600 && !__atomic_load_n(&slow_send_release, __ATOMIC_ACQUIRE); i++) {
			usleep(5000);
		}
	}
	pthread_mutex_lock(&sent_lock);
	if (length <= sizeof(sent_bytes) - sent_length) {
		memcpy(sent_bytes + sent_length, h4, length);
		sent_length += length;
	}
	sent_packets++;
	pthread_mutex_unlock(&sent_lock);
	return 0;
}

static volatile bool rx_kicked;
static volatile unsigned kick_count;
static unsigned kts_calls, fail_kts_at;

static void
controller_kick(void)
{
	__atomic_fetch_add(&kick_count, 1, __ATOMIC_RELAXED);
	__atomic_store_n(&rx_kicked, true, __ATOMIC_RELEASE);
}

static int
controller_receive(uint8_t *h4 __unused, unsigned room __unused, unsigned wait_ms)
{
	for (unsigned slept = 0; slept < wait_ms; slept += 5) {
		if (__atomic_exchange_n(&rx_kicked, false, __ATOMIC_ACQ_REL)) {
			return 0;
		}
		usleep(5000);
	}
	return 0;
}

static kern_return_t
test_kernel_thread_start(thread_continue_t fn, void *arg, thread_t *thread)
{
	if (++kts_calls == fail_kts_at) {
		*thread = NULL;
		return KERN_FAILURE;
	}
	return kernel_thread_start(fn, arg, thread);
}

static bool test_irqs_enabled = true;

static const struct board_bt_controller controller_model = { "the model", controller_send, controller_receive, NULL };
static const struct board_bt_controller controller_model_irq = {
	"the model (irq)", controller_send, controller_receive, controller_kick
};

/* (statics of the file under test are the test's to read) */
#define ml_get_interrupts_enabled() test_irqs_enabled
#define kernel_thread_start test_kernel_thread_start
#include "board/bt_host.c"
#undef kernel_thread_start
#undef ml_get_interrupts_enabled

/* what the controller was sent: exactly these bytes? */
static bool
sent_exactly(const uint8_t *bytes, unsigned length)
{
	bool same;

	pthread_mutex_lock(&sent_lock);
	same = sent_length == length && memcmp(sent_bytes, bytes, length) == 0;
	pthread_mutex_unlock(&sent_lock);
	return same;
}

/* an ACL packet of 5 data bytes (never answered here: it goes to the controller as it is) */
static const uint8_t acl[] = { BT_H4_ACL, 0x01, 0x20, 5, 0, 0x10, 0x11, 0x22, 0x33, 0x44 };

static void
started(void)
{
	CHECK(board_bt_start(&controller_model) == 0 && registered.ctl_connect != NULL, "started: %s", log_text);
}

/* ---- scenarios ---------------------------------------------------------------------------------- */

/* bluetoothd has the socket and is half-way through a packet: a second socket is refused, and the packet arrives whole */
static void
a_second_socket(void)
{
	started();
	CHECK(connect_unit(1) == 0, "the first socket connects");
	CHECK(write_unit(1, acl, 6) == 0, "the start of a packet");
	CHECK(connect_unit(2) == EBUSY, "a second socket is refused while the first is connected");
	CHECK(logged("refused: unit 1 has it"), "said: %s", log_text);
	CHECK(write_unit(1, acl + 6, sizeof(acl) - 6) == 0, "the rest of the packet, from the first socket (still connected)");
	EVENTUALLY(sent_exactly(acl, sizeof(acl)), 2000, "the controller is sent the packet, whole (%u bytes in %u packets)",
	    sent_length, sent_packets);
	/* once the first has gone, another may have it */
	CHECK(disconnect_unit(1) == 0 && connect_unit(2) == 0, "the first gone, the second connects");
	CHECK(connect_unit(3) == EBUSY, "and a third is refused while it is there");
	CHECK(write_unit(2, acl, sizeof(acl)) == 0, "the second's packet");
	EVENTUALLY(sent_packets == 2, 2000, "it reaches the controller (%u packets)", sent_packets);
}

/* what comes from a socket that is not the connected one -- a write, the UART's settings -- is refused, and changes nothing */
static void
not_the_connected_socket(void)
{
	struct program_termios set = { .c_cflag = CS8, .c_ispeed = 115200, .c_ospeed = 115200 }, got;
	size_t length = sizeof(got);

	started();
	CHECK(write_unit(1, acl, sizeof(acl)) == ENOTCONN, "nothing connected: a write is refused");
	CHECK(connect_unit(1) == 0, "the first socket connects");
	CHECK(write_unit(2, acl, sizeof(acl)) == ENOTCONN, "a write from another unit is refused");
	CHECK(registered.ctl_setopt(&registered, 2, NULL, (int)OPTION_TIOCSETA, &set, sizeof(set)) == ENOTCONN,
	    "the UART's settings from another unit are refused");
	CHECK(registered.ctl_getopt(&registered, 2, NULL, (int)OPTION_TIOCGETA, &got, &length) == ENOTCONN && length == 0,
	    "and asking for them");
	length = sizeof(got);
	CHECK(registered.ctl_getopt(&registered, 1, NULL, (int)OPTION_TIOCGETA, &got, &length) == 0 && length == sizeof(got) &&
	    got.c_ispeed == 3000000, "the connected socket's settings are as they were (%llu baud)",
	    (unsigned long long)got.c_ispeed);
	usleep(100000);
	CHECK(sent_length == 0, "nothing reaches the controller (%u bytes)", sent_length);
	/* a refused unit's disconnect does not let the connected one go */
	CHECK(disconnect_unit(2) == 0 && write_unit(1, acl, sizeof(acl)) == 0, "the connected socket's write");
	EVENTUALLY(sent_exactly(acl, sizeof(acl)), 2000, "only it reaches the controller (%u bytes)", sent_length);
}

/* Split-I/O quiesce stops both tx_worker and carry cleanly before clearing controller. */
static void
quiesce_stops_split_workers(void)
{
	CHECK(board_bt_start(&controller_model_irq) == 0 && registered.ctl_connect != NULL, "started split-I/O: %s", log_text);
	CHECK(split_io && __atomic_load_n(&tx_worker_active, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&rx_worker_active, __ATOMIC_ACQUIRE), "both split-I/O workers active");
	CHECK(connect_unit(1) == 0, "unit 1 connects");
	CHECK(write_unit(1, acl, sizeof(acl)) == 0, "ACL written in split-I/O");
	EVENTUALLY(sent_exactly(acl, sizeof(acl)), 2000, "tx_worker delivered ACL (%u bytes, %u pkts)",
	    sent_length, sent_packets);

	hakios_bt_host_quiesce();
	CHECK(kick_count >= 1, "quiesce kicked RX waiter (%u)", kick_count);
	CHECK(!__atomic_load_n(&tx_worker_active, __ATOMIC_ACQUIRE), "tx_worker stopped cleanly");
	CHECK(!__atomic_load_n(&rx_worker_active, __ATOMIC_ACQUIRE), "rx_worker stopped cleanly");
	CHECK(__atomic_load_n(&controller, __ATOMIC_ACQUIRE) == NULL && !split_io, "controller cleared after workers stopped");
	CHECK(controller_send_serialized(acl, sizeof(acl)) == EIO && sent_packets == 1,
	    "serialized send returns EIO after quiesce without dereferencing NULL controller");
	hakios_bt_host_quiesce();
	CHECK(__atomic_load_n(&controller, __ATOMIC_ACQUIRE) == NULL, "quiesce is idempotent");
}

/* If starting the RX worker (carry) fails after tx_worker starts, tx_worker is stopped before clearing controller. */
static void
carry_start_failure_stops_tx_worker(void)
{
	fail_kts_at = 2;        /* 1st start: tx_worker succeeds; 2nd start: carry fails */
	CHECK(board_bt_start(&controller_model_irq) == ENOMEM, "board_bt_start fails with ENOMEM when carry fails");
	CHECK(!__atomic_load_n(&tx_worker_active, __ATOMIC_ACQUIRE), "tx_worker exited before controller was cleared");
	CHECK(!__atomic_load_n(&rx_worker_active, __ATOMIC_ACQUIRE), "rx_worker not active");
	CHECK(__atomic_load_n(&controller, __ATOMIC_ACQUIRE) == NULL && !split_io, "controller cleared cleanly");
	CHECK(controller_send_serialized(acl, sizeof(acl)) == EIO && sent_packets == 0,
	    "no packet sent after failed start");
}

static void *
release_slow_send_thread(void *arg __unused)
{
	usleep(350000);
	__atomic_store_n(&slow_send_release, true, __ATOMIC_RELEASE);
	return NULL;
}

/* Quiesce waits past 200 ms for an in-flight slow TX to finish before clearing controller. */
static void
quiesce_waits_for_slow_tx(void)
{
	pthread_t release_thread;

	__atomic_store_n(&slow_send_active, true, __ATOMIC_RELEASE);
	__atomic_store_n(&slow_send_entered, false, __ATOMIC_RELEASE);
	__atomic_store_n(&slow_send_release, false, __ATOMIC_RELEASE);
	CHECK(board_bt_start(&controller_model_irq) == 0, "started split-I/O for slow TX test");
	CHECK(connect_unit(1) == 0, "unit 1 connects");
	CHECK(write_unit(1, acl, sizeof(acl)) == 0, "ACL queued");
	EVENTUALLY(__atomic_load_n(&slow_send_entered, __ATOMIC_ACQUIRE), 2000, "tx_worker entered controller_send");

	/* Release the slow TX after 350 ms (> old 200 ms quiesce timeout, < new 2000 ms timeout) */
	CHECK(pthread_create(&release_thread, NULL, release_slow_send_thread, NULL) == 0, "spawn release thread");

	hakios_bt_host_quiesce();
	pthread_join(release_thread, NULL);
	CHECK(!__atomic_load_n(&tx_worker_active, __ATOMIC_ACQUIRE), "tx_worker exited before quiesce returned");
	CHECK(!__atomic_load_n(&rx_worker_active, __ATOMIC_ACQUIRE), "rx_worker exited before quiesce returned");
	CHECK(__atomic_load_n(&controller, __ATOMIC_ACQUIRE) == NULL && !__atomic_load_n(&split_io, __ATOMIC_ACQUIRE),
	    "controller cleared only after slow TX worker finished");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "a_second_socket", a_second_socket }, { "not_the_connected_socket", not_the_connected_socket },
		{ "quiesce_stops_split_workers", quiesce_stops_split_workers },
		{ "carry_start_failure_stops_tx_worker", carry_start_failure_stops_tx_worker },
		{ "quiesce_waits_for_slow_tx", quiesce_waits_for_slow_tx },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			if (freopen("/dev/null", "w", stdout) == NULL) {
				return 2;
			}
			scenarios[i].run();
			fprintf(stderr, "%-24s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
