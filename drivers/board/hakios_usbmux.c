/* SPDX-License-Identifier: MIT */
/*
 * hakios_usbmux.c: SM8850 DWC3 Apple USB Mode 1 (0x05AC:0x12A8) /dev/hakios-usbmux bridge.
 *
 * Strictly opt-in via boot-arg usb_apple=1 (default OFF). Without usb_apple=1 on the boot
 * command line, this driver touches zero MMIO registers, starts no threads, and refuses
 * kern.hakios.usb_enable / kern.hakios.usb_mode writes with EPERM so xnuloader retains full
 * ownership of DWC3 for live fastboot oem log / oem screenshot / oem stop.
 *
 * On SM8850, hardware qualification is strictly inherited-state (zero unverified canoe-gcc
 * clock/reset writes and zero PMIC writes); unexpected SMMU SID 0x40 or DWC3 state cleanly
 * refuses with ENOTSUP.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/board/input.h>

#include "board.h"
#include "usbcdc/include/QcomXnuUsbDebug.h"

extern void RedwoodUSBMuxStart(void);
extern void RedwoodUSBMuxNotifyHost(bool connected);
extern int RedwoodUSBMuxIsHostNotified(void);

static LCK_GRP_DECLARE(usbmux_lck_grp, "hakios-usbmux");
static LCK_MTX_DECLARE(usbmux_lock, &usbmux_lck_grp);
static LCK_MTX_DECLARE(usbmux_worker_lock, &usbmux_lck_grp);

static int usbmux_major = -1;
static bool usb_apple_boot_enabled;
static bool usbmux_started;
static bool usbmux_opened;
static volatile uint32_t usbmux_quiescing;
static volatile uint32_t usbmux_worker_running;
static volatile uint32_t usbmux_io_seq;
static volatile uint32_t usbmux_worker_kick;
static uint8_t usbmux_rx_bounce[16384];
static uint8_t usbmux_tx_bounce[16384];

/* Default OP15 (iPhone12,1 / N104AP, ChipID 0x8030) serial; overridden from /chosen/unique-chip-id. */
static char usbmux_serial[48] = "000080300000000000000001";

static uint64_t
usbmux_fnv1a64(const uint8_t *data, size_t len)
{
	uint64_t h = 0xcbf29ce484222325ULL;

	for (size_t i = 0; i < len; i++) {
		h ^= (uint64_t)data[i];
		h *= 0x100000001b3ULL;
	}
	return h != 0 ? h : 1ULL;
}

static void
usbmux_init_serial_from_dt(void)
{
	DTEntry chosen, root;
	const void *value = NULL;
	unsigned int size = 0;
	uint64_t ecid = 0;

	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess) {
		if (SecureDTGetProperty(chosen, "unique-chip-id", &value, &size) == kSuccess &&
		    size == sizeof(ecid) && value != NULL) {
			memcpy(&ecid, value, sizeof(ecid));
		}
		if (ecid == 0 &&
		    SecureDTGetProperty(chosen, "serial-number", &value, &size) == kSuccess &&
		    size > 0 && value != NULL) {
			ecid = usbmux_fnv1a64((const uint8_t *)value, size);
			printf("usb: /chosen/unique-chip-id missing; derived ECID 0x%016llx from /chosen/serial-number\n",
			    (unsigned long long)ecid);
		}
	}
	if (ecid == 0 && SecureDTLookupEntry(NULL, "/", &root) == kSuccess &&
	    SecureDTGetProperty(root, "serial-number", &value, &size) == kSuccess &&
	    size > 0 && value != NULL) {
		ecid = usbmux_fnv1a64((const uint8_t *)value, size);
		printf("usb: /chosen/unique-chip-id missing; derived ECID 0x%016llx from /serial-number\n",
		    (unsigned long long)ecid);
	}
	if (ecid != 0) {
		snprintf(usbmux_serial, sizeof(usbmux_serial), "00008030%016llX",
		    (unsigned long long)ecid);
	} else {
		printf("usb: warning: no DT unique-chip-id or serial-number; using fallback serial %s\n",
		    usbmux_serial);
	}
}

static void
usbmux_on_io(void)
{
	__atomic_fetch_add(&usbmux_io_seq, 1u, __ATOMIC_RELEASE);
	wakeup((void *)&usbmux_io_seq);
}

static void
usbmux_wake_worker(void)
{
	__atomic_store_n(&usbmux_worker_kick, 1u, __ATOMIC_RELEASE);
	wakeup((void *)&usbmux_worker_kick);
}

static void
usbmux_worker_thread(__unused void *arg, __unused wait_result_t wr)
{
	int last_active = -1;

	while (__atomic_load_n(&usbmux_quiescing, __ATOMIC_ACQUIRE) == 0u) {
		int active = qcom_usb_mux_active();
		int busy = active || qcom_usb_mux_rx_pending() > 0 || qcom_usb_mux_tx_pending() > 0 ||
		    qcom_usb_debug_poll_active();

		qcom_usb_debug_poll();
		active = qcom_usb_mux_active();
		if (active != last_active) {
			last_active = active;
			RedwoodUSBMuxNotifyHost(active != 0);
		}
		if (__atomic_load_n(&usbmux_quiescing, __ATOMIC_ACQUIRE) != 0u) {
			break;
		}
		if (__atomic_exchange_n(&usbmux_worker_kick, 0u, __ATOMIC_ACQ_REL) != 0u) {
			continue;
		}
		/* Active USB traffic: 1 ms pacing; idle/unplugged: 20 ms low-power backoff */
		lck_mtx_lock(&usbmux_worker_lock);
		if (__atomic_load_n(&usbmux_quiescing, __ATOMIC_ACQUIRE) == 0u &&
		    __atomic_exchange_n(&usbmux_worker_kick, 0u, __ATOMIC_ACQ_REL) == 0u) {
			struct timespec ts = { .tv_sec = 0, .tv_nsec = (busy ? 1 : 20) * 1000 * 1000 };
			(void)msleep((void *)&usbmux_worker_kick, &usbmux_worker_lock, PZERO, "hkusbmux_wk", &ts);
		}
		lck_mtx_unlock(&usbmux_worker_lock);
	}
	__atomic_store_n(&usbmux_worker_running, 0u, __ATOMIC_RELEASE);
	wakeup((void *)&usbmux_worker_running);
}

static int
usbmux_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	lck_mtx_lock(&usbmux_lock);
	if (usbmux_opened) {
		lck_mtx_unlock(&usbmux_lock);
		return EBUSY;
	}
	usbmux_opened = true;
	lck_mtx_unlock(&usbmux_lock);
	usbmux_wake_worker();
	return 0;
}

static int
usbmux_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	lck_mtx_lock(&usbmux_lock);
	usbmux_opened = false;
	lck_mtx_unlock(&usbmux_lock);
	return 0;
}

static int
usbmux_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	user_ssize_t resid = uio_resid(uio);
	size_t want, got;
	int error = 0;

	if (resid <= 0) {
		return 0;
	}
	want = (size_t)resid;
	if (want > sizeof(usbmux_rx_bounce)) {
		want = sizeof(usbmux_rx_bounce);
	}
	lck_mtx_lock(&usbmux_lock);
	for (;;) {
		got = qcom_usb_mux_read(usbmux_rx_bounce, want);
		if (got > 0) {
			break;
		}
		if (ioflag & IO_NDELAY) {
			lck_mtx_unlock(&usbmux_lock);
			return EAGAIN;
		}
		struct timespec ts = { .tv_sec = 0, .tv_nsec = 20 * 1000 * 1000 };
		error = msleep((void *)&usbmux_io_seq, &usbmux_lock, PCATCH | PZERO, "hkusbmux_rx", &ts);
		if (error == EINTR || error == ERESTART) {
			lck_mtx_unlock(&usbmux_lock);
			return error;
		}
	}
	error = uiomove((caddr_t)usbmux_rx_bounce, (int)got, uio);
	lck_mtx_unlock(&usbmux_lock);
	usbmux_wake_worker();
	return error;
}

static int
usbmux_write(__unused dev_t dev, struct uio *uio, int ioflag)
{
	user_ssize_t resid = uio_resid(uio);
	size_t total, off = 0;
	int error = 0;

	if (resid <= 0) {
		return 0;
	}
	total = (size_t)resid;
	if (total > sizeof(usbmux_tx_bounce)) {
		total = sizeof(usbmux_tx_bounce);
	}
	lck_mtx_lock(&usbmux_lock);
	error = uiomove((caddr_t)usbmux_tx_bounce, (int)total, uio);
	if (error != 0) {
		lck_mtx_unlock(&usbmux_lock);
		return error;
	}
	while (off < total) {
		size_t put = qcom_usb_mux_write(usbmux_tx_bounce + off, total - off);
		if (put > 0) {
			off += put;
			usbmux_wake_worker();
			continue;
		}
		if (!qcom_usb_mux_active()) {
			error = ENOTCONN;
			break;
		}
		if (ioflag & IO_NDELAY) {
			error = off > 0 ? 0 : EAGAIN;
			break;
		}
		struct timespec ts = { .tv_sec = 0, .tv_nsec = 10 * 1000 * 1000 };
		error = msleep((void *)&usbmux_io_seq, &usbmux_lock, PCATCH | PZERO, "hkusbmux_tx", &ts);
		if (error == EINTR || error == ERESTART) {
			break;
		}
		error = 0;
	}
	if (error == 0 && total > 0) {
		uint32_t mps = qcom_usb_mux_max_packet();
		if (mps > 0 && (total % mps) == 0) {
			qcom_usb_mux_request_zlp();
		}
	}
	lck_mtx_unlock(&usbmux_lock);
	usbmux_wake_worker();
	return error;
}

static struct cdevsw usbmux_cdevsw = {
	.d_open = usbmux_open,
	.d_close = usbmux_close,
	.d_read = usbmux_read,
	.d_write = usbmux_write,
	.d_ioctl = eno_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_ttys = NULL,
	.d_select = eno_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_type = 0,
};

SYSCTL_DECL(_kern_hakios);

static int
sysctl_usb_apple(struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int val = usb_apple_boot_enabled ? 1 : 0;

	return sysctl_handle_int(oidp, &val, 0, req);
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, usb_apple, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_usb_apple, "I", "SM8850 Apple USB Mode 1 opt-in boot gate (0=off, 1=usb_apple=1)");

static int
sysctl_usb_stats(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	struct qcom_usb_debug_status ds;
	struct qcom_usb_mux_stats ms;
	char buf[256];

	memset(&ds, 0, sizeof(ds));
	memset(&ms, 0, sizeof(ms));
	if (usbmux_started) {
		qcom_usb_debug_get_status(&ds);
		qcom_usb_mux_get_stats(&ms);
	}
	snprintf(buf, sizeof(buf),
	    "opt_in=%d started=%d phase=%u err=%u dma=%u bank=%u vbus=0x%x/%u mode=%u apple=%u active=%u host=%d mps=%u gen=%u rx=%llu tx=%llu resets=%llu drops=%llu",
	    usb_apple_boot_enabled ? 1 : 0, usbmux_started ? 1 : 0, ds.phase, ds.error, ds.dma_mode, ds.domain_bank,
	    ds.vbus_saved, ds.vbus_owned,
	    ms.mode, ms.apple_mode, ms.active, RedwoodUSBMuxIsHostNotified(), ms.max_packet, ms.generation,
	    (unsigned long long)ms.rx_bytes, (unsigned long long)ms.tx_bytes,
	    (unsigned long long)ms.resets, (unsigned long long)ms.drops);
	return sysctl_io_string(req, buf, sizeof(buf), 0, NULL);
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, usb_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_usb_stats, "A", "SM8850 DWC3 Apple USBMux status and counters");

static int
sysctl_usb_mode(struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int val = (int)qcom_usb_get_mode();
	int err = sysctl_handle_int(oidp, &val, 0, req);

	if (err != 0 || req->newptr == 0) {
		return err;
	}
	if (!usb_apple_boot_enabled) {
		return EPERM;
	}
	if (!usbmux_started) {
		return ENXIO;
	}
	if (val != (int)QCOM_USB_MODE_DEBUG && val != (int)QCOM_USB_MODE_APPLE) {
		return EINVAL;
	}
	if (qcom_usb_mode_switch_begin() != 1) {
		return EBUSY;
	}
	if (qcom_usb_mode_switch_finish((uint32_t)val) != 1) {
		return EIO;
	}
	usbmux_wake_worker();
	return 0;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, usb_mode, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_usb_mode, "I", "SM8850 USB mode (0=debug, 1=Apple 0x05AC:0x12A8)");

static int
sysctl_usb_serial(struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char val[48];
	int err, sret;

	lck_mtx_lock(&usbmux_lock);
	strlcpy(val, usbmux_serial, sizeof(val));
	lck_mtx_unlock(&usbmux_lock);

	err = sysctl_handle_string(oidp, val, sizeof(val), req);
	if (err != 0 || req->newptr == 0) {
		return err;
	}
	if (!usb_apple_boot_enabled) {
		return EPERM;
	}
	sret = qcom_usb_set_apple_serial(val);
	if (sret != 0) {
		return sret == -2 ? EBUSY : (sret == -1 ? EINVAL : EIO);
	}
	lck_mtx_lock(&usbmux_lock);
	strlcpy(usbmux_serial, val, sizeof(usbmux_serial));
	lck_mtx_unlock(&usbmux_lock);
	return 0;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, usb_serial, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_usb_serial, "A", "SM8850 Apple USB iSerialNumber (UDID without hyphens)");

static int
hakios_usbmux_start_hw(bool want_apple)
{
	struct qcom_usb_debug_status ds;
	thread_t th;

	if (!usb_apple_boot_enabled) {
		return EPERM;
	}
	if (!hakios_board_has(HAKIOS_HAS_USB_SM8850)) {
		return ENOTSUP;
	}
	if (usbmux_started) {
		return 0;
	}
	__atomic_store_n(&usbmux_quiescing, 0u, __ATOMIC_RELEASE);
	if (!qcom_usb_debug_init()) {
		memset(&ds, 0, sizeof(ds));
		qcom_usb_debug_get_status(&ds);
		printf("usb: SM8850 DWC3 init refused/failed (phase=%u err=%u qcom=%u trace_a=0x%x trace_b=0x%x)\n",
		    ds.phase, ds.error, ds.qcom_result, ds.trace_a, ds.trace_b);
		if (ds.phase == QCOM_USB_DEBUG_REFUSED ||
		    ds.error == QCOM_USB_DEBUG_INHERITED_STATE_REFUSED ||
		    ds.error == QCOM_USB_DEBUG_DMA_REFUSED ||
		    ds.error == QCOM_USB_DEBUG_CORE_NOT_DEVICE ||
		    ds.error == QCOM_USB_DEBUG_UNSTABLE_POWER_STATE) {
			return ENOTSUP;
		}
		return EIO;
	}
	usbmux_started = true;
	RedwoodUSBMuxStart();
	qcom_usb_mux_set_callbacks(usbmux_on_io, usbmux_wake_worker);
	(void)qcom_usb_set_apple_serial(usbmux_serial);

	if (want_apple) {
		if (qcom_usb_mode_switch_begin() == 1 && qcom_usb_mode_switch_finish(QCOM_USB_MODE_APPLE) == 1) {
			printf("usb: SM8850 DWC3 active in Apple Mode 1 (0x05AC:0x12A8, serial=%s)\n", usbmux_serial);
		} else {
			printf("usb: SM8850 DWC3 active in Debug Mode (Apple Mode switch deferred)\n");
		}
	} else {
		printf("usb: SM8850 DWC3 active in Debug Mode\n");
	}

	if (usbmux_major < 0) {
		usbmux_major = cdevsw_add(-1, &usbmux_cdevsw);
		if (usbmux_major >= 0) {
			(void)devfs_make_node(makedev(usbmux_major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "hakios-usbmux");
			printf("usb: /dev/hakios-usbmux ready (major %d)\n", usbmux_major);
		}
	}
	__atomic_store_n(&usbmux_worker_running, 1u, __ATOMIC_RELEASE);
	if (kernel_thread_start(usbmux_worker_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	} else {
		__atomic_store_n(&usbmux_worker_running, 0u, __ATOMIC_RELEASE);
	}
	return 0;
}

static int
sysctl_usb_enable(struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int val = usbmux_started ? 1 : 0;
	int err = sysctl_handle_int(oidp, &val, 0, req);

	if (err != 0 || req->newptr == 0) {
		return err;
	}
	if (!usb_apple_boot_enabled) {
		return EPERM;
	}
	if (val == 1 || val == 2) {
		return hakios_usbmux_start_hw(val == 2);
	}
	return EINVAL;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, usb_enable, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, sysctl_usb_enable, "I", "Bring up SM8850 USB at runtime when usb_apple=1 (1=debug, 2=Apple 0x05AC:0x12A8)");

void
hakios_usbmux_quiesce(void)
{
	int stop_rc = -1;

	if (!usbmux_started) {
		return;
	}
	__atomic_store_n(&usbmux_quiescing, 1u, __ATOMIC_RELEASE);
	usbmux_wake_worker();
	wakeup((void *)&usbmux_io_seq);
	for (unsigned ms = 0; ms < 500u && __atomic_load_n(&usbmux_worker_running, __ATOMIC_ACQUIRE) != 0u; ms++) {
		delay(1000);
	}
	for (unsigned attempt = 0; attempt < 5u; attempt++) {
		stop_rc = qcom_usb_debug_stop();
		if (stop_rc >= 0) {
			break;
		}
		delay(5000);
	}
	if (stop_rc < 0) {
		printf("usb: warning: hakios_usbmux_quiesce: qcom_usb_debug_stop failed (rc=%d, worker=%u)\n",
		    stop_rc, __atomic_load_n(&usbmux_worker_running, __ATOMIC_ACQUIRE));
		return;
	}
	usbmux_started = false;
}

void
hakios_usbmux_init(void)
{
	uint32_t apple = 0;

	usbmux_init_serial_from_dt();
	if (!hakios_board_has(HAKIOS_HAS_USB_SM8850)) {
		return;
	}
	/* boot-arg usb_apple=1: opt-in SM8850 wired Apple USB Mode 1 (0x05AC:0x12A8); default 0 leaves DWC3 with xnuloader. */
	(void)PE_parse_boot_argn("usb_apple", &apple, sizeof(apple));
	if (apple != 1) {
		printf("usb: SM8850 Apple USB disabled (opt-in boot-arg usb_apple=1 not set; DWC3 stays with xnuloader)\n");
		return;
	}
	usb_apple_boot_enabled = true;
	(void)hakios_usbmux_start_hw(true);
}
