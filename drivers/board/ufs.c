/*
 * The phone's storage: one block device and one character device for every GPT partition of its
 * UFS (/dev/ufs_NAME and /dev/rufs_NAME, NAME as the partition table has it). Read only, but for
 * the one place the data of Darwin lives (ufs_write=1, below).
 *
 * There is no UFS driver here, and none is needed. UEFI never exits on this port: Qualcomm's own
 * UFS driver (UFSDxe) has brought up the controller, its PHY, its clocks and power, and stays
 * resident, and xnuloader keeps serving the kernel from core 0 while the kernel runs on another
 * core (it already does for the battery). So with ufs=2 on its command line the loader publishes a
 * page (ufs_shared_pa=) with the table of partitions, a request and an answer, and a buffer; this
 * driver writes a request -- which partition, which blocks -- and core 0 reads them with that
 * driver's ReadBlocks into the buffer (xnuloader/loader.c, block_poll). Nothing in this kernel
 * touches the storage controller.
 *
 * Read only wherever a write could do harm, by construction. The block devices never write: the
 * strategy routine refuses, so no filesystem mounted from one can write, and opening one for
 * writing is refused. With ufs_write=1 one character device alone takes writes -- /dev/rufs_darwin,
 * the port's own partition -- and in it only whole blocks from UFS_WRITE_FIRST on, past the Darwin
 * volume and both cryptexes that the build writes from the computer (tools/darwin-write.py); that
 * is where the data volume of Darwin is kept between runs (init/var_store.c). The partition
 * has to be the one the port was set up with (its name, size, place and logical unit here; its
 * GUIDs as well on the loader's side), and the loader refuses the same things over again and reads
 * every write back before it answers. Without ufs_write=1 nothing writes at all.
 *
 * One request at a time (the page has one), so requests are serialized by a mutex and split into
 * pieces of the buffer's size. The kernel writes only the request's cache lines and core 0 only
 * the answer's (see the loader), both through a mapping that does not cache here, so neither side
 * ever overwrites the other's. The data buffer, which only core 0's reads fill, is mapped cacheable
 * and the part of it an answer covers is invalidated here before it is copied out.
 *
 * ufs_check=1 reads, once at start, the partitions there are images of in the ROM's
 * firmware-update/ (bluetooth, xbl, tz, ...) through the same path and prints an FNV-1a hash of
 * as many bytes as each image has: tools/ufs-survey.py compares those with the images and with
 * what the loader read itself before the kernel started.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <os/atomic_private.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/uio.h>
#include <sys/board/input.h>
#include <libkern/crc.h>
#include <vm/memory_types.h>
#include "kernel.h"
#include "ufshc.h"

#include "board.h"             /* storage { }: the one partition a write may reach */

/* the page the loader publishes: the same layout as struct loader_block in xnuloader/loader.c */
#define BLOCK_MAGIC        0x4b434f4c42574452ULL       /* "RDWBLOCK" */
#define BLOCK_VERSION      3
#define BLOCK_MAX_PARTS    160
#define BLOCK_MAX_UNITS    16
#define BLOCK_PART_UNIT    1u                          /* a whole logical unit, not a partition */
#define BLOCK_PART_DSU     2u                          /* DSU image read through userdata extents */
#define BLOCK_PART_RAW_GPT 4u                          /* GPT slice on raw UEFI Block I/O */
#define BLOCK_OP_READ      0u
#define BLOCK_OP_WRITE     1u

/* DSU lp_metadata extents */
#define UFS_DSU_MAX_EXTENTS HC_WINDOWS_MAX
#define UFS_LP_GEOMETRY     0x616c4467u
#define UFS_LP_HEADER       0x414c5030u

struct ufs_lp_extent {
	uint64_t sector, count;         /* 512-byte sectors inside userdata */
};

struct ufs_dsu_extent {
	uint64_t image_at, unit_at, len; /* bytes in image, bytes on userdata's LUN, bytes long */
};

/*
 * Where a write may go, and nowhere else: darwin, the port's own 20 GiB at the end of logical
 * unit 0, and in it only past what the build puts there from the computer -- the Darwin volume
 * and the cryptexes behind it. Which partition that is on a phone, and from which block, is the
 * board file's storage { } (board/board.h); a board that names none takes no write at all. The loader
 * keeps the same bounds from the same file, and the GUIDs of the partition besides
 * (arch/arm64/boot/src/own_partition.c).
 */
#define UFS_OWN            (hakios_board() != NULL && hakios_board()->storage.blocks != 0)
#define UFS_WRITE_FIRST    (UFS_OWN ? hakios_board()->storage.write_first : UINT64_MAX)        /* darwin's blocks of 4096 */
#define UFS_DARWIN_FIRST   (UFS_OWN ? hakios_board()->storage.first_lba : UINT64_MAX)          /* its first LBA on the unit, as the GPT has it */
#define UFS_DARWIN_BLOCKS  (UFS_OWN ? hakios_board()->storage.blocks : 0)
/*
 * The data volume of iOS (an APFS container, written by fs/apfs): darwin's blocks from UFS_VAR_FIRST to its
 * end, given out as /dev/ufs_darwin_var and /dev/rufs_darwin_var with ufs_write=1 -- past var_store's two slots
 * (blocks 2097152..3145727), from 12 GiB: 8 GiB of a partition of 20. Its writes go through this kernel's own driver
 * into that window and nowhere else (ufshc_set_write_window), or, when that driver is not in, through the loader as
 * /dev/rufs_darwin's do.
 */
#define UFS_VAR_FIRST      3145728ULL

/* iokit/Kernel/BoardMedia.cpp: an IOMedia "disk0" of BYTES */
extern int hakios_media_publish(const char *bsd_name, uint64_t bytes, uint32_t block_size, int major, int minor);
#define UFS_VAR_MINOR      BLOCK_MAX_PARTS

struct loader_block_part {
	char name[36];
	uint32_t block_size;
	uint64_t blocks;
	uint64_t start_lba;            /* where it begins on its unit, in the unit's blocks */
	uint16_t unit;                 /* the unit it is on, its number among the units; 0xffff: not known */
	uint8_t lun;                   /* a unit's logical unit number as its device path says; 0xff: it does not */
	uint8_t flags;                 /* BLOCK_PART_UNIT */
	uint32_t reserved;
};

struct loader_block {
	uint64_t magic;
	uint32_t version, size;
	uint32_t parts, buffer_size;
	uint64_t buffer_pa;
	/*
	 * Which partition the loader will take writes for this run (its index plus one; 0: none) and
	 * from which of its blocks. They sit in what was padding, so the page is the size and the
	 * version it was and one phone goes on being shared: a loader built before writes existed
	 * leaves them zero, which is no write, and a kernel built before them leaves ask.op zero,
	 * which is a read.
	 */
	uint32_t write_part_plus_one;
	uint32_t write_reserved;
	uint64_t write_first;
	struct {
		volatile uint32_t request;
		uint32_t part;
		uint64_t lba, count;
		uint32_t op;                   /* BLOCK_OP_READ, BLOCK_OP_WRITE */
		uint32_t reserved;
	} ask __attribute__((aligned(128)));
	struct {
		volatile uint32_t answered;
		uint32_t reserved;
		int64_t status;
		uint64_t served, failed, bytes, ticks;
	} answer __attribute__((aligned(128)));
	struct loader_block_part part[BLOCK_MAX_PARTS] __attribute__((aligned(128)));
	/* the loader's offer of an area for this kernel's own transfer request list, and UEFI's list */
	struct {
		uint64_t hc_pa;
		uint64_t area_pa;
		uint32_t area_size, ucd_offset, ucd_size, slots;
		uint32_t uefi_utrlba, uefi_utrlbau;
	} native __attribute__((aligned(128)));
	struct {
		volatile uint32_t take_back;   /* the loader's: it takes the controller back, send nothing more */
	} loader_native __attribute__((aligned(128)));
	struct {
		volatile uint32_t list_in;     /* this kernel's: its list is in */
		uint32_t switched_in, switched_out;
		volatile uint32_t cnr_at_switch;       /* UTRLCNR when its list went in (for the loader's take-back) */
	} kernel_native __attribute__((aligned(128)));
};

_Static_assert(__builtin_offsetof(struct loader_block, ask) == 128,
    "the loader's page must stay the size it was: what is before ask has to fit in its padding");

#define UFS_PAGE           0x4000UL
#define UFS_TIMEOUT_MS     20000        /* core 0 answers in well under a second; this is for a dead loader */

static volatile struct loader_block *ufs_page;

/*
 * Right after the page, at its size: where the loader is in its loop on core 0 (xnuloader/block_page.h, struct
 * loader_watch). A loader that stops going round answers neither USB nor this kernel's reads and stops feeding the
 * watchdog, while this kernel runs on for minutes (logs/202318-run.log.live); ufs_watch_loader() says where it stopped.
 */
#define WATCH_MAGIC        0x4843544157524457ULL       /* "WDRWATCH" */
struct loader_watch {
	uint64_t magic;
	uint64_t freq;
	volatile uint64_t beats;
	volatile uint64_t stage_at;
	volatile uint32_t stage, detail;
} __attribute__((aligned(128)));
static volatile struct loader_watch *ufs_watch;
static uint8_t *ufs_buffer;             /* the loader's data buffer: filled by it for a read, here for a write */
static uint32_t ufs_buffer_size, ufs_parts, ufs_seq;
static volatile bool ufs_closing;      /* the run is ending: nothing more is asked of the loader */
static volatile bool ufs_asking;       /* a request is about to be raised, or raised and not answered (see hakios_ufs_close) */
static uint32_t ufs_bsize[BLOCK_MAX_PARTS];   /* the block size each device is counted in (spec_open sets 512) */
static int ufs_bmajor = -1, ufs_cmajor = -1;
static bool ufs_ready, ufs_dead;
static uint64_t ufs_requests, ufs_errors, ufs_bytes, ufs_wait_us;
static uint64_t ufs_async, ufs_async_inline, ufs_queue_most;  /* requests that do not wait (ufs_workers) */
static uint64_t ufs_copy_us;                    /* copying out of the loader's buffer */
static uint64_t ufs_small, ufs_medium, ufs_large; /* requests of <= 4 KB, <= 64 KB, more */
static uint64_t ufs_sequential;                 /* requests that start where the one before ended */
static uint32_t ufs_last_part = ~0u;
static uint64_t ufs_last_end;

/*
 * This kernel's own UFS driver (board/ufshc.c), with ufs_native=1: each partition's logical
 * unit and where it begins there, in bytes; reads go that way unless it fails, and then through
 * the loader again. While its list is in the controller the loader is asked for nothing.
 */
static uint8_t ufs_lun[BLOCK_MAX_PARTS];         /* 0xff: not known, read through the loader */
static uint64_t ufs_lun_offset[BLOCK_MAX_PARTS];
static bool ufs_native_mapped;
static uint32_t ufs_native_luns;                /* how many units are mapped (LUN 0..n-1) */
static volatile bool ufs_native_on;
static uint64_t ufs_native_fallbacks, ufs_mailbox_refused;

static LCK_GRP_DECLARE(ufs_lck_grp, "hakios-ufs");
static LCK_MTX_DECLARE(ufs_lock, &ufs_lck_grp);
/* One writer at a time; never held while the mailbox is, nor while user memory is touched. */
static LCK_MTX_DECLARE(ufs_write_mtx, &ufs_lck_grp);

/*
 * Saving the data volume without being asked (init/var_store.c).
 *
 * The volume is packed and written by a program, not by this kernel, so the kernel's part is to
 * say when and to let only one program at a time do it:
 *
 *   kern.hakios.var_save   the handshake. The saver writes VAR_SAVE_IDLE when it starts and is
 *                           then the one that will be asked; on the orderly way back to the loader
 *                           (loader_return_after expired, or "bench stop") the kernel writes
 *                           VAR_SAVE_WANTED and waits, and the saver writes VAR_SAVE_DONE when the
 *                           volume is in the flash. Nobody registered: nothing is asked and
 *                           nothing waited for, so a run without a saver returns as it always did.
 *                           A panic does not come this way at all -- there is no program left to
 *                           ask -- and then the store simply keeps what it had.
 *   kern.hakios.var_busy   the claim. A write to /dev/rufs_darwin is refused unless the writer
 *                           holds it, so two savers cannot interleave into one slot. It is held by
 *                           process number, and a claimant may take it from a process that is gone
 *                           (a saver killed in the middle leaves no lock behind for the rest of the
 *                           run). What the one that was killed half-wrote is not lost either: the
 *                           slot it was writing is not the one holding the newest good archive.
 */
#define VAR_SAVE_NONE      0
#define VAR_SAVE_IDLE      1
#define VAR_SAVE_WANTED    2
#define VAR_SAVE_DONE      3
#define VAR_SAVE_MS        20000        /* at most this long on the way out (var_save_ms=N) */

static volatile int ufs_var_save = VAR_SAVE_NONE;
static int ufs_var_busy_pid;
static int ufs_var_saver_pid;           /* the process that registered as the saver (VAR_SAVE_IDLE) */

/* ufs_write=1 and the one partition it is for: everything else answers EROFS as it always did */
static int ufs_write_part = -1;
static bool ufs_ro_latched;                     /* irreversible read-only latch (ufs_ro=1 or board without storage { }) */
static volatile bool ufs_write_busy;            /* a write of ours has this kernel's list out: not a failure */
static bool ufs_write_out, ufs_write_was_native;        /* the list is out for writing, and was in before */
static uint64_t ufs_writes, ufs_write_bytes, ufs_write_errors, ufs_write_refused;

/* DSU image extents (when a BLOCK_PART_DSU partition is present or discovered natively via LUN 0 GPT) */
#define UFS_GPT_SCAN_CHUNK      (256u << 10)    /* 64 x 4096 B blocks per native metadata scan read */
#define UFS_SCRATCH_TOTAL_BYTES (128ULL << 20)  /* 134,217,728 bytes (exact 128 MiB guard for M7.2B) */
#define UFS_SCRATCH_SPLIT_BYTES (64ULL << 20)   /* 67,108,864 bytes (upper 64 MiB sub-window) */
#define UFS_SCRATCH_MAGIC       "HAKIOS-M72A-SCR0"
#define UFS_SCRATCH_MAGIC_LEN   16u

static uint32_t ufs_dsu_part = BLOCK_MAX_PARTS;
static struct ufs_dsu_extent *ufs_dsu_ext;
static uint32_t ufs_dsu_ext_cap;
static uint32_t ufs_dsu_n;
static uint64_t ufs_dsu_bytes;
static uint64_t ufs_dsu_userdata_lba;
static uint64_t ufs_dsu_userdata_blocks;
static uint64_t ufs_dsu_lp_meta_lba;
static uint64_t ufs_dsu_lp_lun_lba;
static uint32_t ufs_dsu_unaligned;
static uint8_t ufs_dsu_lun = 0xff;
static bool ufs_dsu_native;
static bool ufs_dsu_from_gpt;

/*
 * Native LUN 0 GPT dual-partition DSU /private/var backing (userdata_gsi -> /dev/ufs_darwin_var).
 * Ownership magic guards: system_gsi block 0 must start with "HAKIOS-DSU-OP15\0" (15 ASCII chars + NUL)
 * or APFS "NXSB" at offset 32; userdata_gsi block 0 must start with "HAKIOS-VAR-INIT0" (16 ASCII chars)
 * or APFS "NXSB" at offset 32.
 */
#define UFS_DSU_SYS_MAGIC       "HAKIOS-DSU-OP15"
#define UFS_DSU_SYS_MAGIC_LEN   16u
#define UFS_DSU_VAR_MAGIC       "HAKIOS-VAR-INIT0"
#define UFS_DSU_VAR_MAGIC_LEN   16u
_Static_assert(sizeof(UFS_DSU_SYS_MAGIC) == UFS_DSU_SYS_MAGIC_LEN, "system_gsi magic must be 15 ASCII chars + NUL");
_Static_assert(sizeof(UFS_DSU_VAR_MAGIC) - 1 == UFS_DSU_VAR_MAGIC_LEN, "userdata_gsi magic must be 16 ASCII chars");

static bool ufs_var_dsu_on;
static bool ufs_disk0_published;
static struct ufs_dsu_extent *ufs_dsu_var_ext;
static uint32_t ufs_dsu_var_ext_cap;
static uint32_t ufs_dsu_var_n;
static uint64_t ufs_dsu_var_bytes;

/*
 * Staged native write modes (ufs_nw=, ufs_nwr=, ufs_scratch_test=):
 *   ufs_nw=1:  dry-run; writes go through the loader, each planned native piece is checked via ufshc_write_check(),
 *              0 native bytes written and no windows sealed.
 *   ufs_nw=2:  shadow CRC; writes go through the loader and are read back natively on list restore to verify CRCs.
 *   ufs_nwr=1: real native writes via WRITE(10)+FUA + SYNCHRONIZE CACHE(10) + native readback verify; strictly
 *              blocked whenever ufs_ro=1 is latched, and any error or readback mismatch disables native writes.
 *   ufs_scratch_test=1: strictly opt-in M7.2B scoped 64 MiB scratch write/readback/Hibern8 test on the upper half
 *              [64 MiB, 128 MiB) of a 128 MiB system_gsi DSU image whose offset 0 starts with "HAKIOS-M72A-SCR0"
 *              (default 0). Requires explicit ufs_nwr=1 and ufs_ro=0; fails closed and latches RO immediately after.
 */
#define UFS_SHADOW_MAX     4096u
struct ufs_shadow {
	uint64_t offset, len;
	uint32_t crc;
	bool stale;
};
static uint32_t ufs_nw, ufs_nwr, ufs_scratch_test;
static bool ufs_ro_explicit_zero;
static bool ufs_nwr_on;
static struct ufshc_window *ufs_plan;
static uint32_t ufs_plan_n;
static uint64_t ufs_nw_planned, ufs_nw_pieces, ufs_nw_refused, ufs_nw_native, ufs_nw_native_bytes, ufs_nw_bad;
static struct ufs_shadow *ufs_shadow;
static uint32_t ufs_shadow_n;
static uint64_t ufs_shadow_checked, ufs_shadow_bytes, ufs_shadow_bad, ufs_shadow_dropped;

SYSCTL_DECL(_kern_hakios);
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_requests, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_requests,
    "requests the phone's storage has answered through the loader");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_errors, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_errors,
    "requests the phone's storage has refused or not answered");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_bytes,
    "bytes read from the phone's storage");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_wait_us, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_wait_us,
    "microseconds spent waiting for core 0's answers");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_copy_us, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_copy_us,
    "microseconds spent copying out of the loader's buffer");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_writes, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_writes,
    "requests written into darwin and read back by the loader");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_write_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_write_bytes,
    "bytes written into darwin");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_write_errors, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_write_errors,
    "writes the loader refused or did not finish");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_write_refused, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_write_refused,
    "writes refused here: not darwin, or not past what the build writes");

/* The handshake: 1 to register as the saver, 2 to ask for a save (kernel or root var_store_guard), 3 is done. */
static int
ufs_sysctl_var_save(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int cur = __atomic_load_n(&ufs_var_save, __ATOMIC_ACQUIRE);
	int value = cur, error;

	error = sysctl_io_number(req, value, sizeof(value), &value, NULL);
	if (error != 0 || req->newptr == 0) {
		return error;
	}
	if (value == VAR_SAVE_IDLE && cur != VAR_SAVE_WANTED) {
		__atomic_store_n(&ufs_var_saver_pid, proc_selfpid(), __ATOMIC_RELEASE);
		__atomic_store_n(&ufs_var_save, VAR_SAVE_IDLE, __ATOMIC_RELEASE);       /* a saver is there; it is the one that will be asked */
	} else if (value == VAR_SAVE_WANTED && cur == VAR_SAVE_IDLE) {
		/*
		 * a save asked for from user space: the system is shutting down (var_store_guard, on launchd's SIGTERM). The
		 * registered saver answers it as it answers the kernel's own question; writing needs root.
		 */
		__atomic_store_n(&ufs_var_save, VAR_SAVE_WANTED, __ATOMIC_RELEASE);
	} else if (value == VAR_SAVE_DONE && cur == VAR_SAVE_WANTED) {
		__atomic_store_n(&ufs_var_save, VAR_SAVE_DONE, __ATOMIC_RELEASE);       /* and it has finished: the way out may go on */
	} else if (value == VAR_SAVE_NONE) {
		__atomic_store_n(&ufs_var_save, VAR_SAVE_NONE, __ATOMIC_RELEASE);
		__atomic_store_n(&ufs_var_saver_pid, 0, __ATOMIC_RELEASE);
	} else {
		return EINVAL;
	}
	return 0;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, var_save, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    ufs_sysctl_var_save, "I", "the data volume's saver: 1 registers, 2 is the kernel asking, 3 is done");

/*
 * At a shutdown (var_store_guard asked for a last save on launchd's SIGTERM): launchd SIGKILLs every process three
 * seconds later, and a save takes longer. The saver is spared that SIGKILL while it is asked and not done
 * (bsd/kern/kern_sig.c), and reboot(2) commits APFS and waits for it, at most VAR_SHUTDOWN_MS, before it goes on
 * (bsd/kern/kern_shutdown.c). Nothing else is spared, and nothing is waited for when no save was asked.
 */
#define VAR_SHUTDOWN_MS 55000

int hakios_var_saver_shielded(int pid);
void hakios_var_save_shutdown_wait(void);

extern void loader_log_line(const char *line);
extern void apfs_rw_sync_all(void);    /* fs/apfs/apfs_rw.c */

int
hakios_var_saver_shielded(int pid)
{
	int state = __atomic_load_n(&ufs_var_save, __ATOMIC_ACQUIRE);
	int saver_pid = __atomic_load_n(&ufs_var_saver_pid, __ATOMIC_ACQUIRE);

	if (pid > 0 && pid == saver_pid && state == VAR_SAVE_WANTED) {
		loader_log_line("ufs: the data volume's saver is making its last save: that SIGKILL is not delivered\n");
		return 1;
	}
	return 0;
}

void
hakios_var_save_shutdown_wait(void)
{
	uint64_t waited = 0;
	char line[160];

	apfs_rw_sync_all();
	if (__atomic_load_n(&ufs_var_save, __ATOMIC_ACQUIRE) != VAR_SAVE_WANTED) {
		return;
	}
	snprintf(line, sizeof(line), "ufs: reboot(2): waiting for the data volume's last save (%llu bytes written so far)\n",
	    (unsigned long long)__atomic_load_n(&ufs_write_bytes, __ATOMIC_RELAXED));
	loader_log_line(line);
	while (__atomic_load_n(&ufs_var_save, __ATOMIC_ACQUIRE) == VAR_SAVE_WANTED && waited < VAR_SHUTDOWN_MS) {
		delay(50 * 1000);
		waited += 50;
	}
	snprintf(line, sizeof(line), "ufs: the data volume's last save %s after %llu ms (%llu bytes written)\n",
	    __atomic_load_n(&ufs_var_save, __ATOMIC_ACQUIRE) == VAR_SAVE_DONE ? "done" : "NOT DONE",
	    (unsigned long long)waited,
	    (unsigned long long)__atomic_load_n(&ufs_write_bytes, __ATOMIC_RELAXED));
	loader_log_line(line);
}

/* The claim on the store: 1 takes it, 0 gives it back; reading says which process holds it. */
static int
ufs_sysctl_var_busy(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = ufs_var_busy_pid, error, me = proc_selfpid();

	error = sysctl_io_number(req, value, sizeof(value), &value, NULL);
	if (error != 0 || req->newptr == 0) {
		return error;
	}
	lck_mtx_lock(&ufs_write_mtx);
	if (value == 1) {
		if (ufs_var_busy_pid != 0 && ufs_var_busy_pid != me) {
			proc_t held = proc_find(ufs_var_busy_pid);

			if (held != NULL) {
				proc_rele(held);
				lck_mtx_unlock(&ufs_write_mtx);
				return EBUSY;   /* another saver has it and is alive: one at a time */
			}
			printf("var_store: the claim on the store was left by process %d, which is gone\n",
			    ufs_var_busy_pid);
		}
		ufs_var_busy_pid = me;
	} else if (value == 0) {
		if (ufs_var_busy_pid == me || ufs_var_busy_pid == 0) {
			ufs_var_busy_pid = 0;
		} else {
			error = EPERM;
		}
	} else {
		error = EINVAL;
	}
	lck_mtx_unlock(&ufs_write_mtx);
	return error;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, var_busy, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    ufs_sysctl_var_busy, "I", "the claim a writer of /dev/rufs_darwin must hold: 1 takes it, 0 gives it back");

/* what was stored so far is stored, and seen by core 0, before what follows (the loader reads the page there) */
static inline void
ufs_barrier(void)
{
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile ("dmb sy" ::: "memory");
#else
	__asm__ volatile ("" ::: "memory");     /* (the host tests on another processor) */
#endif
}

/*
 * What the page says of its buffer and its partitions is divided by and counted with in every request.
 * Why a page is not one to use, or NULL: a buffer that is not whole blocks, a partition whose block
 * size is not a power of two that fits the buffer, whose size in bytes is more than 64 bits hold, or
 * whose name has no end.
 */
static const char *
ufs_page_wrong(void)
{
	uint32_t buffer = ufs_page->buffer_size;

	if (ufs_page->buffer_pa == 0 || buffer < 4096 || buffer % 4096 != 0) {
		return "its buffer is not whole blocks of 4096 bytes";
	}
	for (uint32_t i = 0; i < ufs_page->parts; i++) {
		uint32_t bs = ufs_page->part[i].block_size;

		if (bs < 512 || bs > buffer || (bs & (bs - 1)) != 0) {
			return "a partition's block size is not a power of two from 512 up to the buffer's size";
		}
		if (ufs_page->part[i].blocks > UINT64_MAX / bs) {
			return "a partition's size in bytes is more than 64 bits hold";
		}
		if (memchr((const void *)ufs_page->part[i].name, 0, sizeof(ufs_page->part[i].name)) == NULL) {
			return "a partition's name has no end";
		}
	}
	return NULL;
}

/*
 * Native blocks [lba, lba + count) of partition part, one request of at most the buffer's size:
 * read into dst, or, with src, written from there. Called with ufs_lock held.
 */
static int
ufs_request(uint32_t op, uint32_t part, uint64_t lba, uint64_t count, uint8_t *dst, const uint8_t *src)
{
	uint64_t bytes = count * ufs_page->part[part].block_size, started, waited_ms = 0;
	uint32_t seq;
	int64_t status;

	if (op == BLOCK_OP_WRITE && (ufs_ro_latched || !UFS_OWN)) {
		ufs_write_refused++;
		return EPERM;
	}
	if (ufs_dead || ufs_closing) {
		return EIO;
	}
	seq = ++ufs_seq;
	if (op == BLOCK_OP_READ) {
		if (part == ufs_last_part && lba == ufs_last_end) {
			ufs_sequential++;
		}
		ufs_last_part = part;
		ufs_last_end = lba + count;
	} else {
		/*
		 * The data into the buffer and out of this core's cache before the request is raised:
		 * core 0 drops its own lines of the buffer and hands it to UEFI's driver.
		 */
		memcpy(ufs_buffer, src, (size_t)bytes);
		FlushPoC_DcacheRegion((vm_offset_t)ufs_buffer, (size_t)bytes);
		ufs_last_part = ~0u;
	}
	ufs_page->ask.part = part;
	ufs_page->ask.lba = lba;
	ufs_page->ask.count = count;
	ufs_page->ask.op = op;
	/*
	 * The run may have begun to end since ufs_closing was looked at above -- a write's bytes
	 * were being copied into the buffer meanwhile -- and hakios_ufs_close, having found nothing
	 * asked, may be on its way back to the loader already: a request raised now would be
	 * served after the kernel is gone (in the next run, from a buffer the loader has filled with
	 * its own reads by then: a write of whatever is in it). So this says it is asking first, and
	 * looks again after: the closing side says it is closing first and looks at this after, and
	 * with a barrier between on both sides, one of the two sees the other.
	 */
	ufs_asking = true;
	ufs_barrier();
	if (ufs_closing) {
		ufs_asking = false;
		return EIO;
	}
	ufs_page->ask.request = seq;
	ufs_barrier();

	started = mach_absolute_time();
	while (ufs_page->answer.answered != seq) {
		/* spin briefly for a quick answer, then sleep a millisecond at a time */
		uint64_t us;

		absolutetime_to_nanoseconds(mach_absolute_time() - started, &us);
		us /= 1000;
		if (us < 2000) {
			/* the answer to a small request comes in tens of microseconds: look often */
			__builtin_arm_yield();
			continue;
		}
		IOSleep(1);
		if (++waited_ms > UFS_TIMEOUT_MS) {
			/* no answer: the loader is gone or stuck; nothing more is asked of it */
			printf("ufs: no answer from the loader to request %u in %u s: the storage is off from now on\n",
			    seq, UFS_TIMEOUT_MS / 1000);
			ufs_dead = true;
			ufs_errors++;
			ufs_asking = false;     /* (what is not answered is still waited for: request != answered) */
			return EIO;
		}
	}
	ufs_asking = false;
	ufs_barrier();
	{
		uint64_t ns;

		absolutetime_to_nanoseconds(mach_absolute_time() - started, &ns);
		ufs_wait_us += ns / 1000;
	}
	status = ufs_page->answer.status;
	if (status != 0) {
		printf("ufs: %s: blocks %llu..%llu: the loader's %s failed (status %llx)\n",
		    ufs_page->part[part].name, lba, lba + count - 1,
		    op == BLOCK_OP_WRITE ? "write" : "read", (uint64_t)status);
		ufs_errors++;
		return EIO;
	}
	if (op == BLOCK_OP_WRITE) {
		/* the loader has read the blocks back and found them the same */
		ufs_writes++;
		ufs_write_bytes += bytes;
		return 0;
	}
	started = mach_absolute_time();
	/*
	 * The buffer is mapped cacheable here (copying out of an uncached mapping went at 870 MB/s,
	 * as slow as the storage itself). Core 0 cleans and invalidates it after every read, and this
	 * side only ever fills it for a write of its own and cleans its lines then; whatever this
	 * core may still hold of an earlier request -- a line brought in by a prefetch, say -- goes
	 * before the copy.
	 */
	FlushPoC_DcacheRegion((vm_offset_t)ufs_buffer, (size_t)bytes);
	memcpy(dst, ufs_buffer, (size_t)bytes);
	{
		uint64_t ns;

		absolutetime_to_nanoseconds(mach_absolute_time() - started, &ns);
		ufs_copy_us += ns / 1000;
	}
	ufs_requests++;
	ufs_bytes += bytes;
	if (bytes <= 4096) {
		ufs_small++;
	} else if (bytes <= 65536) {
		ufs_medium++;
	} else {
		ufs_large++;
	}
	return 0;
}

/* One of this driver's devices (block or character): a request to it costs tens of microseconds */
bool
hakios_ufs_dev(dev_t dev)
{
	return ufs_ready && ((ufs_bmajor >= 0 && major(dev) == ufs_bmajor) ||
	       (ufs_cmajor >= 0 && major(dev) == ufs_cmajor));
}

/*
 * Where the time of reading the storage went, so far: waiting for core 0's answer (of which
 * the loader's own clock says how long ReadBlocks itself took) and copying out of its buffer.
 */
void
hakios_ufs_report(const char *when)
{
	uint64_t loader_ns = 0;

	if (!ufs_ready) {
		return;
	}
	ufshc_report(when);
	absolutetime_to_nanoseconds(ufs_page->answer.ticks, &loader_ns);
	printf("ufs: %s: %llu requests (%llu of 4 KB or less, %llu to 64 KB, %llu more; %llu right after "
	    "the one before), %llu errors, %llu bytes; waiting %llu ms, of it in ReadBlocks %llu ms; "
	    "copying %llu ms\n", when, ufs_requests, ufs_small, ufs_medium, ufs_large, ufs_sequential,
	    ufs_errors, ufs_bytes, ufs_wait_us / 1000, loader_ns / 1000000, ufs_copy_us / 1000);
	if (ufs_async != 0 || ufs_async_inline != 0) {
		printf("ufs: %s: %llu requests that do not wait served by this driver's threads (%llu waiting at most), %llu in the "
		    "thread that asked, the queue full\n", when, ufs_async, ufs_queue_most, ufs_async_inline);
	}
	if (ufs_write_part >= 0 || ufs_writes != 0 || ufs_write_refused != 0) {
		printf("ufs: %s: %llu writes into darwin, %llu bytes, read back by the loader; %llu did not "
		    "finish, %llu refused here\n", when, ufs_writes, ufs_write_bytes, ufs_write_errors,
		    ufs_write_refused);
	}
}

static uint64_t
ufs_part_bytes(uint32_t part)
{
	return ufs_page->part[part].blocks * ufs_page->part[part].block_size;
}

/*
 * Bytes [offset, offset + len) of partition part into dst, whatever their alignment, through the
 * loader: the native blocks that cover them are read a buffer at a time and the wanted bytes
 * copied out.
 */
static int
ufs_read_mailbox(uint32_t part, uint64_t offset, uint8_t *dst, uint64_t len)
{
	uint64_t nbs = ufs_page->part[part].block_size, per = ufs_buffer_size / nbs;
	static uint8_t *bounce;
	int error = 0;

	if (bounce == NULL) {
		bounce = kalloc_data(ufs_buffer_size, Z_WAITOK);
		if (bounce == NULL) {
			return ENOMEM;
		}
	}
	lck_mtx_lock(&ufs_lock);
	if (ufshc_list_in()) {
		/* this kernel's own transfer list is in the controller: UEFI's driver must not be asked to ring */
		if (ufs_mailbox_refused++ < 4) {
			printf("ufs: %s: not asked of the loader while this kernel's own transfer list is in\n",
			    ufs_page->part[part].name);
		}
		lck_mtx_unlock(&ufs_lock);
		return EIO;
	}
	while (len > 0 && error == 0) {
		uint64_t first = offset / nbs, skip = offset % nbs;
		uint64_t count = (skip + len + nbs - 1) / nbs, take;

		if (count > per) {
			count = per;
		}
		take = count * nbs - skip;
		if (take > len) {
			take = len;
		}
		if (skip == 0 && take == count * nbs) {
			error = ufs_request(BLOCK_OP_READ, part, first, count, dst, NULL);   /* whole blocks: straight in */
		} else {
			error = ufs_request(BLOCK_OP_READ, part, first, count, bounce, NULL);
			if (error == 0) {
				memcpy(dst, bounce + skip, (size_t)take);
			}
		}
		offset += take;
		dst += take;
		len -= take;
	}
	lck_mtx_unlock(&ufs_lock);
	return error;
}

/* Bytes [offset, offset + len) of the DSU image through its extents on userdata's unit */
static int
ufs_read_dsu_native(uint64_t offset, uint8_t *dst, uint64_t len)
{
	uint32_t lo = 0, hi = ufs_dsu_n;

	if (!ufs_dsu_native || ufs_dsu_n == 0 || offset > ufs_dsu_bytes || len > ufs_dsu_bytes - offset) {
		return EINVAL;
	}
	while (hi - lo > 1) {
		uint32_t mid = lo + (hi - lo) / 2;

		if (ufs_dsu_ext[mid].image_at <= offset) {
			lo = mid;
		} else {
			hi = mid;
		}
	}
	for (; len > 0; lo++) {
		const struct ufs_dsu_extent *e;
		uint64_t in, piece;
		int error;

		if (lo >= ufs_dsu_n) {
			return EIO;
		}
		e = &ufs_dsu_ext[lo];
		if (offset < e->image_at || offset - e->image_at >= e->len) {
			return EIO;
		}
		in = offset - e->image_at;
		piece = e->len - in < len ? e->len - in : len;
		error = ufshc_read(ufs_dsu_lun, e->unit_at + in, dst, piece);
		if (error != 0) {
			return error;
		}
		offset += piece;
		dst += piece;
		len -= piece;
	}
	return 0;
}

/* The same, through this kernel's own driver: the partition's unit, from where it begins there */
static int
ufs_read_native(uint32_t part, uint64_t offset, uint8_t *dst, uint64_t len)
{
	if (part >= ufs_parts || ufs_lun[part] == 0xff) {
		return ENXIO;
	}
	if (part == ufs_dsu_part && ufs_dsu_native) {
		return ufs_read_dsu_native(offset, dst, len);
	}
	return ufshc_read(ufs_lun[part], ufs_lun_offset[part] + offset, dst, len);
}

/* ---- staged native writes (ufs_nw=1 dry-run, ufs_nw=2 shadow CRC, ufs_nwr=1 real native write) ---- */

static int
ufs_dsu_pieces(uint64_t offset, uint64_t len, int (*fn)(void *arg, uint8_t lun, uint64_t lba, uint64_t blocks, uint64_t at),
    void *arg)
{
	uint32_t lo = 0, hi = ufs_dsu_n;
	uint64_t done = 0;

	if (!ufs_dsu_native || ufs_dsu_n == 0 || offset > ufs_dsu_bytes || len > ufs_dsu_bytes - offset) {
		return EINVAL;
	}
	while (hi - lo > 1) {
		uint32_t mid = lo + (hi - lo) / 2;

		if (ufs_dsu_ext[mid].image_at <= offset) {
			lo = mid;
		} else {
			hi = mid;
		}
	}
	for (; done < len; lo++) {
		const struct ufs_dsu_extent *e;
		uint64_t in, piece, unit_at;
		int error;

		if (lo >= ufs_dsu_n) {
			return EIO;
		}
		e = &ufs_dsu_ext[lo];
		if (offset + done < e->image_at || offset + done - e->image_at >= e->len) {
			return EIO;
		}
		in = offset + done - e->image_at;
		piece = e->len - in < len - done ? e->len - in : len - done;
		if (e->len > UINT64_MAX - e->unit_at || in > UINT64_MAX - e->unit_at) {
			return EIO;
		}
		unit_at = e->unit_at + in;
		if (unit_at % 4096 != 0 || piece % 4096 != 0) {
			return EINVAL;
		}
		error = fn(arg, ufs_dsu_lun, unit_at / 4096, piece / 4096, done);
		if (error != 0) {
			return error;
		}
		done += piece;
	}
	return 0;
}

/* Split [offset, offset + len) of ufs_write_part into whole-block LUN pieces (multi-extent DSU or contiguous GPT LUN 0) */
static int
ufs_write_pieces(uint64_t offset, uint64_t len, int (*fn)(void *arg, uint8_t lun, uint64_t lba, uint64_t blocks, uint64_t at),
    void *arg)
{
	uint64_t unit_at;

	if (ufs_write_part < 0 || offset % 4096 != 0 || len == 0 || len % 4096 != 0) {
		return EINVAL;
	}
	if ((uint32_t)ufs_write_part == ufs_dsu_part && ufs_dsu_native) {
		return ufs_dsu_pieces(offset, len, fn, arg);
	}
	if (ufs_lun[ufs_write_part] != 0 || ufs_lun_offset[ufs_write_part] % 4096 != 0 ||
	    offset > ufs_part_bytes((uint32_t)ufs_write_part) || len > ufs_part_bytes((uint32_t)ufs_write_part) - offset) {
		return EINVAL;
	}
	unit_at = ufs_lun_offset[ufs_write_part] + offset;
	return fn(arg, ufs_lun[ufs_write_part], unit_at / 4096, len / 4096, 0);
}

struct ufs_nw_dry {
	uint64_t offset, len;
	uint32_t pieces, refused;
	uint8_t lun;
	uint64_t first, blocks;
};

static int
ufs_nw_dry_piece(void *arg, uint8_t lun, uint64_t lba, uint64_t blocks, __unused uint64_t at)
{
	struct ufs_nw_dry *d = arg;

	if (d->pieces++ == 0) {
		d->lun = lun;
		d->first = lba;
		d->blocks = blocks;
	}
	if (ufshc_write_check(ufs_plan, ufs_plan_n, lun, lba, blocks) != 0) {
		d->refused++;
	}
	return 0;
}

static void
ufs_nw_dry(uint64_t offset, uint64_t len)
{
	struct ufs_nw_dry d = { .offset = offset, .len = len };
	int error = ufs_write_pieces(offset, len, ufs_nw_dry_piece, &d);

	ufs_nw_planned++;
	ufs_nw_pieces += d.pieces;
	if (error != 0 || d.refused != 0) {
		ufs_nw_refused++;
	}
	if (ufs_nw_planned <= 16 || error != 0 || (d.refused != 0 && ufs_nw_refused <= 16)) {
		printf("ufs: nw dry run: darwin bytes %llu..%llu -> %u pieces, the first LUN %u blocks %llu..%llu: %s\n", offset,
		    offset + len - 1, d.pieces, d.lun, d.first, d.first + d.blocks - 1, error != 0 ? "NOT CUT INTO WHOLE BLOCKS" :
		    d.refused != 0 ? "REFUSED by the whitelist" : "would be written natively (WRITE(10) FUA, then SYNCHRONIZE CACHE)");
	}
}

static void
ufs_shadow_add(uint64_t offset, const uint8_t *src, uint64_t len)
{
	if (ufs_shadow == NULL) {
		ufs_shadow = kalloc_data(UFS_SHADOW_MAX * sizeof(*ufs_shadow), Z_WAITOK | Z_ZERO);
		if (ufs_shadow == NULL) {
			ufs_shadow_dropped++;
			return;
		}
	}
	for (uint32_t i = 0; i < ufs_shadow_n; i++) {
		if (!ufs_shadow[i].stale && ufs_shadow[i].offset < offset + len && offset < ufs_shadow[i].offset + ufs_shadow[i].len) {
			ufs_shadow[i].stale = true;
		}
	}
	if (ufs_shadow_n == UFS_SHADOW_MAX) {
		ufs_shadow_dropped++;
		return;
	}
	ufs_shadow[ufs_shadow_n].offset = offset;
	ufs_shadow[ufs_shadow_n].len = len;
	ufs_shadow[ufs_shadow_n].crc = crc32(0, src, (size_t)len);
	ufs_shadow[ufs_shadow_n].stale = false;
	ufs_shadow_n++;
}

static void
ufs_shadow_check(void)
{
	uint64_t chunk = 1u << 20, bad_before = ufs_shadow_bad, ranges = 0;
	uint8_t *b;

	if (ufs_shadow_n == 0 || ufs_write_part < 0) {
		return;
	}
	b = kalloc_data(chunk, Z_WAITOK);
	if (b == NULL) {
		return;
	}
	for (uint32_t i = 0; i < ufs_shadow_n; i++) {
		struct ufs_shadow *s = &ufs_shadow[i];
		uint32_t crc = 0;
		int error = 0;

		if (s->stale) {
			continue;
		}
		for (uint64_t at = 0; at < s->len && error == 0; at += chunk) {
			uint64_t n = s->len - at < chunk ? s->len - at : chunk;

			error = ufs_read_native((uint32_t)ufs_write_part, s->offset + at, b, n);
			if (error == 0) {
				crc = crc32(crc, b, (size_t)n);
			}
		}
		ranges++;
		ufs_shadow_checked++;
		ufs_shadow_bytes += s->len;
		if (error != 0 || crc != s->crc) {
			if (ufs_shadow_bad++ < 8) {
				printf("ufs: nw shadow: darwin bytes %llu..%llu read back natively %s (CRC %08x, the loader was given %08x)\n",
				    s->offset, s->offset + s->len - 1, error != 0 ? "FAILED" : "DIFFERENT", crc, s->crc);
			}
		}
	}
	printf("ufs: nw shadow: %llu ranges the loader wrote read back natively: %s (%llu ranges, %llu MB, %llu different so far; "
	    "%llu not kept: too many)\n", ranges, ufs_shadow_bad == bad_before ? "all the same" : "SOME DIFFERENT",
	    ufs_shadow_checked, ufs_shadow_bytes >> 20, ufs_shadow_bad, ufs_shadow_dropped);
	ufs_shadow_n = 0;
	kfree_data(b, chunk);
}

struct ufs_nw_real {
	const uint8_t *src;
	uint8_t lun;
};

static int
ufs_nw_real_piece(void *arg, uint8_t lun, uint64_t lba, uint64_t blocks, uint64_t at)
{
	struct ufs_nw_real *r = arg;

	r->lun = lun;
	return ufshc_write(lun, lba, r->src + at, blocks);
}

/*
 * Whole blocks [offset, offset + len) of ufs_write_part from src, natively: every piece written via WRITE(10)+FUA,
 * SYNCHRONIZE CACHE(10), then read back natively and compared byte-for-byte. Any failure or mismatch returns an error
 * so the caller immediately disables native writes for the rest of the run.
 */
static int
ufs_write_native(uint64_t offset, const uint8_t *src, uint64_t len)
{
	struct ufs_nw_real r = { .src = src, .lun = 0xff };
	uint64_t chunk = 1u << 20;
	uint8_t *b;
	int error;

	if (ufs_ro_latched) {
		return EPERM;
	}
	if (ufs_write_part < 0 || offset / 4096 < UFS_WRITE_FIRST) {
		return EROFS;
	}
	error = ufs_write_pieces(offset, len, ufs_nw_real_piece, &r);
	if (error == 0) {
		error = ufshc_sync(r.lun);
	}
	if (error != 0) {
		printf("ufs: nw: darwin bytes %llu..%llu: the native write FAILED (%d)\n", offset, offset + len - 1, error);
		return error;
	}
	b = kalloc_data(chunk, Z_WAITOK);
	if (b == NULL) {
		return ENOMEM;
	}
	for (uint64_t at = 0; at < len && error == 0; at += chunk) {
		uint64_t n = len - at < chunk ? len - at : chunk;

		error = ufs_read_native((uint32_t)ufs_write_part, offset + at, b, n);
		if (error == 0 && memcmp(b, src + at, (size_t)n) != 0) {
			printf("ufs: nw: darwin bytes %llu..%llu read back natively DIFFERENT\n", offset + at, offset + at + n - 1);
			error = EIO;
		}
	}
	kfree_data(b, chunk);
	if (error == 0) {
		ufs_nw_native++;
		ufs_nw_native_bytes += len;
	}
	return error;
}

/* The switches of lists, with the loader's mailbox held: nothing is asked of UEFI meanwhile */
static int
ufs_native_in(bool prove)
{
	int error;

	lck_mtx_lock(&ufs_lock);
	/* (a loader that did not answer may still be inside UEFI's driver) */
	error = ufs_dead ? EIO : ufshc_switch_in(prove);
	lck_mtx_unlock(&ufs_lock);
	return error;
}

static int
ufs_native_out(const char *why)
{
	int error;

	lck_mtx_lock(&ufs_lock);
	error = ufshc_switch_out(why);
	lck_mtx_unlock(&ufs_lock);
	return error;
}

/* The way chosen (ufs_native=, kern.hakios.ufs_native); if this kernel's own fails, the loader's */
static int
ufs_read(uint32_t part, uint64_t offset, uint8_t *dst, uint64_t len)
{
	int error;

	if (ufs_native_on && ufs_lun[part] != 0xff) {
		error = ufs_read_native(part, offset, dst, len);
		if (error == 0) {
			return 0;
		}
		if (!ufs_write_busy) {
			/* (with the list out for a write of ours, not broken: this read just goes the other way) */
			if (ufs_native_on) {
				ufs_native_on = false;
				ufs_native_fallbacks++;
				printf("ufs: %s: bytes %llu..%llu: this kernel's own read failed (%d); through the loader from now on\n",
				    ufs_page->part[part].name, offset, offset + len - 1, error);
			}
			ufs_native_out("a read failed");
		}
	}
	error = ufs_read_mailbox(part, offset, dst, len);
	if (error != 0 && ufs_lun[part] != 0xff && ufshc_list_in()) {
		/*
		 * This kernel's own list went back in while the read waited for the loader's mailbox --
		 * the writing over (ufs_write_restore puts the list in with the mailbox held, and says
		 * reads may go through it only after), or kern.hakios.ufs_native=1 -- so the mailbox
		 * refused it, rightly, and the read goes through the list instead. Without this, every
		 * read that came in during the switch was an error for nothing (a page of the system
		 * volume, with DSU=2). A list that may be in but is not usable (lost, the path off)
		 * reads nothing here, and the error stands.
		 */
		error = ufs_read_native(part, offset, dst, len);
	}
	return error;
}

/*
 * Whole blocks [offset, offset + len) of the one partition that takes writes, from src, through
 * the loader. This kernel's own driver never writes -- its whitelist of commands has no write in
 * it -- so for the length of a write its transfer list goes out and UEFI's driver, which the
 * loader calls, has the controller again; reads meanwhile go through the loader too (ufs_read),
 * which is slower and right. Nothing of Darwin waits on this but the writer itself: the data volume
 * is in memory (ramfs) and only its copy for the next boot is written here.
 */
static int
ufs_write(uint32_t part, uint64_t offset, const uint8_t *src, uint64_t len)
{
	uint64_t nbs, per;
	int error = 0;

	if (ufs_ro_latched) {
		ufs_write_refused++;
		return EPERM;
	}
	if (!ufs_ready || ufs_write_part < 0 || part != (uint32_t)ufs_write_part) {
		ufs_write_refused++;
		return EROFS;
	}
	nbs = ufs_page->part[part].block_size;
	if (len == 0 || offset % nbs != 0 || len % nbs != 0) {
		return EINVAL;          /* whole blocks only: nothing is read before a write */
	}
	if (offset / nbs < UFS_WRITE_FIRST || offset > ufs_part_bytes(part) ||
	    len > ufs_part_bytes(part) - offset) {
		/* the Darwin volume, the cryptexes, and anything past the partition's end: never */
		ufs_write_refused++;
		return EROFS;
	}
	per = ufs_buffer_size / nbs;
	lck_mtx_lock(&ufs_write_mtx);
	/* ufs_nwr=1: natively with WRITE(10)+FUA + sync + readback verify; any failure disables native writes for the run */
	if (ufs_nwr_on) {
		error = ufs_write_native(offset, src, len);
		if (error == 0) {
			ufs_writes++;
			ufs_write_bytes += len;
			if (ufs_writes == 1 || ufs_writes % 1000 == 0) {
				printf("ufs: nw: %llu native writes so far (%llu MB), each read back the same, %llu failed\n",
				    ufs_writes, ufs_write_bytes >> 20, ufs_nw_bad);
			}
			lck_mtx_unlock(&ufs_write_mtx);
			return 0;
		}
		ufs_nwr_on = false;
		ufs_nw_bad++;
		ufshc_writes_enable(false);
		printf("ufs: nw: native writes OFF for the run after that (%d); falling back to loader\n", error);
		error = 0;
	}
	/*
	 * The list goes out once, at the first write, and comes back when the device is closed: a
	 * whole data volume is written a bufferful at a time, and switching the controller's list
	 * for each of those would say so a hundred times over and buy nothing. ufs_native_on is
	 * cleared first, so that a reader about to start goes the other way of its own accord; one
	 * already inside this kernel's driver gets an error and is sent the other way by
	 * ufs_write_busy.
	 */
	if (!ufs_write_out) {
		ufs_write_was_native = ufs_native_on;
		ufs_write_busy = true;
		ufs_write_out = true;
		if (ufs_write_was_native) {
			ufs_native_on = false;
			ufs_native_out("writing the data volume into darwin");
		}
	}
	while (len > 0 && error == 0) {
		uint64_t count = len / nbs;

		if (count > per) {
			count = per;
		}
		lck_mtx_lock(&ufs_lock);
		if (ufshc_list_in()) {
			/* it did not go out after all: UEFI's driver must not be asked to ring */
			error = EIO;
		} else {
			error = ufs_request(BLOCK_OP_WRITE, part, offset / nbs, count, NULL, src);
		}
		lck_mtx_unlock(&ufs_lock);
		if (error == 0 && ufs_nw == 1) {
			ufs_nw_dry(offset, count * nbs);
		} else if (error == 0 && ufs_nw == 2) {
			ufs_shadow_add(offset, src, count * nbs);
		}
		offset += count * nbs;
		src += count * nbs;
		len -= count * nbs;
	}
	lck_mtx_unlock(&ufs_write_mtx);
	if (error != 0) {
		ufs_write_errors++;
	}
	return error;
}

/* The writing over: this kernel's own transfer list back in, and reads through it again. */
static void
ufs_write_restore(void)
{
	lck_mtx_lock(&ufs_write_mtx);
	if (ufs_write_out) {
		if (ufs_write_was_native && ufs_native_in(true) == 0) {
			ufs_native_on = true;
			if (ufs_nw == 2) {
				ufs_shadow_check();
			}
		}
		ufs_write_busy = false;
		ufs_write_out = false;
	}
	lck_mtx_unlock(&ufs_write_mtx);
}

/* ---- the data volume: darwin from UFS_VAR_FIRST on ---- */

static uint32_t ufs_var_bsize = 4096;            /* what the device is counted in (spec_open sets 512, then back) */
static bool ufs_var_native;                     /* this kernel's own driver writes the window */
static uint8_t ufs_var_lun;
static uint64_t ufs_var_lba;                    /* the window's first block on its unit */
static uint64_t ufs_var_writes, ufs_var_write_bytes, ufs_var_flushes, ufs_var_reads, ufs_var_read_bytes;
static uint64_t ufs_var_loader_writes;          /* of the writes, those that went through the loader */
static LCK_MTX_DECLARE(ufs_var_mtx, &ufs_lck_grp);      /* a block read, patched and written: one at a time */

SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_var_writes, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_var_writes,
    "writes of the data volume (/dev/ufs_darwin_var)");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_var_write_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_var_write_bytes,
    "bytes written into the data volume");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_var_reads, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_var_reads,
    "reads of the data volume");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_var_read_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_var_read_bytes,
    "bytes read from the data volume");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_var_flushes, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_var_flushes,
    "the data volume's flushes of the flash's write cache");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_var_loader_writes, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_var_loader_writes,
    "writes of the data volume that went through the loader (this kernel's own driver not in)");

static bool
ufs_is_var(dev_t dev)
{
	return ufs_ready && (ufs_write_part >= 0 || ufs_var_dsu_on) && (uint32_t)minor(dev) == UFS_VAR_MINOR;
}

static uint64_t
ufs_var_bytes(void)
{
	if (ufs_var_dsu_on) {
		return ufs_dsu_var_bytes;
	}
	return ufs_part_bytes((uint32_t)ufs_write_part) - UFS_VAR_FIRST * 4096;
}

/* Bytes [offset, offset + len) read natively across LUN 0 userdata_gsi extents (no mailbox fallback) */
static int
ufs_dsu_var_read(uint64_t offset, uint8_t *dst, uint64_t len, uint32_t spin_us)
{
	uint32_t lo = 0, hi = ufs_dsu_var_n;

	if (!ufs_var_dsu_on || !ufs_native_on || ufs_dsu_var_ext == NULL || ufs_dsu_var_n == 0 ||
	    offset > ufs_dsu_var_bytes || len > ufs_dsu_var_bytes - offset) {
		return EINVAL;
	}
	if (len == 0) {
		return 0;
	}
	while (hi - lo > 1) {
		uint32_t mid = lo + (hi - lo) / 2;

		if (ufs_dsu_var_ext[mid].image_at <= offset) {
			lo = mid;
		} else {
			hi = mid;
		}
	}
	for (; len > 0; lo++) {
		const struct ufs_dsu_extent *e;
		uint64_t in, piece;
		int error;

		if (lo >= ufs_dsu_var_n) {
			return EIO;
		}
		e = &ufs_dsu_var_ext[lo];
		if (offset < e->image_at || offset - e->image_at >= e->len) {
			return EIO;
		}
		in = offset - e->image_at;
		piece = e->len - in < len ? e->len - in : len;
		error = spin_us != 0 ? ufshc_read_spin(0, e->unit_at + in, dst, piece, spin_us) :
		    ufshc_read(0, e->unit_at + in, dst, piece);
		if (error != 0) {
			return error;
		}
		offset += piece;
		dst += piece;
		len -= piece;
	}
	return 0;
}

/* Whole 4096-byte blocks [offset, offset + len) written natively into sealed LUN 0 userdata_gsi extents (no mailbox fallback) */
static int
ufs_dsu_var_write_blocks(uint64_t offset, const uint8_t *src, uint64_t len)
{
	uint32_t lo = 0, hi = ufs_dsu_var_n;
	uint64_t done = 0;

	if (ufs_ro_latched || !ufs_var_dsu_on || !ufs_nwr_on || !ufs_native_on || !ufshc_can_write()) {
		ufs_write_refused++;
		return EPERM;
	}
	if (ufs_dsu_var_ext == NULL || ufs_dsu_var_n == 0 ||
	    offset % 4096 != 0 || len == 0 || len % 4096 != 0 ||
	    offset > ufs_dsu_var_bytes || len > ufs_dsu_var_bytes - offset) {
		return EINVAL;
	}
	while (hi - lo > 1) {
		uint32_t mid = lo + (hi - lo) / 2;

		if (ufs_dsu_var_ext[mid].image_at <= offset) {
			lo = mid;
		} else {
			hi = mid;
		}
	}
	for (; done < len; lo++) {
		const struct ufs_dsu_extent *e;
		uint64_t in, piece, unit_at;
		int error;

		if (lo >= ufs_dsu_var_n) {
			return EIO;
		}
		e = &ufs_dsu_var_ext[lo];
		if (offset + done < e->image_at || offset + done - e->image_at >= e->len) {
			return EIO;
		}
		in = offset + done - e->image_at;
		piece = e->len - in < len - done ? e->len - in : len - done;
		if (e->len > UINT64_MAX - e->unit_at || in > UINT64_MAX - e->unit_at) {
			return EIO;
		}
		unit_at = e->unit_at + in;
		if (unit_at % 4096 != 0 || piece % 4096 != 0) {
			return EINVAL;
		}
		error = ufshc_write(0, unit_at / 4096, src + done, piece / 4096);
		if (error != 0) {
			printf("ufs: dsu var: native write failed (LUN 0 LBA %llu, %llu blks, err=%d); latching RO\n",
			    unit_at / 4096, piece / 4096, error);
			ufs_ro_latched = true;
			ufshc_writes_enable(false);
			ufshc_latch_ro();
			return error;
		}
		done += piece;
	}
	return 0;
}

/* Whole blocks: through this kernel's own driver when it is in, else through the loader (flushed, read back); caller holds ufs_var_mtx */
static int
ufs_var_write_blocks_locked(uint64_t offset, const uint8_t *p, uint64_t len)
{
	int error = ENXIO;

	if (ufs_ro_latched) {
		ufs_write_refused++;
		return EPERM;
	}
	if (ufs_var_dsu_on) {
		error = ufs_dsu_var_write_blocks(offset, p, len);
		if (error == 0) {
			os_atomic_inc(&ufs_var_writes, relaxed);
			os_atomic_add(&ufs_var_write_bytes, len, relaxed);
		}
		return error;
	}
	if (ufs_var_native && ufs_nwr_on && ufs_native_on && ufshc_can_write()) {
		if (offset % 4096 != 0 || len == 0 || len % 4096 != 0) {
			return EINVAL;
		}
		error = ufshc_write(ufs_var_lun, ufs_var_lba + offset / 4096, p, len / 4096);
	}
	if (error == ENXIO) {
		error = ufs_write((uint32_t)ufs_write_part, UFS_VAR_FIRST * 4096 + offset, p, len);
		ufs_write_restore();
		ufs_var_loader_writes++;
	}
	if (error == 0) {
		os_atomic_inc(&ufs_var_writes, relaxed);
		os_atomic_add(&ufs_var_write_bytes, len, relaxed);
	}
	return error;
}

static int
ufs_var_write_blocks(uint64_t offset, const uint8_t *p, uint64_t len)
{
	int error;

	lck_mtx_lock(&ufs_var_mtx);
	error = ufs_var_write_blocks_locked(offset, p, len);
	lck_mtx_unlock(&ufs_var_mtx);
	return error;
}

static int
ufs_var_flush(void)
{
	int error = 0;

	lck_mtx_lock(&ufs_var_mtx);
	if (ufs_ro_latched) {
		lck_mtx_unlock(&ufs_var_mtx);
		return EPERM;
	}
	if (ufs_var_dsu_on) {
		if (!ufs_nwr_on || !ufs_native_on || !ufshc_can_write()) {
			lck_mtx_unlock(&ufs_var_mtx);
			return EPERM;
		}
		error = ufshc_flush(0);
		if (error != 0) {
			printf("ufs: dsu var: native flush failed (LUN 0, err=%d); latching RO\n", error);
			ufs_ro_latched = true;
			ufshc_writes_enable(false);
			ufshc_latch_ro();
		} else {
			os_atomic_inc(&ufs_var_flushes, relaxed);
		}
		lck_mtx_unlock(&ufs_var_mtx);
		return error;
	}
	if (ufs_var_native && ufs_nwr_on && ufs_native_on && ufshc_can_write()) {
		error = ufshc_flush(ufs_var_lun);
	}
	/* (through the loader every write is flushed and read back before it is answered) */
	if (error == 0) {
		os_atomic_inc(&ufs_var_flushes, relaxed);
	}
	lck_mtx_unlock(&ufs_var_mtx);
	return error == ENXIO ? 0 : error;
}

/*
 * Bytes [offset, offset + len) of the data volume, read into p or written from it. A write of anything but whole
 * blocks of 4096 (the device may be counted in 512-byte ones) is made whole here: the blocks around it read,
 * patched, written.
 */
static int
ufs_var_io(bool write, uint64_t offset, uint8_t *p, uint64_t len)
{
	uint64_t size = ufs_var_bytes();
	uint8_t *bounce;
	int error = 0;

	if (offset > size || len > size - offset) {
		return EINVAL;
	}
	if (!write) {
		/* (through this kernel's own driver, looking at the request a while rather than sleeping: see hc_complete_spin) */
		if (ufs_var_dsu_on) {
			error = ufs_dsu_var_read(offset, p, len, 2000);
		} else {
			error = ENXIO;
			if (ufs_var_native && ufs_native_on) {
				error = ufshc_read_spin(ufs_var_lun, ufs_var_lba * 4096 + offset, p, len, 2000);
			}
			if (error == ENXIO) {
				error = ufs_read((uint32_t)ufs_write_part, UFS_VAR_FIRST * 4096 + offset, p, len);
			}
		}
		if (error == 0) {
			os_atomic_inc(&ufs_var_reads, relaxed);
			os_atomic_add(&ufs_var_read_bytes, len, relaxed);
		}
		return error;
	}
	if (offset % 4096 == 0 && len % 4096 == 0) {
		return ufs_var_write_blocks(offset, p, len);
	}
	bounce = kalloc_data(ufs_buffer_size, Z_WAITOK);
	if (bounce == NULL) {
		return ENOMEM;
	}
	lck_mtx_lock(&ufs_var_mtx);
	while (len > 0 && error == 0) {
		uint64_t first = offset & ~4095ULL, skip = offset - first;
		uint64_t avail = (uint64_t)ufs_buffer_size - skip;
		uint64_t take = len < avail ? len : avail;
		uint64_t span = (skip + take + 4095ULL) & ~4095ULL;

		error = ufs_var_dsu_on ? ufs_dsu_var_read(first, bounce, span, 2000) :
		    ufs_read((uint32_t)ufs_write_part, UFS_VAR_FIRST * 4096 + first, bounce, span);
		if (error == 0) {
			memcpy(bounce + skip, p, (size_t)take);
			error = ufs_var_write_blocks_locked(first, bounce, span);
		}
		offset += take;
		p += take;
		len -= take;
	}
	lck_mtx_unlock(&ufs_var_mtx);
	kfree_data(bounce, ufs_buffer_size);
	return error;
}

static void
ufs_var_strategy(buf_t bp)
{
	uint64_t offset = (uint64_t)buf_blkno(bp) * ufs_var_bsize, len = buf_count(bp), size = ufs_var_bytes();
	caddr_t mapped;
	int error;

	if (offset >= size) {
		buf_seterror(bp, offset == size ? 0 : EINVAL);
		buf_setresid(bp, buf_count(bp));
		buf_biodone(bp);
		return;
	}
	len = MIN(len, size - offset);
	/*
	 * cluster I/O hands over pages with no kernel address yet: buf_map_range() gives them one, this request's range
	 * alone. (buf_map() maps the whole UPL, and once: the cluster layer splits one UPL into several requests, which
	 * this driver's threads serve at once, and the second thread's map failed -- its request ended in an error and
	 * the UPL's pages were freed while the first still had them mapped: pmap_assert_free. buf_map_range() waits for
	 * the UPL's mapping to be free instead.)
	 */
	if ((error = buf_map_range(bp, &mapped)) == 0) {
		error = ufs_var_io(!(buf_flags(bp) & B_READ), offset, (uint8_t *)mapped, len);
		buf_unmap_range(bp);
	}
	buf_setresid(bp, (uint32_t)(buf_count(bp) - (error ? 0 : len)));
	if (error) {
		buf_seterror(bp, error);
	}
	buf_biodone(bp);
}

static int
ufs_var_ioctl(u_long cmd, caddr_t data)
{
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = ufs_var_bsize;
		return 0;
	case DKIOCSETBLOCKSIZE:
		if (*(uint32_t *)data < 512 || *(uint32_t *)data > 4096 ||
		    (*(uint32_t *)data & (*(uint32_t *)data - 1)) != 0) {
			return EINVAL;
		}
		ufs_var_bsize = *(uint32_t *)data;
		return 0;
	case DKIOCGETPHYSICALBLOCKSIZE:
		*(uint32_t *)data = 4096;
		return 0;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = ufs_var_bytes() / ufs_var_bsize;
		return 0;
	case DKIOCISWRITABLE:
		*(uint32_t *)data = 1;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
	case DKIOCGETMAXBLOCKCOUNTWRITE:
		*(uint64_t *)data = ufs_buffer_size / ufs_var_bsize;
		return 0;
	case DKIOCSYNCHRONIZE:
	case DKIOCSYNCHRONIZECACHE:
		return ufs_var_flush();
	default:
		return ENOTTY;
	}
}

/* A flush of the data volume for the kernel's own callers (bsd/miscfs/apfs, at a commit) */
int
hakios_ufs_var_flush(void)
{
	return ufs_ready && (ufs_write_part >= 0 || ufs_var_dsu_on) ? ufs_var_flush() : ENXIO;
}

/* ---- the devices ---- */

static int
ufs_open(dev_t dev, int flags, __unused int devtype, __unused proc_t p)
{
	if (ufs_is_var(dev)) {
		return 0;               /* the data volume: read and written */
	}
	if (!ufs_ready || (uint32_t)minor(dev) >= ufs_parts || (ufs_page->part[minor(dev)].flags & BLOCK_PART_UNIT)) {
		return ENXIO;
	}
	if (flags & FWRITE) {
		return EROFS;           /* a block device of this driver never writes */
	}
	return 0;
}

/* The same, for the character devices: the one partition that takes writes may be opened for them. */
static int
ufs_copen(dev_t dev, int flags, int devtype, proc_t p)
{
	if ((flags & FWRITE) && ufs_write_part >= 0 && (uint32_t)minor(dev) == (uint32_t)ufs_write_part) {
		flags &= ~FWRITE;
	}
	return ufs_open(dev, flags, devtype, p);        /* (the data volume's is opened for writing there) */
}

static int
ufs_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static void ufs_write_restore(void);

/* The last close of /dev/rufs_darwin ends the writing: this kernel's own transfer list goes back in. */
static int
ufs_cclose(dev_t dev, int flags, int devtype, proc_t p)
{
	if (ufs_write_part >= 0 && (uint32_t)minor(dev) == (uint32_t)ufs_write_part) {
		ufs_write_restore();
	}
	return ufs_close(dev, flags, devtype, p);
}

/* One request of the block device's, served in this thread: read, its residue and error set, done. */
static void
ufs_serve(buf_t bp)
{
	uint32_t part = (uint32_t)minor(buf_device(bp));
	uint64_t offset, len, size;
	caddr_t mapped;
	int error;

	if (ufs_is_var(buf_device(bp))) {
		ufs_var_strategy(bp);
		return;
	}
	if (!ufs_ready || part >= ufs_parts) {
		buf_seterror(bp, ENXIO);
		buf_biodone(bp);
		return;
	}
	if (!(buf_flags(bp) & B_READ)) {
		buf_seterror(bp, EROFS);         /* this device never writes */
		buf_biodone(bp);
		return;
	}
	size = ufs_part_bytes(part);
	offset = (uint64_t)buf_blkno(bp) * ufs_bsize[part];
	len = buf_count(bp);
	if (offset >= size) {
		buf_seterror(bp, offset == size ? 0 : EINVAL);
		buf_setresid(bp, buf_count(bp));
		buf_biodone(bp);
		return;
	}
	if (offset + len > size) {
		len = size - offset;
	}
	/*
	 * cluster I/O (file data through the page cache) hands over pages with no kernel address yet: buf_map_range()
	 * gives them one, as ufs_var_strategy() says why (for any other request it is buf_dataptr()), and
	 * buf_unmap_range() takes it back in this thread before the request is done.
	 */
	if ((error = buf_map_range(bp, &mapped)) == 0) {
		error = ufs_read(part, offset, (uint8_t *)mapped, len);
		buf_unmap_range(bp);
	}
	buf_setresid(bp, (uint32_t)(buf_count(bp) - (error ? 0 : len)));
	if (error) {
		buf_seterror(bp, error);
	}
	buf_biodone(bp);
}

/*
 * Requests that do not wait (B_ASYNC: the file system's read-ahead, the cluster layer's) are served
 * by a few threads of this driver's own, so that the thread that asked goes on, and one thread's
 * read-ahead has several reads in flight at once -- what the slots of this kernel's own UFS driver
 * are for. ufs_workers=N: the requests that do not wait (read-ahead) served by N threads of this
 * driver's own, up to 16 (default 4); 0: each in the thread that asks, as before. A request that
 * waits is served in its own thread all the same.
 */
#define UFS_QUEUE           128
static buf_t ufs_queue[UFS_QUEUE];
static uint32_t ufs_queue_head, ufs_queue_tail;  /* (ufs_queue_lock) */
static uint32_t ufs_workers = 4;
static bool ufs_workers_on;
static LCK_MTX_DECLARE(ufs_queue_lock, &ufs_lck_grp);

static void
ufs_worker(__unused void *arg, __unused wait_result_t wr)
{
	for (;;) {
		buf_t bp;

		lck_mtx_lock(&ufs_queue_lock);
		while (ufs_queue_head == ufs_queue_tail) {
			msleep(&ufs_queue_head, &ufs_queue_lock, PRIBIO, "ufsq", NULL);
		}
		bp = ufs_queue[ufs_queue_head++ % UFS_QUEUE];
		lck_mtx_unlock(&ufs_queue_lock);
		ufs_serve(bp);
	}
}

static void
ufs_strategy(buf_t bp)
{
	if ((buf_flags(bp) & B_ASYNC) && ufs_workers_on) {
		bool queued = false;

		lck_mtx_lock(&ufs_queue_lock);
		if (ufs_queue_tail - ufs_queue_head < UFS_QUEUE) {
			ufs_queue[ufs_queue_tail++ % UFS_QUEUE] = bp;
			ufs_async++;
			if (ufs_queue_tail - ufs_queue_head > ufs_queue_most) {
				ufs_queue_most = ufs_queue_tail - ufs_queue_head;
			}
			queued = true;
			wakeup_one((caddr_t)&ufs_queue_head);
		} else {
			ufs_async_inline++;     /* (the queue full: this one served here) */
		}
		lck_mtx_unlock(&ufs_queue_lock);
		if (queued) {
			return;
		}
	}
	ufs_serve(bp);
}

/* the threads that serve requests that do not wait (ufs_workers) */
static void
ufs_workers_start(void)
{
	unsigned started = 0;

	PE_parse_boot_argn("ufs_workers", &ufs_workers, sizeof(ufs_workers));
	for (uint32_t i = 0; i < ufs_workers && i < 16; i++) {
		thread_t thread;

		if (kernel_thread_start(ufs_worker, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
			started++;
		}
	}
	ufs_workers_on = started != 0;
	if (started != 0) {
		printf("ufs: %u threads serve the requests that do not wait (ufs_workers=0: each in the thread that asks)\n", started);
	}
}

static int
ufs_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int fflag, __unused proc_t p)
{
	uint32_t part = (uint32_t)minor(dev), native;

	if (ufs_is_var(dev)) {
		return ufs_var_ioctl(cmd, data);
	}
	if (!ufs_ready || part >= ufs_parts) {
		return ENXIO;
	}
	native = ufs_page->part[part].block_size;
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = ufs_bsize[part];
		return 0;
	case DKIOCSETBLOCKSIZE:
		/*
		 * spec_open() sets the block size to 512 to count the device in 512-byte blocks and
		 * then back, and treats a refusal as a broken device; reads are by byte here, so any
		 * power of two from 512 to the native block size will do.
		 */
		if (*(uint32_t *)data < 512 || *(uint32_t *)data > native ||
		    (*(uint32_t *)data & (*(uint32_t *)data - 1)) != 0) {
			return EINVAL;
		}
		ufs_bsize[part] = *(uint32_t *)data;
		return 0;
	case DKIOCGETPHYSICALBLOCKSIZE:
		*(uint32_t *)data = native;
		return 0;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = ufs_part_bytes(part) / ufs_bsize[part];
		return 0;
	case DKIOCISWRITABLE:
		*(uint32_t *)data = 0;  /* the block device, which is what a filesystem would ask */
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
		*(uint64_t *)data = ufs_buffer_size / ufs_bsize[part];
		return 0;
	default:
		return ENOTTY;
	}
}

static int
ufs_psize(dev_t dev)
{
	uint32_t part = (uint32_t)minor(dev);

	if (ufs_is_var(dev)) {
		return (int)ufs_var_bsize;
	}
	return ufs_ready && part < ufs_parts ? (int)ufs_bsize[part] : -1;
}

/*
 * A read of /dev/rufs_NAME: a bufferful at a time into memory of this kernel's and out to the
 * reader with uiomove. Not physio, which hands the driver the reader's own address to copy to --
 * and this kernel may not touch user memory itself (PAN): the copy has to go through uiomove.
 * Nothing of this driver is held while it does, for a fault in the reader's memory can come back
 * here as a read of the storage.
 */
static int
ufs_cread(dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t part = (uint32_t)minor(dev);
	uint64_t size, base = 0;
	uint8_t *bounce;
	int error = 0;
	bool var = ufs_is_var(dev);

	if (var) {
		if (!ufs_var_dsu_on) {
			part = (uint32_t)ufs_write_part;
			base = UFS_VAR_FIRST * 4096;
		}
	} else if (!ufs_ready || part >= ufs_parts) {
		return ENXIO;
	}
	size = var ? ufs_var_bytes() : ufs_part_bytes(part);
	if (uio_offset(uio) < 0) {
		return EINVAL;
	}
	bounce = kalloc_data(ufs_buffer_size, Z_WAITOK);
	if (bounce == NULL) {
		return ENOMEM;
	}
	while (error == 0 && uio_resid(uio) > 0 && (uint64_t)uio_offset(uio) < size) {
		uint64_t at = (uint64_t)uio_offset(uio), want = (uint64_t)uio_resid(uio);

		if (want > ufs_buffer_size) {
			want = ufs_buffer_size;
		}
		if (want > size - at) {
			want = size - at;
		}
		error = (var && ufs_var_dsu_on) ? ufs_dsu_var_read(at, bounce, want, 0) :
		    ufs_read(part, base + at, bounce, want);
		if (error == 0) {
			error = uiomove((caddr_t)bounce, (int)want, uio);
		}
	}
	kfree_data(bounce, ufs_buffer_size);
	return error;
}

/*
 * A write to /dev/rufs_darwin: whole blocks, out of user memory a bufferful at a time and into the
 * partition. Nothing of this driver is held while user memory is touched -- a fault there can come
 * back as a read of the storage -- so the bytes are taken first and written after.
 */
static int
ufs_cwrite(dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t part = (uint32_t)minor(dev);
	uint64_t nbs;
	uint8_t *bounce;
	int error = 0;
	bool var = ufs_is_var(dev);

	if (ufs_ro_latched) {
		ufs_write_refused++;
		return EPERM;
	}
	if (!var && (!ufs_ready || part >= ufs_parts || ufs_write_part < 0 || part != (uint32_t)ufs_write_part)) {
		return EROFS;
	}
	if (var) {
		/* the data volume (its formatting, from user space): whole blocks inside it */
		if (uio_offset(uio) < 0 || (uint64_t)uio_offset(uio) % 4096 != 0 || (uint64_t)uio_resid(uio) % 4096 != 0 ||
		    (uint64_t)uio_offset(uio) > ufs_var_bytes() || (uint64_t)uio_resid(uio) > ufs_var_bytes() - (uint64_t)uio_offset(uio)) {
			return EINVAL;
		}
		bounce = kalloc_data(ufs_buffer_size, Z_WAITOK);
		if (bounce == NULL) {
			return ENOMEM;
		}
		while (error == 0 && uio_resid(uio) > 0) {
			user_ssize_t want = MIN(uio_resid(uio), (user_ssize_t)ufs_buffer_size);
			off_t at = uio_offset(uio);

			error = uiomove((caddr_t)bounce, (int)want, uio);
			if (error == 0 && (error = ufs_var_write_blocks((uint64_t)at, bounce, (uint64_t)want)) != 0) {
				uio_setoffset(uio, at);
				uio_setresid(uio, uio_resid(uio) + want);
			}
		}
		kfree_data(bounce, ufs_buffer_size);
		if (error == 0) {
			error = ufs_var_flush();
		}
		return error;
	}
	if (ufs_var_busy_pid != proc_selfpid()) {
		/* one writer of the store at a time, and it says so first (kern.hakios.var_busy) */
		ufs_write_refused++;
		return EPERM;
	}
	nbs = ufs_page->part[part].block_size;
	if (uio_offset(uio) < 0 || (uint64_t)uio_offset(uio) % nbs != 0 || (uint64_t)uio_resid(uio) % nbs != 0) {
		return EINVAL;
	}
	bounce = kalloc_data(ufs_buffer_size, Z_WAITOK);
	if (bounce == NULL) {
		return ENOMEM;
	}
	while (error == 0 && uio_resid(uio) > 0) {
		user_ssize_t want = uio_resid(uio);
		off_t at = uio_offset(uio);

		if (want > (user_ssize_t)ufs_buffer_size) {
			want = (user_ssize_t)ufs_buffer_size;
		}
		error = uiomove((caddr_t)bounce, (int)want, uio);
		if (error == 0) {
			error = ufs_write(part, (uint64_t)at, bounce, (uint64_t)want);
			if (error != 0) {
				/* these bytes did not go in: the write is to say so, not to count them */
				uio_setoffset(uio, at);
				uio_setresid(uio, uio_resid(uio) + want);
			}
		}
	}
	kfree_data(bounce, ufs_buffer_size);
	return error;
}

static const struct bdevsw ufs_bdevsw = {
	.d_open     = ufs_open,
	.d_close    = ufs_close,
	.d_strategy = ufs_strategy,
	.d_ioctl    = ufs_ioctl,
	.d_dump     = eno_dump,
	.d_psize    = ufs_psize,
	.d_type     = D_DISK,
};

static const struct cdevsw ufs_cdevsw = {
	.d_open       = ufs_copen,
	.d_close      = ufs_cclose,
	.d_read       = ufs_cread,
	.d_write      = ufs_cwrite,
	.d_ioctl      = ufs_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

/*
 * The orderly end of a run, from osfmk/arm64/loader_return.c, in the thread that is about to hand
 * control back: ask the saver for the data volume and wait for it, so that a run need not have
 * been told to save. Bounded, and only when a saver registered -- the loader goes on feeding the
 * watchdog for a minute past the run's own budget, and the host waits a hundred seconds past it,
 * so twenty seconds here is well inside both. Nothing else of the way out has happened yet: the
 * GPU, the DSPs and this kernel's transfer list are still as the run had them.
 */
void
hakios_var_save_on_return(void)
{
	/* the data volume on the flash (apfs_rw.c): its last changes committed, while the system is still whole */
	apfs_rw_sync_all();
	uint32_t ms = VAR_SAVE_MS;
	uint64_t waited = 0;

	if (!ufs_ready || ufs_write_part < 0 || ufs_var_save != VAR_SAVE_IDLE) {
		return;
	}
	PE_parse_boot_argn("var_save_ms", &ms, sizeof(ms));
	printf("var_store: the run is ending: the data volume is asked for\n");
	ufs_var_save = VAR_SAVE_WANTED;
	while (ufs_var_save != VAR_SAVE_DONE && waited < ms) {
		IOSleep(20);
		waited += 20;
	}
	if (ufs_var_save == VAR_SAVE_DONE) {
		/* what it made of it is in its own lines: this only says it answered */
		printf("var_store: the saver has finished after %llu ms\n", waited);
	} else {
		printf("var_store: the saver did not answer in %u ms: the store keeps what it had\n", ms);
	}
}

/* ---- the check: the partitions there are images of, hashed as the loader hashes them ---- */

static const struct {
	const char *name;
	uint64_t bytes;
} ufs_references[] = {
	{ "bluetooth", 503808 }, { "abl", 208896 }, { "aop", 208896 }, { "xbl", 3706880 },
	{ "tz", 3710976 }, { "hyp", 3653632 }, { "dsp", 67108864 }, { "modem", 214265856 },
};

static bool
ufs_is_reference(const char *name, const char *ref)
{
	size_t n = strlen(ref);

	return strncmp(name, ref, n) == 0 &&
	       (name[n] == 0 || (name[n] == '_' && (name[n + 1] == 'a' || name[n + 1] == 'b') && name[n + 2] == 0));
}

static void
ufs_check(void *arg, __unused wait_result_t wr)
{
	uint8_t *chunk = kalloc_data(1 << 20, Z_WAITOK);

	/*
	 * Not at once: what the kernel prints in its first minute or so does not come back with the
	 * log on the phone (the first line that does is from long after this driver has started), so
	 * the check waits until it will be read -- unless it runs right at the start (ufs_check=2, then
	 * back to the loader: the log is short).
	 */
	if (arg == NULL) {
		IOSleep(40000);
	}
	printf("ufs: check: %u partitions of the phone's storage, read through %s\n", ufs_parts,
	    ufs_native_on ? "this kernel's own UFS driver" : "the loader's page");
	for (uint32_t part = 0; chunk != NULL && part < ufs_parts; part++) {
		for (unsigned r = 0; r < sizeof(ufs_references) / sizeof(ufs_references[0]); r++) {
			uint64_t h = 0xcbf29ce484222325ULL, done = 0, started = mach_absolute_time(), ns;
			uint64_t bytes = ufs_references[r].bytes;
			int error = 0;

			if (!ufs_is_reference((const char *)ufs_page->part[part].name, ufs_references[r].name)) {
				continue;
			}
			while (done < bytes && error == 0) {
				uint64_t n = bytes - done < (1 << 20) ? bytes - done : (1 << 20);

				error = ufs_read(part, done, chunk, n);
				for (uint64_t i = 0; error == 0 && i < n; i++) {
					h = (h ^ chunk[i]) * 0x100000001b3ULL;
				}
				done += n;
			}
			absolutetime_to_nanoseconds(mach_absolute_time() - started, &ns);
			if (error) {
				printf("ufs: check %s: read failed (%d)\n", ufs_page->part[part].name, error);
			} else {
				printf("ufs: check %s: fnv %llx over %llu bytes, %llu ms\n", ufs_page->part[part].name,
				    h, bytes, ns / 1000000);
			}
		}
	}
	if (chunk != NULL) {
		kfree_data(chunk, 1 << 20);
	}
	printf("ufs: check done: %llu requests, %llu errors, %llu bytes, %llu ms waiting\n",
	    ufs_requests, ufs_errors, ufs_bytes, ufs_wait_us / 1000);
}

/*
 * ufs_bench=1: what one request through the loader costs, by size. The partition "darwin" is
 * read from the front, a different stretch for every size so that nothing the storage itself may
 * have kept is read twice; for each size, MB/s and microseconds a request, split into the time
 * core 0 spent in ReadBlocks (its clock in the page, read before and after), the rest of waiting
 * for its answer (noticing the request, answering), and copying out of its buffer.
 */
static void
ufs_bench(__unused void *arg, __unused wait_result_t wr)
{
	static const uint32_t sizes[] = { 4096, 16384, 65536, 262144, 1048576, 4194304 };
	uint8_t *dst = kalloc_data(ufs_buffer_size, Z_WAITOK);
	uint32_t part = BLOCK_MAX_PARTS;
	uint64_t base = 0;

	for (uint32_t i = 0; i < ufs_parts; i++) {
		if (strcmp((const char *)ufs_page->part[i].name, "darwin") == 0) {
			part = i;
		}
	}
	if (dst == NULL || part == BLOCK_MAX_PARTS) {
		printf("ufs: bench: no partition darwin, or no memory\n");
		return;
	}
	for (unsigned z = 0; z < sizeof(sizes) / sizeof(sizes[0]); z++) {
		uint64_t total = sizes[z] <= 16384 ? (16ULL << 20) : (128ULL << 20), done = 0, n = 0;
		uint64_t wait0 = ufs_wait_us, copy0 = ufs_copy_us, loader0 = ufs_page->answer.ticks;
		uint64_t started = mach_absolute_time(), ns, loader_ns;
		int error = 0;

		while (done < total && error == 0) {
			error = ufs_read(part, base + done, dst, sizes[z]);
			done += sizes[z];
			n++;
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - started, &ns);
		absolutetime_to_nanoseconds(ufs_page->answer.ticks - loader0, &loader_ns);
		printf("ufs: bench: %7u bytes a request: %4llu MB/s, %llu requests, %llu us each: "
		    "ReadBlocks %llu, the rest of waiting %llu, copying %llu%s\n", sizes[z],
		    ns ? (done * 1000ULL) / ns : 0, n, ns / 1000 / n, loader_ns / 1000 / n,
		    (ufs_wait_us - wait0 - loader_ns / 1000) / n, (ufs_copy_us - copy0) / n,
		    error ? " (an error)" : "");
		base += total;
	}
	kfree_data(dst, ufs_buffer_size);
	hakios_ufs_report("after the bench");
}

/* ---- this kernel's own driver: which unit is which, and whether it reads what the loader reads ---- */

static uint64_t
ufs_fnv(uint64_t h, const uint8_t *p, uint64_t n)
{
	for (uint64_t i = 0; i < n; i++) {
		h = (h ^ p[i]) * 0x100000001b3ULL;
	}
	return h;
}

static uint32_t
ufs_entry(const char *name)
{
	for (uint32_t i = 0; i < ufs_parts; i++) {
		if (strcmp((const char *)ufs_page->part[i].name, name) == 0) {
			return i;
		}
	}
	return BLOCK_MAX_PARTS;
}

/*
 * For the kernel's own drivers (the modem's file systems, board/mpss.c): bytes [offset, offset + len)
 * of the partition of that name (or of its _a or _b slot), and how big it is. ENXIO without the
 * storage, ENOENT without the partition; nothing is written.
 */
int
hakios_ufs_read_partition(const char *name, uint64_t offset, uint8_t *dst, uint64_t len, uint64_t *bytes)
{
	uint32_t part;

	if (ufs_page == NULL) {
		return ENXIO;
	}
	part = ufs_entry(name);
	for (const char *slot = "_a"; part == BLOCK_MAX_PARTS && slot[0] != 0; slot = slot[1] == 'a' ? "_b" : "") {
		char slotted[48];

		snprintf(slotted, sizeof(slotted), "%s%s", name, slot);
		part = ufs_entry(slotted);
	}
	if (part == BLOCK_MAX_PARTS) {
		return ENOENT;
	}
	if (bytes != NULL) {
		*bytes = ufs_part_bytes(part);
	}
	if (len == 0) {
		return 0;
	}
	/* (written without a sum: offset + len wraps for an offset near 2^64) */
	if (offset > ufs_part_bytes(part) || len > ufs_part_bytes(part) - offset) {
		return EINVAL;
	}
	return ufs_read(part, offset, dst, len);
}

/*
 * Which logical unit each unit the loader lists is (their device paths do not say): unit k is
 * taken to be LUN k (ordinary logical units only: never a well-known one), and it is so only if
 * block 1 (the GPT header, with the unit's own GUID in it) read through the loader
 * is the same as block 1 of that LUN read here; no other LUN is read. The loader's reads are made
 * first, with UEFI's list in; then this kernel's list goes in (with its proof) and stays in.
 */
static bool
ufs_native_map(bool all_units)
{
	uint8_t *mine = kalloc_data(4096, Z_WAITOK), *theirs = kalloc_data(BLOCK_MAX_UNITS * 4096, Z_WAITOK);
	uint32_t units[BLOCK_MAX_UNITS], n = 0, mask = 0, darwin = ufs_entry("darwin");
	bool good = mine != NULL && theirs != NULL;

	memset(ufs_lun, 0xff, sizeof(ufs_lun));
	for (uint32_t i = 0; good && i < ufs_parts && n < BLOCK_MAX_UNITS; i++) {
		volatile struct loader_block_part *e = &ufs_page->part[i];

		if ((e->flags & BLOCK_PART_UNIT) == 0 || e->unit >= 8) {
			continue;
		}
		if (!all_units && (darwin == BLOCK_MAX_PARTS || ufs_page->part[darwin].unit != e->unit)) {
			continue;
		}
		if (e->block_size != 4096 || ufs_read_mailbox(i, 4096, theirs + n * 4096, 4096) != 0 ||
		    memcmp(theirs + n * 4096, "EFI PART", 8) != 0) {
			printf("ufs: native: %s: no GPT header to know it by (block size %u)\n", e->name, e->block_size);
			good = false;
			break;
		}
		units[n++] = i;
		mask |= 1u << e->unit;
		ufs_native_luns = n;
	}
	if (good && !all_units && (n != 1 || ufs_page->part[units[0]].unit != 0)) {
		printf("ufs: native: darwin is not on the first unit the loader lists: not LUN 0, not read here\n");
		good = false;
	}
	ufshc_set_luns(mask);
	if (good && ufs_native_in(true) != 0) {
		good = false;
	}
	for (uint32_t k = 0; good && k < n; k++) {
		volatile struct loader_block_part *e = &ufs_page->part[units[k]];

		if (ufshc_read((uint8_t)e->unit, 4096, mine, 4096) != 0 || memcmp(mine, theirs + k * 4096, 4096) != 0) {
			printf("ufs: native: %s: LUN %u's block 1 is NOT what the loader reads as its block 1\n", e->name, e->unit);
			good = false;
		} else {
			printf("ufs: native: %s is LUN %u: its GPT header read both ways is the same\n", e->name, e->unit);
		}
	}
	if (!good) {
		ufs_native_out("the units could not be told");
		memset(ufs_lun, 0xff, sizeof(ufs_lun));
	} else {
		for (uint32_t i = 0; i < ufs_parts; i++) {
			volatile struct loader_block_part *e = &ufs_page->part[i];

			if (e->unit < 8 && (mask & (1u << e->unit)) && e->block_size == 4096) {
				ufs_lun[i] = (uint8_t)e->unit;
				ufs_lun_offset[i] = e->start_lba * 4096;
			}
		}
	}
	if (mine != NULL) {
		kfree_data(mine, 4096);
	}
	if (theirs != NULL) {
		kfree_data(theirs, BLOCK_MAX_UNITS * 4096);
	}
	return good;
}

/* ---- DSU lp_metadata extent parsing and multi-extent write-window plan ---- */

static uint32_t
ufs_le32(const uint8_t *p)
{
	uint32_t v;

	memcpy(&v, p, sizeof(v));
	return v;
}

static uint64_t
ufs_le64(const uint8_t *p)
{
	uint64_t v;

	memcpy(&v, p, sizeof(v));
	return v;
}

static uint32_t
ufs_lp_parse(const uint8_t *p, uint64_t room, uint64_t userdata_sectors, const char *part_name,
    struct ufs_lp_extent *out, const char **why)
{
	const uint8_t *h = p + 4096, *t;
	uint32_t header_size, tables_size, po, pn, ps, eo, en, es;
	size_t name_len;

	if (part_name == NULL || (name_len = strlen(part_name)) == 0 || name_len >= 36) {
		return 0;
	}
	if (room < 4096 + 256 || ufs_le32(h) != UFS_LP_HEADER) {
		return 0;
	}
	header_size = ufs_le32(h + 8);
	tables_size = ufs_le32(h + 44);
	if (header_size < 128 || header_size > 256 || tables_size > room - 4096 - header_size) {
		*why = "its tables are longer than the window read";
		return 0;
	}
	t = h + header_size;
	po = ufs_le32(h + 80), pn = ufs_le32(h + 84), ps = ufs_le32(h + 88);
	eo = ufs_le32(h + 92), en = ufs_le32(h + 96), es = ufs_le32(h + 100);
	if (ps < 52 || es < 24 || (uint64_t)po + (uint64_t)pn * ps > tables_size || (uint64_t)eo + (uint64_t)en * es > tables_size) {
		*why = "its tables do not fit in it";
		return 0;
	}
	for (uint32_t i = 0; i < pn; i++) {
		const uint8_t *e = t + po + (uint64_t)i * ps;
		uint32_t first, n;

		if (memcmp(e, part_name, name_len + 1) != 0) {
			continue;
		}
		first = ufs_le32(e + 40);
		n = ufs_le32(e + 44);
		if (n == 0 || n > UFS_DSU_MAX_EXTENTS || (uint64_t)first + n > en) {
			*why = n > UFS_DSU_MAX_EXTENTS ? "partition has more extents than are taken" : "partition's extent list is not right";
			return 0;
		}
		for (uint32_t x = 0; x < n; x++) {
			const uint8_t *ex = t + eo + (uint64_t)(first + x) * es;
			uint64_t count = ufs_le64(ex), sector = ufs_le64(ex + 12);

			if (ufs_le32(ex + 8) != 0 || ufs_le32(ex + 20) != 0 ||
			    count > userdata_sectors || sector > userdata_sectors - count) {
				*why = "an extent is not linear, not on userdata, or not inside it";
				return 0;
			}
			out[x].sector = sector;
			out[x].count = count;
		}
		return n;
	}
	return 0;
}

static int
ufs_extent_order(const void *a, const void *b)
{
	const struct ufs_dsu_extent *x = a, *y = b;

	return x->unit_at < y->unit_at ? -1 : x->unit_at > y->unit_at ? 1 : 0;
}

/* Exact UTF-16LE partition name comparison (GPT PartitionName is 36 UTF-16LE code units) */
static bool
ufs_gpt_name_eq(const uint8_t *utf16, const char *ascii)
{
	for (uint32_t i = 0; i < 36; i++) {
		uint16_t ch = (uint16_t)utf16[2 * i] | ((uint16_t)utf16[2 * i + 1] << 8);
		uint8_t want = (uint8_t)ascii[i];

		if (ch != (uint16_t)want) {
			return false;
		}
		if (want == 0) {
			return true;
		}
	}
	return ascii[36] == 0;
}

/*
 * Native LUN 0 GPT parser: reads LUN 0 GPT header at LBA 1 (4096 B sector) and the partition entry array
 * via ufshc_read(0, ...) to locate exact UTF-16LE partitions "metadata" and "userdata".
 * Strictly validates "EFI PART" signature, header_size, header CRC32, partition entry array CRC32,
 * num_entries <= 256, entry_size >= 128, non-zero LBAs, end >= start, non-overlap, and 64-bit overflow safety.
 */
static bool
ufs_gpt_find_lun0(uint64_t *meta_lba, uint64_t *meta_blocks, uint64_t *data_lba, uint64_t *data_blocks)
{
	uint8_t *hdr = NULL, *entries = NULL;
	uint32_t header_size, want_crc, got_crc, want_arr_crc, got_arr_crc, num_entries, entry_size;
	uint64_t part_lba, array_bytes, read_bytes = 0;
	uint64_t m_lba = 0, m_blks = 0, d_lba = 0, d_blks = 0;
	bool found_meta = false, found_data = false, ok = false;
	const char *why = NULL;

	if (meta_lba == NULL || meta_blocks == NULL || data_lba == NULL || data_blocks == NULL) {
		return false;
	}
	hdr = kalloc_data(4096, Z_WAITOK);
	if (hdr == NULL) {
		why = "no memory for GPT header";
		goto out;
	}
	if (ufshc_read(0, 4096, hdr, 4096) != 0) {
		why = "failed to read LUN 0 LBA 1";
		goto out;
	}
	if (memcmp(hdr, "EFI PART", 8) != 0) {
		why = "bad GPT signature";
		goto out;
	}
	header_size = ufs_le32(hdr + 12);
	if (header_size < 92 || header_size > 4096) {
		why = "bad GPT header_size";
		goto out;
	}
	want_crc = ufs_le32(hdr + 16);
	memset(hdr + 16, 0, 4);
	got_crc = crc32(0, hdr, header_size);
	if (got_crc != want_crc) {
		why = "bad GPT header CRC32";
		goto out;
	}
	part_lba = ufs_le64(hdr + 72);
	num_entries = ufs_le32(hdr + 80);
	entry_size = ufs_le32(hdr + 84);
	want_arr_crc = ufs_le32(hdr + 88);
	if (part_lba < 2 || part_lba > UINT64_MAX / 4096) {
		why = "bad GPT partition_entry_lba";
		goto out;
	}
	if (num_entries == 0 || num_entries > 256 || entry_size < 128 || entry_size > 4096) {
		why = "bad GPT entry count or size";
		goto out;
	}
	array_bytes = (uint64_t)num_entries * (uint64_t)entry_size;
	read_bytes = (array_bytes + 4095ULL) & ~4095ULL;
	if (read_bytes == 0 || read_bytes > UINT64_MAX - part_lba * 4096) {
		why = "GPT entry array overflows 64 bits";
		goto out;
	}
	entries = kalloc_data(read_bytes, Z_WAITOK);
	if (entries == NULL) {
		why = "no memory for GPT entries";
		goto out;
	}
	if (ufshc_read(0, part_lba * 4096, entries, read_bytes) != 0) {
		why = "failed to read LUN 0 GPT entry array";
		goto out;
	}
	got_arr_crc = crc32(0, entries, (size_t)array_bytes);
	if (got_arr_crc != want_arr_crc) {
		printf("ufs: gpt: LUN 0 GPT partition entry array CRC32 mismatch (got %08x, want %08x, %llu bytes)\n",
		    got_arr_crc, want_arr_crc, array_bytes);
		why = "bad GPT partition entry array CRC32";
		goto out;
	}
	for (uint32_t i = 0; i < num_entries; i++) {
		const uint8_t *e = entries + (uint64_t)i * entry_size;
		uint64_t first_lba, last_lba, blocks;
		bool is_meta, is_data, empty_type = true;

		for (uint32_t b = 0; b < 16; b++) {
			if (e[b] != 0) {
				empty_type = false;
				break;
			}
		}
		if (empty_type) {
			continue;
		}
		is_meta = ufs_gpt_name_eq(e + 56, "metadata");
		is_data = !is_meta && ufs_gpt_name_eq(e + 56, "userdata");
		if (!is_meta && !is_data) {
			continue;
		}
		first_lba = ufs_le64(e + 32);
		last_lba = ufs_le64(e + 40);
		if (first_lba == 0 || last_lba < first_lba || last_lba == UINT64_MAX) {
			why = is_meta ? "invalid metadata LBA range" : "invalid userdata LBA range";
			goto out;
		}
		blocks = (last_lba - first_lba) + 1;
		if (first_lba > UINT64_MAX / 4096 || blocks > UINT64_MAX / 4096 ||
		    blocks > (UINT64_MAX / 4096) - first_lba) {
			why = is_meta ? "metadata LBA range overflows 64 bits" : "userdata LBA range overflows 64 bits";
			goto out;
		}
		if (is_meta) {
			if (found_meta) {
				why = "duplicate metadata partition in GPT";
				goto out;
			}
			m_lba = first_lba;
			m_blks = blocks;
			found_meta = true;
		} else {
			if (found_data) {
				why = "duplicate userdata partition in GPT";
				goto out;
			}
			d_lba = first_lba;
			d_blks = blocks;
			found_data = true;
		}
	}
	if (!found_meta || !found_data) {
		why = !found_meta ? "metadata partition not found in LUN 0 GPT" : "userdata partition not found in LUN 0 GPT";
		goto out;
	}
	if (!(m_lba + m_blks <= d_lba || d_lba + d_blks <= m_lba)) {
		why = "metadata and userdata overlap in LUN 0 GPT";
		goto out;
	}
	*meta_lba = m_lba;
	*meta_blocks = m_blks;
	*data_lba = d_lba;
	*data_blocks = d_blks;
	ok = true;
	printf("ufs: gpt: LUN 0 GPT valid (%u entries at LBA %llu, crc %08x): metadata LBA %llu..%llu (%llu blks, %llu MiB), "
	    "userdata LBA %llu..%llu (%llu blks, %llu MiB)\n", num_entries, part_lba, want_crc,
	    m_lba, m_lba + m_blks - 1, m_blks, (m_blks * 4096) >> 20,
	    d_lba, d_lba + d_blks - 1, d_blks, (d_blks * 4096) >> 20);
out:
	if (!ok && why != NULL) {
		printf("ufs: gpt: LUN 0 GPT discovery failed: %s\n", why);
	}
	if (entries != NULL) {
		kfree_data(entries, read_bytes);
	}
	if (hdr != NULL) {
		kfree_data(hdr, 4096);
	}
	return ok;
}

/*
 * Discover DSU system_gsi extents inside userdata by scanning metadata for lp_metadata.
 *   rd != NULL: mailbox path (before ufs_native_map); if loader did not publish BLOCK_PART_DSU or omitted
 *               metadata/userdata (e.g. BLOCK_MAX_PARTS=160 saturation), defers cleanly to native LUN 0 GPT fallback.
 *   rd == NULL: native LUN 0 GPT fallback (after ufs_native_map when ufshc_read(0, ...) is active); reads LUN 0 GPT
 *               via ufs_gpt_find_lun0() and scans metadata natively in 256 KiB (64-block) chunks.
 */
static bool
ufs_dsu_find(int (*rd)(uint32_t part, uint64_t offset, uint8_t *dst, uint64_t len))
{
	uint32_t meta = BLOCK_MAX_PARTS, data = BLOCK_MAX_PARTS, first_n = 0;
	uint64_t meta_lba = 0, meta_blocks = 0, data_lba = 0, data_blocks = 0;
	uint64_t window, step, meta_base = 0, meta_bytes, data_base, data_bytes, data_sectors;
	uint64_t found = 0, seen = 0, total = 0, lp_meta_lba = 0, lp_lun_lba = 0;
	struct ufs_lp_extent *got = NULL, *first = NULL;
	struct ufs_dsu_extent *ext = NULL;
	const char *why = NULL, *last_parse_why = NULL;
	uint32_t m = 0, unaligned = 0;
	uint8_t *w = NULL, *lp_buf = NULL;
	bool native_gpt = (rd == NULL), good = false;

	if (!native_gpt) {
		ufs_dsu_part = BLOCK_MAX_PARTS;
		for (uint32_t i = 0; i < ufs_parts; i++) {
			if (ufs_page->part[i].flags & BLOCK_PART_DSU) {
				ufs_dsu_part = i;
			}
		}
		if (ufs_dsu_part == BLOCK_MAX_PARTS) {
			return true;
		}
		meta = ufs_entry("metadata");
		data = ufs_entry("userdata");
		if (meta == BLOCK_MAX_PARTS || data == BLOCK_MAX_PARTS) {
			printf("ufs: dsu: %s missing from loader page; deferring to native LUN 0 GPT fallback\n",
			    meta == BLOCK_MAX_PARTS ? "metadata" : "userdata");
			return true;
		}
		if (ufs_page->part[data].block_size != 4096 || ufs_page->part[ufs_dsu_part].block_size != 4096 ||
		    (ufs_page->part[data].flags & (BLOCK_PART_UNIT | BLOCK_PART_DSU)) != 0 || ufs_page->part[data].unit >= 8 ||
		    ufs_page->part[data].start_lba > UINT64_MAX / 4096 / 2) {
			printf("ufs: dsu: userdata is not a partition of 4096-byte blocks on a known unit\n");
			return false;
		}
		meta_lba = ufs_page->part[meta].start_lba;
		meta_blocks = ufs_page->part[meta].blocks;
		data_lba = ufs_page->part[data].start_lba;
		data_blocks = ufs_page->part[data].blocks;
		meta_bytes = ufs_part_bytes(meta);
		window = ufs_buffer_size;
		step = window / 4;
		if (step < 4096) {
			step = 4096;
		}
	} else {
		if (!ufs_gpt_find_lun0(&meta_lba, &meta_blocks, &data_lba, &data_blocks)) {
			return false;
		}
		meta_base = meta_lba * 4096;
		meta_bytes = meta_blocks * 4096;
		window = UFS_GPT_SCAN_CHUNK;
		step = window;
	}
	if (data_lba > UINT64_MAX / 4096 || data_blocks > UINT64_MAX / 4096 ||
	    data_blocks > (UINT64_MAX / 4096) - data_lba) {
		printf("ufs: dsu: userdata range overflows 64 bits\n");
		return false;
	}
	data_base = data_lba * 4096;
	data_bytes = data_blocks * 4096;
	data_sectors = data_bytes / 512;

	w = kalloc_data(window, Z_WAITOK);
	lp_buf = native_gpt ? kalloc_data(window, Z_WAITOK) : NULL;
	got = kalloc_data(UFS_DSU_MAX_EXTENTS * sizeof(*got), Z_WAITOK);
	first = kalloc_data(UFS_DSU_MAX_EXTENTS * sizeof(*first), Z_WAITOK);
	if (w == NULL || (native_gpt && lp_buf == NULL) || got == NULL || first == NULL) {
		why = "no memory";
		goto out;
	}
	for (uint64_t at = 0, last = 0; !last && at < meta_bytes; at += step) {
		uint64_t n = meta_bytes - at < window ? meta_bytes - at : window;
		int rerr;

		n -= n % 4096;
		if (n == 0) {
			break;
		}
		last = (at + n == meta_bytes);
		rerr = native_gpt ? ufshc_read(0, meta_base + at, w, n) : rd(meta, at, w, n);
		if (rerr != 0) {
			why = "a read of the metadata partition failed";
			found = 0;
			goto out;
		}
		for (uint64_t b = 0; b + 4096 <= n && (b < step || last); b += 4096) {
			const uint8_t *cand = w + b;
			uint64_t room = n - b;
			const char *parse_why = NULL;
			uint32_t k;

			if (ufs_le32(cand) != UFS_LP_GEOMETRY) {
				continue;
			}
			seen++;
			if (native_gpt && room < (128u << 10) && !last) {
				uint64_t want = meta_bytes - (at + b);

				if (want > window) {
					want = window;
				}
				want -= want % 4096;
				if (want >= 4096 && ufshc_read(0, meta_base + at + b, lp_buf, want) == 0) {
					cand = lp_buf;
					room = want;
				}
			}
			k = ufs_lp_parse(cand, room, data_sectors, "system_gsi", got, &parse_why);
			if (k == 0) {
				if (parse_why != NULL) {
					last_parse_why = parse_why;
				}
				continue;
			}
			if (found++ == 0) {
				memcpy(first, got, k * sizeof(*got));
				first_n = k;
				lp_meta_lba = (at + b) / 4096;
				lp_lun_lba = meta_lba + lp_meta_lba;
			} else if (k != first_n || memcmp(first, got, k * sizeof(*got)) != 0) {
				why = "two different copies of the metadata";
				found = 0;
				goto out;
			}
		}
	}
	if (found == 0) {
		why = last_parse_why != NULL ? last_parse_why : "no lp_metadata with a system_gsi";
		goto out;
	}
	for (uint32_t x = 0; x < first_n; x++) {
		uint64_t ext_bytes;

		if (first[x].count > UINT64_MAX / 512) {
			why = "extent length overflows 64 bits";
			found = 0;
			goto out;
		}
		ext_bytes = first[x].count * 512;
		if (ext_bytes > UINT64_MAX - total) {
			why = "aggregate extent size overflows 64 bits";
			found = 0;
			goto out;
		}
		total += ext_bytes;
	}
	if (ufs_dsu_part != BLOCK_MAX_PARTS) {
		if (total < ufs_part_bytes(ufs_dsu_part) || total - ufs_part_bytes(ufs_dsu_part) >= 4096) {
			why = "its extents do not add up to the loader's entry for the image";
			found = 0;
			goto out;
		}
	} else if (total == 0 || total % 4096 != 0) {
		why = "system_gsi extent total is zero or not 4096-byte aligned";
		found = 0;
		goto out;
	}
	ext = kalloc_data(first_n * sizeof(*ext), Z_WAITOK);
	if (ext == NULL) {
		why = "no memory";
		found = 0;
		goto out;
	}
	total = 0;
	for (uint32_t x = 0; x < first_n; x++) {
		uint64_t ext_off, ext_bytes;

		if (first[x].count == 0) {
			continue;
		}
		if (first[x].sector > UINT64_MAX / 512) {
			why = "extent sector overflows 64 bits";
			found = 0;
			goto out;
		}
		ext_off = first[x].sector * 512;
		ext_bytes = first[x].count * 512;
		if (ext_off > data_bytes || ext_bytes > data_bytes - ext_off) {
			why = "extent lies outside userdata";
			found = 0;
			goto out;
		}
		ext[m].image_at = total;
		ext[m].unit_at = data_base + ext_off;
		ext[m].len = ext_bytes;
		unaligned += (first[x].sector % 8) != 0 || (first[x].count % 8) != 0;
		total += ext[m].len;
		m++;
	}
	if (m == 0) {
		why = "system_gsi has no non-empty extents";
		found = 0;
		goto out;
	}
	if (m > 1) {
		struct ufs_dsu_extent *sorted = kalloc_data(m * sizeof(*sorted), Z_WAITOK);

		if (sorted == NULL) {
			why = "no memory";
			found = 0;
			goto out;
		}
		memcpy(sorted, ext, m * sizeof(*sorted));
		for (uint32_t gap = m / 2; gap > 0; gap /= 2) {
			for (uint32_t i = gap; i < m; i++) {
				struct ufs_dsu_extent t = sorted[i];
				uint32_t j = i;

				for (; j >= gap && ufs_extent_order(&sorted[j - gap], &t) > 0; j -= gap) {
					sorted[j] = sorted[j - gap];
				}
				sorted[j] = t;
			}
		}
		for (uint32_t x = 1; x < m && why == NULL; x++) {
			if (sorted[x].unit_at < sorted[x - 1].unit_at ||
			    sorted[x].unit_at - sorted[x - 1].unit_at < sorted[x - 1].len) {
				why = "two of its extents overlap on the unit";
			}
		}
		kfree_data(sorted, m * sizeof(*sorted));
		if (why != NULL) {
			found = 0;
			goto out;
		}
	}
	if (ufs_dsu_ext != NULL) {
		kfree_data(ufs_dsu_ext, ufs_dsu_ext_cap * sizeof(*ufs_dsu_ext));
	}
	ufs_dsu_ext = ext;
	ufs_dsu_ext_cap = first_n;
	ufs_dsu_n = m;
	ufs_dsu_bytes = (ufs_dsu_part != BLOCK_MAX_PARTS) ? ufs_part_bytes(ufs_dsu_part) : total;
	ufs_dsu_userdata_lba = data_lba;
	ufs_dsu_userdata_blocks = data_blocks;
	ufs_dsu_lp_meta_lba = lp_meta_lba;
	ufs_dsu_lp_lun_lba = lp_lun_lba;
	ufs_dsu_unaligned = unaligned;
	ufs_dsu_from_gpt = native_gpt;
	if (native_gpt) {
		ufs_dsu_lun = 0;
		ufs_dsu_native = true;
	}
	good = true;
	{
		uint64_t e0_start = ext[0].unit_at / 4096;
		uint64_t e0_end = (ext[0].unit_at + ext[0].len - 1) / 4096;
		uint64_t el_start = ext[m - 1].unit_at / 4096;
		uint64_t el_end = (ext[m - 1].unit_at + ext[m - 1].len - 1) / 4096;
		uint32_t lun_log = native_gpt ? 0u : (uint32_t)ufs_page->part[data].unit;

		printf("ufs: dsu: %s: %u extents in userdata (%llu copies, %llu geometry blocks, lp_metadata meta LBA %llu / LUN %u LBA %llu), "
		    "%llu bytes; ext[0] LBA %llu..%llu, ext[%u] LBA %llu..%llu; %u unaligned\n",
		    ufs_dsu_part != BLOCK_MAX_PARTS ? (const char *)ufs_page->part[ufs_dsu_part].name : "system_gsi",
		    m, found, seen, lp_meta_lba, lun_log, lp_lun_lba, ufs_dsu_bytes,
		    e0_start, e0_end, m - 1, el_start, el_end, unaligned);
	}
out:
	if (!good) {
		printf("ufs: dsu: the image's extents are not known here: %s (%llu geometry blocks seen)\n", why ? why : "none", seen);
		if (ext != NULL && ufs_dsu_ext != ext) {
			kfree_data(ext, first_n * sizeof(*ext));
		}
	}
	if (w != NULL) {
		kfree_data(w, window);
	}
	if (lp_buf != NULL) {
		kfree_data(lp_buf, window);
	}
	if (got != NULL) {
		kfree_data(got, UFS_DSU_MAX_EXTENTS * sizeof(*got));
	}
	if (first != NULL) {
		kfree_data(first, UFS_DSU_MAX_EXTENTS * sizeof(*first));
	}
	return good;
}

static bool
ufs_dsu_map(void)
{
	uint32_t data = ufs_entry("userdata");

	if (ufs_dsu_part == BLOCK_MAX_PARTS) {
		return true;
	}
	if (ufs_dsu_ext == NULL || ufs_dsu_n == 0) {
		printf("ufs: native: %s (the DSU image): its extents are not known\n",
		    ufs_page->part[ufs_dsu_part].name);
		return false;
	}
	if (ufs_dsu_lun == 0xff) {
		if (data == BLOCK_MAX_PARTS || ufs_lun[data] == 0xff) {
			printf("ufs: native: %s (the DSU image): userdata is not on a unit read here\n",
			    ufs_page->part[ufs_dsu_part].name);
			return false;
		}
		ufs_dsu_lun = ufs_lun[data];
	}
	ufs_lun_offset[ufs_dsu_part] = 0;
	ufs_dsu_native = true;
	ufs_lun[ufs_dsu_part] = ufs_dsu_lun;
	printf("ufs: native: %s (the DSU image) is read through its %u extents on LUN %u, userdata's\n",
	    ufs_page->part[ufs_dsu_part].name, ufs_dsu_n, ufs_dsu_lun);
	return true;
}

/*
 * Build the sorted, non-overlapping write-window table for ufs_write_part strictly past UFS_WRITE_FIRST so RO system
 * blocks [0, UFS_WRITE_FIRST) can never enter ufshc_window. Supports multi-extent DSU images and contiguous GPT darwin
 * (strictly LUN 0).
 */
static bool
ufs_plan_make(const char **why)
{
	struct ufshc_window *w;
	uint32_t n = 0;
	uint64_t from;

	if (ufs_ro_latched) {
		*why = "read-only latch is set (ufs_ro=1)";
		return false;
	}
	if (ufs_write_part < 0 || !UFS_OWN) {
		*why = "no writable partition";
		return false;
	}
	from = UFS_WRITE_FIRST * 4096;
	if ((uint32_t)ufs_write_part == ufs_dsu_part && ufs_dsu_native) {
		uint32_t data = ufs_entry("userdata");
		uint64_t first_ok, end_ok;

		if (data == BLOCK_MAX_PARTS || ufs_dsu_n == 0 || ufs_dsu_n > HC_WINDOWS_MAX || from >= ufs_dsu_bytes) {
			*why = "no DSU extents to make windows of";
			return false;
		}
		first_ok = ufs_page->part[data].start_lba;
		if (ufs_page->part[data].blocks > UINT64_MAX - first_ok) {
			*why = "userdata LBA range overflows 64 bits";
			return false;
		}
		end_ok = first_ok + ufs_page->part[data].blocks;
		w = kalloc_data(ufs_dsu_n * sizeof(*w), Z_WAITOK);
		if (w == NULL) {
			*why = "no memory";
			return false;
		}
		for (uint32_t x = 0; x < ufs_dsu_n; x++) {
			const struct ufs_dsu_extent *e = &ufs_dsu_ext[x];
			uint64_t ext_end, lo, hi, at, len;

			if (e->len > UINT64_MAX - e->image_at || e->len > UINT64_MAX - e->unit_at) {
				*why = "a DSU extent overflows 64 bits";
				kfree_data(w, ufs_dsu_n * sizeof(*w));
				return false;
			}
			ext_end = e->image_at + e->len;
			lo = from > e->image_at ? from : e->image_at;
			hi = ufs_dsu_bytes < ext_end ? ufs_dsu_bytes : ext_end;

			if (lo >= hi) {
				continue;
			}
			at = e->unit_at + (lo - e->image_at);
			len = hi - lo;
			if (at % 4096 != 0 || len % 4096 != 0) {
				*why = "a piece of the store is not whole 4096-byte blocks of the unit";
				kfree_data(w, ufs_dsu_n * sizeof(*w));
				return false;
			}
			if (at / 4096 < first_ok || at / 4096 > end_ok || len / 4096 > end_ok - at / 4096) {
				*why = "a piece of the store is not inside userdata";
				kfree_data(w, ufs_dsu_n * sizeof(*w));
				return false;
			}
			w[n].lun = ufs_dsu_lun;
			w[n].first = at / 4096;
			w[n].blocks = len / 4096;
			n++;
		}
		if (n == 0 || (*why = ufshc_windows_check(w, n)) != NULL) {
			if (n == 0) {
				*why = "the store has no blocks";
			}
			kfree_data(w, ufs_dsu_n * sizeof(*w));
			return false;
		}
		ufs_plan = w;
		ufs_plan_n = n;
	} else {
		uint64_t pblocks = ufs_page->part[ufs_write_part].blocks;

		/* Strict LUN 0 policy for contiguous GPT darwin writes */
		if (ufs_lun[ufs_write_part] != 0 || ufs_lun_offset[ufs_write_part] % 4096 != 0 || pblocks <= UFS_WRITE_FIRST ||
		    ufs_lun_offset[ufs_write_part] / 4096 > UINT64_MAX - UFS_WRITE_FIRST) {
			*why = "darwin is not mapped on LUN 0 or has no writable blocks";
			return false;
		}
		w = kalloc_data(sizeof(*w), Z_WAITOK);
		if (w == NULL) {
			*why = "no memory";
			return false;
		}
		w[0].lun = 0;
		w[0].first = ufs_lun_offset[ufs_write_part] / 4096 + UFS_WRITE_FIRST;
		w[0].blocks = pblocks - UFS_WRITE_FIRST;
		if ((*why = ufshc_windows_check(w, 1)) != NULL) {
			kfree_data(w, sizeof(*w));
			return false;
		}
		ufs_plan = w;
		ufs_plan_n = 1;
		n = 1;
	}
	{
		uint64_t blocks = 0;

		for (uint32_t i = 0; i < n; i++) {
			blocks += ufs_plan[i].blocks;
		}
		printf("ufs: nw: the store's windows: %u on LUN %u, %llu blocks (%llu MB) -- darwin from block %llu to its end, "
		    "and nothing of the system volume before it\n", n, ufs_plan[0].lun, blocks, blocks * 4096 >> 20,
		    UFS_WRITE_FIRST);
	}
	return true;
}

struct ufs_dsu_dry_ctx {
	const struct ufshc_window *w;
	uint32_t wn;
	uint64_t pieces, blocks, refused;
};

static int
ufs_dsu_dry_piece(void *arg, uint8_t lun, uint64_t lba, uint64_t blocks, __unused uint64_t at)
{
	struct ufs_dsu_dry_ctx *c = arg;

	c->pieces++;
	c->blocks += blocks;
	if (ufshc_dryrun_check(c->w, c->wn, lun, lba, blocks) != 0) {
		c->refused++;
	}
	return 0;
}

/*
 * Build a validated, sorted, non-overlapping ufshc_window table strictly covering [split_off, ufs_dsu_bytes)
 * inside userdata [userdata_lba, userdata_lba + userdata_blocks) on LUN ufs_dsu_lun. Lower half [0, split_off)
 * is completely excluded. Caller frees *out_w with (*out_cap * sizeof(*w)).
 */
static bool
ufs_dsu_build_upper_windows(uint64_t split_off, uint64_t userdata_lba, uint64_t userdata_blocks,
    struct ufshc_window **out_w, uint32_t *out_n, uint32_t *out_cap, const char **why)
{
	struct ufshc_window *w;
	uint64_t first_ok, end_ok;
	uint32_t n = 0;

	if (!ufs_dsu_native || ufs_dsu_ext == NULL || ufs_dsu_n == 0 || ufs_dsu_n > HC_WINDOWS_MAX ||
	    ufs_dsu_lun >= 8 || ufs_dsu_unaligned != 0 || userdata_blocks == 0 ||
	    userdata_lba > UINT64_MAX - userdata_blocks || split_off % 4096 != 0 ||
	    ufs_dsu_bytes % 4096 != 0 || split_off >= ufs_dsu_bytes) {
		*why = "invalid DSU extents or userdata bounds";
		return false;
	}
	first_ok = userdata_lba;
	end_ok = userdata_lba + userdata_blocks;
	w = kalloc_data(ufs_dsu_n * sizeof(*w), Z_WAITOK);
	if (w == NULL) {
		*why = "no memory";
		return false;
	}
	for (uint32_t x = 0; x < ufs_dsu_n; x++) {
		const struct ufs_dsu_extent *e = &ufs_dsu_ext[x];
		uint64_t ext_lba, ext_blks, ext_end, lo, hi, at, len;

		if (e->len == 0 || e->len > UINT64_MAX - e->image_at || e->len > UINT64_MAX - e->unit_at ||
		    e->image_at % 4096 != 0 || e->unit_at % 4096 != 0 || e->len % 4096 != 0) {
			*why = "DSU extent is unaligned or overflows 64 bits";
			kfree_data(w, ufs_dsu_n * sizeof(*w));
			return false;
		}
		ext_lba = e->unit_at / 4096;
		ext_blks = e->len / 4096;
		if (ext_lba < first_ok || ext_lba > end_ok || ext_blks > end_ok - ext_lba) {
			*why = "DSU extent lies outside userdata";
			kfree_data(w, ufs_dsu_n * sizeof(*w));
			return false;
		}
		ext_end = e->image_at + e->len;
		lo = split_off > e->image_at ? split_off : e->image_at;
		hi = ufs_dsu_bytes < ext_end ? ufs_dsu_bytes : ext_end;
		if (lo >= hi) {
			continue;
		}
		at = e->unit_at + (lo - e->image_at);
		len = hi - lo;
		if (at % 4096 != 0 || len % 4096 != 0 || at / 4096 < first_ok || at / 4096 > end_ok ||
		    len / 4096 > end_ok - at / 4096) {
			*why = "upper-half piece is unaligned or outside userdata";
			kfree_data(w, ufs_dsu_n * sizeof(*w));
			return false;
		}
		w[n].lun = ufs_dsu_lun;
		w[n].first = at / 4096;
		w[n].blocks = len / 4096;
		n++;
	}
	if (n == 0) {
		*why = "empty upper-half window table";
		kfree_data(w, ufs_dsu_n * sizeof(*w));
		return false;
	}
	*why = ufshc_windows_check(w, n);
	if (*why != NULL) {
		kfree_data(w, ufs_dsu_n * sizeof(*w));
		return false;
	}
	*out_w = w;
	*out_n = n;
	*out_cap = ufs_dsu_n;
	return true;
}

/* Magic and exact 128 MiB size guard for M7.2B scoped scratch write test */
static bool
ufs_scratch_guard_check(uint64_t total_bytes, const uint8_t *blk0, const char **why)
{
	if (total_bytes != UFS_SCRATCH_TOTAL_BYTES) {
		*why = "system_gsi size is not exactly 134217728 bytes (128 MiB)";
		return false;
	}
	if (blk0 == NULL || memcmp(blk0, UFS_SCRATCH_MAGIC, UFS_SCRATCH_MAGIC_LEN) != 0) {
		*why = "system_gsi offset 0 does not match HAKIOS-M72A-SCR0 magic";
		return false;
	}
	return true;
}

/*
 * Pure read-only DSU dry-run verifier (ufs_nw=1 without ufs_nwr=1): verifies DSU extent bounds inside userdata,
 * performs native plaintext readback of start/mid/end blocks (proving dm-default-key bypass), runs the 44-case
 * multi-extent write-whitelist self-test, builds a candidate multi-extent window table for the upper half
 * [dsu_bytes/2, dsu_bytes), checks every valid piece (expect 0 refusals) and negative out-of-window/gap/LUN/RO
 * cases (expect 100% refusals), confirms hc_writes == 0 and hc_write_bytes == 0, and frees the table without
 * ever sealing windows or issuing any write.
 */
static void
ufs_dsu_dryrun(void)
{
	uint64_t first_ok, end_ok, split_off;
	uint64_t hc_w = 0, hc_wb = 0;
	struct ufshc_window *w = NULL;
	uint32_t n = 0, w_cap = 0;
	uint8_t *blk = NULL;
	const char *why = NULL;
	bool selftest_ok, bounds_ok = true, read_ok = true;
	uint32_t neg_total = 0, neg_refused = 0;
	struct ufs_dsu_dry_ctx ctx;

	if (!ufs_dsu_native || ufs_dsu_n == 0 || ufs_dsu_n > HC_WINDOWS_MAX || ufs_dsu_bytes < 8192 ||
	    ufs_dsu_userdata_blocks == 0 || ufs_dsu_userdata_lba > UINT64_MAX - ufs_dsu_userdata_blocks) {
		printf("ufs: dsu dryrun: skipped (no native DSU extents)\n");
		return;
	}
	first_ok = ufs_dsu_userdata_lba;
	end_ok = first_ok + ufs_dsu_userdata_blocks;
	split_off = (ufs_dsu_bytes / 2) & ~4095ULL;

	printf("ufs: dsu dryrun: %u extents on LUN %u (%llu bytes, userdata LBAs [%llu..%llu], split at %llu MiB / block %llu)\n",
	    ufs_dsu_n, ufs_dsu_lun, ufs_dsu_bytes, first_ok, end_ok - 1, split_off >> 20, split_off / 4096);
	for (uint32_t x = 0; x < ufs_dsu_n; x++) {
		const struct ufs_dsu_extent *e = &ufs_dsu_ext[x];
		uint64_t lba = e->unit_at / 4096, blks = e->len / 4096;

		if (e->unit_at % 4096 != 0 || e->len % 4096 != 0 || lba < first_ok || lba > end_ok || blks > end_ok - lba) {
			bounds_ok = false;
		}
		if (x < 8 || x + 2 >= ufs_dsu_n) {
			printf("ufs: dsu dryrun:   ext[%u]: img_off=%llu len=%llu -> LUN %u LBA %llu..%llu (%llu blks)\n",
			    x, e->image_at, e->len, ufs_dsu_lun, lba, lba + blks - 1, blks);
		}
	}

	/* Native read-only plaintext readback at start, split (mid), and last block */
	blk = kalloc_data(4096, Z_WAITOK);
	if (blk != NULL) {
		const uint64_t offs[3] = { 0, split_off, ufs_dsu_bytes - 4096 };
		const char *labels[3] = { "start", "mid", "end" };

		for (int i = 0; i < 3; i++) {
			int err = ufs_read_dsu_native(offs[i], blk, 4096);

			if (err != 0) {
				printf("ufs: dsu dryrun: readback %s (off %llu) FAILED (%d)\n", labels[i], offs[i], err);
				read_ok = false;
			} else {
				uint32_t c = crc32(0, blk, 4096);
				char ascii[17];

				for (int j = 0; j < 16; j++) {
					ascii[j] = (blk[j] >= 0x20 && blk[j] < 0x7f) ? (char)blk[j] : '.';
				}
				ascii[16] = '\0';
				printf("ufs: dsu dryrun: readback %s (off %llu): magic='%s' hex=%02x%02x%02x%02x%02x%02x%02x%02x crc32=%08x\n",
				    labels[i], offs[i], ascii, blk[0], blk[1], blk[2], blk[3], blk[4], blk[5], blk[6], blk[7], c);
			}
		}
		kfree_data(blk, 4096);
	} else {
		read_ok = false;
	}

	/* 44-case pure in-memory write-whitelist self-test */
	selftest_ok = ufshc_write_selftest();

	/* Build candidate upper-half [split_off, ufs_dsu_bytes) multi-extent window table (NEVER sealed) */
	if (!ufs_dsu_build_upper_windows(split_off, ufs_dsu_userdata_lba, ufs_dsu_userdata_blocks, &w, &n, &w_cap, &why)) {
		printf("ufs: dsu dryrun: FAIL (%s)\n", why ? why : "candidate window table failed");
		return;
	}
	printf("ufs: dsu dryrun: candidate upper-half windows: %u windows on LUN %u, validated sorted & non-overlapping (NOT sealed)\n",
	    n, ufs_dsu_lun);

	/* Positive sweep: every piece of [split_off, ufs_dsu_bytes) must pass ufshc_dryrun_check() with 0 refusals */
	bzero(&ctx, sizeof(ctx));
	ctx.w = w;
	ctx.wn = n;
	for (uint64_t off = split_off; off < ufs_dsu_bytes; off += (4u << 20)) {
		uint64_t len = ufs_dsu_bytes - off < (4u << 20) ? ufs_dsu_bytes - off : (4u << 20);

		if (ufs_dsu_pieces(off, len, ufs_dsu_dry_piece, &ctx) != 0) {
			ctx.refused++;
		}
	}

	/* Negative checks: out-of-window, RO lower half, inter-extent gaps, wrong LUNs, GPT MBR, hardware RO latch */
	/* 1. RO lower half (offset 0 of system_gsi) */
	neg_total++;
	if (ufshc_dryrun_check(w, n, ufs_dsu_lun, ufs_dsu_ext[0].unit_at / 4096, 1) == EPERM) {
		neg_refused++;
	}
	/* 2. Block immediately before window 0 */
	if (w[0].first > 0) {
		neg_total++;
		if (ufshc_dryrun_check(w, n, ufs_dsu_lun, w[0].first - 1, 1) == EPERM) {
			neg_refused++;
		}
	}
	/* 3. Block immediately after last window */
	neg_total++;
	if (ufshc_dryrun_check(w, n, ufs_dsu_lun, w[n - 1].first + w[n - 1].blocks, 1) == EPERM) {
		neg_refused++;
	}
	/* 4. LUN 0 block 0 (GPT protective MBR) */
	neg_total++;
	if (ufshc_dryrun_check(w, n, 0, 0, 1) == EPERM) {
		neg_refused++;
	}
	/* 5. Wrong LUNs 1..5 at valid window LBA */
	for (uint8_t bad_lun = 1; bad_lun <= 5; bad_lun++) {
		neg_total++;
		if (ufshc_dryrun_check(w, n, bad_lun, w[0].first, 1) == EPERM) {
			neg_refused++;
		}
	}
	/* 6. Inter-extent gaps and cross-gap spans (up to 8 gaps) */
	for (uint32_t i = 0, gaps = 0; i + 1 < n && gaps < 8; i++) {
		uint64_t gap_lba = w[i].first + w[i].blocks;

		if (gap_lba < w[i + 1].first) {
			uint64_t span = (w[i + 1].first - (w[i].first + w[i].blocks - 1)) + 1;

			neg_total += 2;
			if (ufshc_dryrun_check(w, n, ufs_dsu_lun, gap_lba, 1) == EPERM) {
				neg_refused++;
			}
			if (ufshc_dryrun_check(w, n, ufs_dsu_lun, w[i].first + w[i].blocks - 1, span) == EPERM) {
				neg_refused++;
			}
			gaps++;
		}
	}
	/* 7. Live hardware RO latch must stay active and refuse sealing (never seal if ro is false) */
	if (ufshc_ro_latched()) {
		neg_total += 2;
		if (!ufshc_can_write()) {
			neg_refused++;
		}
		if (ufshc_windows_set(w, n) == EPERM) {
			neg_refused++;
		}
	}

	kfree_data(w, w_cap * sizeof(*w));
	ufshc_write_stats(&hc_w, &hc_wb, NULL);
	printf("ufs: dsu dryrun: %s (bounds=%u read=%u selftest=%u ro=%u can_write=%u hc_writes=%llu hc_write_bytes=%llu valid_pieces=%llu valid_blks=%llu valid_refused=%llu neg=%u/%u)\n",
	    (bounds_ok && read_ok && selftest_ok && hc_w == 0 && hc_wb == 0 && ctx.pieces > 0 && ctx.refused == 0 && neg_refused == neg_total) ? "PASS" : "FAIL",
	    bounds_ok ? 1u : 0u, read_ok ? 1u : 0u, selftest_ok ? 1u : 0u, ufshc_ro_latched() ? 1u : 0u,
	    ufshc_can_write() ? 1u : 0u, hc_w, hc_wb, ctx.pieces, ctx.blocks, ctx.refused, neg_refused, neg_total);
}

/*
 * M7.2B magic-guarded scoped 64 MiB scratch write/readback/Hibern8 test (opt-in ufs_scratch_test=1).
 * Runs ONLY when ALL 7 preconditions hold; fails closed and latches RO immediately on any error or upon completion.
 */
static void
ufs_scratch_test_run(void)
{
	struct ufshc_window *w = NULL;
	uint32_t n = 0, w_cap = 0, neg_total = 0, neg_passed = 0;
	uint8_t *blk0 = NULL, *dummy = NULL, *pat = NULL, *rb = NULL;
	const char *why = NULL;
	bool passed = false;
	struct {
		const char *name;
		const char *tag;
		uint64_t img_off;
		uint64_t lba;
	} targets[4];
	struct {
		uint64_t img_off;
		uint64_t lba;
		uint64_t blocks;
	} piece0 = { 0, 0, 0 }, piece1 = { 0, 0, 0 }, piece_last = { 0, 0, 0 };
	uint32_t upper_pieces = 0;
	uint64_t upper_blks = 0;

	/* Precondition (1): ufs_scratch_test == 1 */
	if (ufs_scratch_test != 1) {
		printf("ufs: scratch test: REFUSED (precondition 1: ufs_scratch_test=%u != 1)\n", ufs_scratch_test);
		goto out;
	}
	/* Precondition (2): ufs_nwr == 1 */
	if (ufs_nwr != 1) {
		printf("ufs: scratch test: REFUSED (precondition 2: ufs_nwr=%u != 1)\n", ufs_nwr);
		goto out;
	}
	/* Precondition (3): explicit ufs_ro=0 required and controller must not be RO latched */
	if (!ufs_ro_explicit_zero || ufshc_ro_latched()) {
		printf("ufs: scratch test: REFUSED (precondition 3: explicit ufs_ro=0 required; ro_latched=%u)\n",
		    ufshc_ro_latched() ? 1u : 0u);
		goto out;
	}
	/* Precondition (4): native LUN 0 GPT + metadata lp_metadata discovery succeeds cleanly */
	if (!ufs_native_on || !ufs_dsu_find(NULL) || !ufs_dsu_native || ufs_dsu_lun != 0 ||
	    ufs_dsu_n == 0 || ufs_dsu_unaligned != 0 || ufs_dsu_userdata_blocks == 0) {
		printf("ufs: scratch test: REFUSED (precondition 4: native LUN 0 GPT + lp_metadata discovery failed)\n");
		goto out;
	}
	/* Preconditions (5) & (6): exact 128 MiB system_gsi + exact 16-byte magic "HAKIOS-M72A-SCR0" at offset 0 */
	blk0 = kalloc_data(4096, Z_WAITOK);
	if (blk0 == NULL) {
		printf("ufs: scratch test: REFUSED (no memory for offset-0 magic read)\n");
		goto out;
	}
	if (ufs_read_dsu_native(0, blk0, 4096) != 0) {
		printf("ufs: scratch test: REFUSED (precondition 6: native read of system_gsi offset 0 failed)\n");
		goto out;
	}
	if (!ufs_scratch_guard_check(ufs_dsu_bytes, blk0, &why)) {
		printf("ufs: scratch test: REFUSED (precondition 5/6: %s; bytes=%llu)\n", why ? why : "guard failed",
		    ufs_dsu_bytes);
		goto out;
	}
	printf("ufs: scratch test: preconditions 1..6 PASS (128 MiB system_gsi, offset-0 magic='HAKIOS-M72A-SCR0' verified)\n");

	/* Precondition (7): ONLY upper half [64 MiB, 128 MiB) extents inside userdata sealed write-once */
	if (!ufs_dsu_build_upper_windows(UFS_SCRATCH_SPLIT_BYTES, ufs_dsu_userdata_lba, ufs_dsu_userdata_blocks,
	    &w, &n, &w_cap, &why)) {
		printf("ufs: scratch test: REFUSED (precondition 7: %s)\n", why ? why : "upper window build failed");
		goto out;
	}
	for (uint32_t i = 0; i < n; i++) {
		upper_blks += w[i].blocks;
	}
	if (upper_blks != UFS_SCRATCH_SPLIT_BYTES / 4096) {
		printf("ufs: scratch test: REFUSED (precondition 7: upper half blocks=%llu != %llu)\n",
		    upper_blks, UFS_SCRATCH_SPLIT_BYTES / 4096);
		goto out;
	}
	if (ufshc_windows_set(w, n) != 0) {
		printf("ufs: scratch test: REFUSED (precondition 7: ufshc_windows_set failed)\n");
		goto out;
	}
	ufshc_writes_enable(true);
	if (!ufshc_can_write()) {
		printf("ufs: scratch test: REFUSED (precondition 7: ufshc_can_write is false after seal)\n");
		goto out;
	}
	printf("ufs: scratch test: precondition 7 PASS (sealed %u upper-half windows on LUN 0, %llu blocks = 64 MiB; lower 64 MiB excluded)\n",
	    n, upper_blks);

	dummy = kalloc_data(4096, Z_WAITOK);
	pat = kalloc_data(4096, Z_WAITOK);
	rb = kalloc_data(4096, Z_WAITOK);
	if (dummy == NULL || pat == NULL || rb == NULL) {
		printf("ufs: scratch test: FAIL (no memory for scratch buffers)\n");
		goto out;
	}
	memset(dummy, 0xa5, 4096);

	/* Step 3a: Live negative-guard proof (must refuse with EPERM and increment write_refused without sending any CDB) */
	{
		struct {
			const char *label;
			uint8_t lun;
			uint64_t lba;
			bool active;
		} negs[7];
		uint32_t nn = 0;

		negs[nn++] = (typeof(negs[0])){ "lower-half ext[0]", 0, ufs_dsu_ext[0].unit_at / 4096, true };
		negs[nn++] = (typeof(negs[0])){ "wrong LUN 1", 1, w[0].first, true };
		negs[nn++] = (typeof(negs[0])){ "wrong LUN 4", 4, w[0].first, true };
		negs[nn++] = (typeof(negs[0])){ "wrong LUN 5", 5, w[0].first, true };
		if (w[0].first > 0) {
			negs[nn++] = (typeof(negs[0])){ "before first upper window", 0, w[0].first - 1, true };
		}
		negs[nn++] = (typeof(negs[0])){ "past last upper window", 0, w[n - 1].first + w[n - 1].blocks, true };
		for (uint32_t i = 0; i + 1 < n; i++) {
			uint64_t gap_lba = w[i].first + w[i].blocks;

			if (gap_lba < w[i + 1].first) {
				negs[nn++] = (typeof(negs[0])){ "inter-extent gap", 0, gap_lba, true };
				break;
			}
		}
		for (uint32_t i = 0; i < nn; i++) {
			uint64_t w0 = 0, b0 = 0, r0 = 0, w1 = 0, b1 = 0, r1 = 0;
			int err;

			neg_total++;
			ufshc_write_stats(&w0, &b0, &r0);
			err = ufshc_write(negs[i].lun, negs[i].lba, dummy, 1);
			ufshc_write_stats(&w1, &b1, &r1);
			if (err != EPERM || w1 != w0 || b1 != b0 || r1 != r0 + 1) {
				printf("ufs: scratch test: FAIL negative guard '%s' (lun=%u lba=%llu err=%d writes=%llu->%llu refused=%llu->%llu)\n",
				    negs[i].label, negs[i].lun, negs[i].lba, err, w0, w1, r0, r1);
				goto out;
			}
			neg_passed++;
		}
		printf("ufs: scratch test: negative guards PASS (%u/%u refused with EPERM, 0 CDBs sent)\n", neg_passed, neg_total);
	}

	/* Collect 4 target blocks in image-offset order inside upper half [64 MiB, 128 MiB) */
	for (uint32_t x = 0; x < ufs_dsu_n; x++) {
		const struct ufs_dsu_extent *e = &ufs_dsu_ext[x];
		uint64_t ext_end = e->image_at + e->len;
		uint64_t lo = UFS_SCRATCH_SPLIT_BYTES > e->image_at ? UFS_SCRATCH_SPLIT_BYTES : e->image_at;
		uint64_t hi = UFS_SCRATCH_TOTAL_BYTES < ext_end ? UFS_SCRATCH_TOTAL_BYTES : ext_end;
		uint64_t at, blks;

		if (lo >= hi) {
			continue;
		}
		at = (e->unit_at + (lo - e->image_at)) / 4096;
		blks = (hi - lo) / 4096;
		if (upper_pieces == 0) {
			piece0.img_off = lo;
			piece0.lba = at;
			piece0.blocks = blks;
		} else if (upper_pieces == 1) {
			piece1.img_off = lo;
			piece1.lba = at;
			piece1.blocks = blks;
		}
		piece_last.img_off = lo;
		piece_last.lba = at;
		piece_last.blocks = blks;
		upper_pieces++;
	}
	if (upper_pieces == 0 || piece0.blocks == 0 || piece_last.blocks == 0) {
		printf("ufs: scratch test: FAIL (no upper-half extent pieces)\n");
		goto out;
	}
	targets[0] = (typeof(targets[0])){ "A", "HAKIOS-M72B-WR00", piece0.img_off, piece0.lba };
	if (upper_pieces >= 2) {
		targets[1] = (typeof(targets[0])){ "B", "HAKIOS-M72B-WR01",
			piece0.img_off + (piece0.blocks - 1) * 4096, piece0.lba + piece0.blocks - 1 };
		targets[2] = (typeof(targets[0])){ "C", "HAKIOS-M72B-WR02", piece1.img_off, piece1.lba };
	} else {
		uint64_t mid_blk = piece0.blocks / 2;

		targets[1] = (typeof(targets[0])){ "B", "HAKIOS-M72B-WR01",
			piece0.img_off + (mid_blk - 1) * 4096, piece0.lba + mid_blk - 1 };
		targets[2] = (typeof(targets[0])){ "C", "HAKIOS-M72B-WR02",
			piece0.img_off + mid_blk * 4096, piece0.lba + mid_blk };
	}
	targets[3] = (typeof(targets[0])){ "D", "HAKIOS-M72B-WR03",
		piece_last.img_off + (piece_last.blocks - 1) * 4096, piece_last.lba + piece_last.blocks - 1 };

	/* Step 3b: Scoped write + sync + native readback across 4 targets with 25 ms Auto-Hibern8 sleep between B and C */
	for (uint32_t i = 0; i < 4; i++) {
		uint64_t seed;
		uint32_t body_crc, blk_crc;
		int err;

		if (ufshc_write_check(w, n, 0, targets[i].lba, 1) != 0) {
			printf("ufs: scratch test: FAIL target blk %s LBA %llu not inside sealed window\n",
			    targets[i].name, targets[i].lba);
			goto out;
		}
		if (i == 2) {
			printf("ufs: scratch test: sleeping 25 ms between blk B and blk C to trigger Auto-Hibern8\n");
			IOSleep(25);
		}
		memcpy(pat, targets[i].tag, 16);
		seed = 0x48414b494f535752ULL ^ ((uint64_t)i << 32) ^ (targets[i].lba * 0x9e3779b97f4a7c15ULL);
		for (uint32_t off = 16; off < 4092; off += 4) {
			uint32_t v;

			seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
			v = (uint32_t)(seed >> 32);
			memcpy(pat + off, &v, 4);
		}
		body_crc = crc32(0, pat, 4092);
		memcpy(pat + 4092, &body_crc, 4);
		blk_crc = crc32(0, pat, 4096);

		err = ufshc_write(0, targets[i].lba, pat, 1);
		if (err == 0) {
			err = ufshc_sync(0);
		}
		if (err == 0) {
			memset(rb, 0, 4096);
			err = ufshc_read(0, targets[i].lba * 4096, rb, 4096);
		}
		if (err != 0 || memcmp(pat, rb, 4096) != 0) {
			printf("ufs: scratch test: blk %s tag=%s LUN 0 LBA %llu img_off=%llu crc32=%08x -> FAIL (err=%d)\n",
			    targets[i].name, targets[i].tag, targets[i].lba, targets[i].img_off, blk_crc, err);
			goto out;
		}
		printf("ufs: scratch test: blk %s tag=%s LUN 0 LBA %llu img_off=%llu crc32=%08x -> PASS (4096/4096 match)\n",
		    targets[i].name, targets[i].tag, targets[i].lba, targets[i].img_off, blk_crc);
	}
	passed = true;

out:
	/* Immediately latch RO on BOTH success and ANY failure */
	ufs_ro_latched = true;
	ufshc_latch_ro();
	{
		uint64_t wf = 0, bf = 0, rf = 0;

		ufshc_write_stats(&wf, &bf, &rf);
		printf("ufs: scratch test: %s (ro=%u can_write=%u neg=%u/%u hc_writes=%llu hc_write_bytes=%llu write_refused=%llu)\n",
		    passed ? "PASS" : "FAIL", ufshc_ro_latched() ? 1u : 0u, ufshc_can_write() ? 1u : 0u,
		    neg_passed, neg_total, wf, bf, rf);
	}
	if (rb != NULL) {
		kfree_data(rb, 4096);
	}
	if (pat != NULL) {
		kfree_data(pat, 4096);
	}
	if (dummy != NULL) {
		kfree_data(dummy, 4096);
	}
	if (blk0 != NULL) {
		kfree_data(blk0, 4096);
	}
	if (w != NULL) {
		kfree_data(w, w_cap * sizeof(*w));
	}
}

/*
 * var_apfs=1 / var_apfs=format: opt-in native LUN 0 GPT DSU userdata_gsi backing for /dev/ufs_darwin_var
 * (and /dev/rufs_darwin_var) when paired with ufs_native=1 ufs_nwr=1 ufs_ro=0.
 */
static bool
ufs_var_apfs_requested(void)
{
	char val[16] = "";

	if (!PE_parse_boot_arg_str("var_apfs", val, sizeof(val))) {
		return false;
	}
	return strcmp(val, "1") == 0 || strcmp(val, "format") == 0;
}

static bool
ufs_dsu_sys_magic_ok(const uint8_t *blk0)
{
	if (blk0 == NULL) {
		return false;
	}
	return memcmp(blk0, UFS_DSU_SYS_MAGIC, UFS_DSU_SYS_MAGIC_LEN) == 0 ||
	       memcmp(blk0 + 32, "NXSB", 4) == 0;
}

static bool
ufs_dsu_var_magic_ok(const uint8_t *blk0)
{
	if (blk0 == NULL) {
		return false;
	}
	return memcmp(blk0, UFS_DSU_VAR_MAGIC, UFS_DSU_VAR_MAGIC_LEN) == 0 ||
	       memcmp(blk0 + 32, "NXSB", 4) == 0;
}

/*
 * Native LUN 0 GPT dual-partition DSU /private/var setup (userdata_gsi -> /dev/ufs_darwin_var).
 * Enforces all 8 fail-closed preconditions: opt-in boot-args only, LUN 0 GPT metadata+userdata,
 * dual system_gsi + userdata_gsi from the same lp_metadata copy (4K-aligned, in-bounds, internally
 * non-overlapping, and 100% physically disjoint), block-0 ownership magic guards on both partitions,
 * write-once sealing strictly of userdata_gsi windows on LUN 0, publishing /dev/ufs_darwin_var +
 * /dev/rufs_darwin_var + disk0 (if unpublished) while keeping ufs_write_part = -1, and fail-closed
 * RO latch + cleanup on any failure.
 */
static bool
ufs_dsu_var_setup(void)
{
	uint64_t meta_lba = 0, meta_blocks = 0, data_lba = 0, data_blocks = 0;
	uint64_t meta_base, meta_bytes, data_base, data_bytes, data_sectors;
	uint64_t found = 0, sys_total = 0, var_total = 0;
	uint32_t first_sys_n = 0, first_var_n = 0;
	uint32_t sys_m = 0, var_m = 0;
	uint8_t *w_scan = NULL, *lp_buf = NULL, *blk0 = NULL;
	struct ufs_lp_extent *got_sys = NULL, *got_var = NULL, *first_sys = NULL, *first_var = NULL;
	struct ufs_dsu_extent *sys_ext = NULL, *var_ext = NULL, *all_ext = NULL;
	struct ufshc_window *win = NULL;
	void *bnode = NULL, *cnode = NULL;
	const char *why = NULL, *last_parse_why = NULL;
	bool ok = false;

	/* Precondition (1): opt-in boot-args only */
	if (!ufs_native_on || ufs_nwr != 1 || !ufs_ro_explicit_zero || ufs_scratch_test != 0 ||
	    ufs_write_part >= 0 || !ufs_var_apfs_requested() || ufshc_ro_latched()) {
		why = "precondition 1: requires ufs_native_on, ufs_nwr=1, explicit ufs_ro=0, ufs_scratch_test=0, no GPT darwin write_part, var_apfs=1|format";
		goto fail;
	}

	/* Precondition (2): native LUN 0 GPT discovery -> metadata + userdata */
	if (!ufs_gpt_find_lun0(&meta_lba, &meta_blocks, &data_lba, &data_blocks)) {
		why = "precondition 2: native LUN 0 GPT discovery failed";
		goto fail;
	}
	if (data_blocks == 0 || data_lba > UINT64_MAX / 4096 || data_blocks > UINT64_MAX / 4096 ||
	    data_blocks > (UINT64_MAX / 4096) - data_lba || meta_blocks == 0 ||
	    meta_lba > UINT64_MAX / 4096 || meta_blocks > UINT64_MAX / 4096 ||
	    meta_blocks > (UINT64_MAX / 4096) - meta_lba) {
		why = "precondition 2: GPT partition range overflows 64 bits";
		goto fail;
	}
	meta_base = meta_lba * 4096;
	meta_bytes = meta_blocks * 4096;
	data_base = data_lba * 4096;
	data_bytes = data_blocks * 4096;
	data_sectors = data_bytes / 512;

	/* Precondition (3): scan metadata natively for dual system_gsi + userdata_gsi in same lp_metadata copy */
	w_scan = kalloc_data(UFS_GPT_SCAN_CHUNK, Z_WAITOK);
	lp_buf = kalloc_data(UFS_GPT_SCAN_CHUNK, Z_WAITOK);
	got_sys = kalloc_data(HC_WINDOWS_MAX * sizeof(*got_sys), Z_WAITOK);
	got_var = kalloc_data(HC_WINDOWS_MAX * sizeof(*got_var), Z_WAITOK);
	first_sys = kalloc_data(HC_WINDOWS_MAX * sizeof(*first_sys), Z_WAITOK);
	first_var = kalloc_data(HC_WINDOWS_MAX * sizeof(*first_var), Z_WAITOK);
	if (w_scan == NULL || lp_buf == NULL || got_sys == NULL || got_var == NULL ||
	    first_sys == NULL || first_var == NULL) {
		why = "precondition 3: no memory for metadata scan";
		goto fail;
	}

	for (uint64_t at = 0, last = 0; !last && at < meta_bytes; at += UFS_GPT_SCAN_CHUNK) {
		uint64_t n = meta_bytes - at < UFS_GPT_SCAN_CHUNK ? meta_bytes - at : UFS_GPT_SCAN_CHUNK;

		n -= n % 4096;
		if (n == 0) {
			break;
		}
		last = (at + n == meta_bytes);
		if (ufshc_read(0, meta_base + at, w_scan, n) != 0) {
			why = "precondition 3: native read of metadata partition failed";
			goto fail;
		}
		for (uint64_t b = 0; b + 4096 <= n; b += 4096) {
			const uint8_t *cand = w_scan + b;
			uint64_t room = n - b;
			const char *pw_s = NULL, *pw_v = NULL;
			uint32_t ks, kv;

			if (ufs_le32(cand) != UFS_LP_GEOMETRY) {
				continue;
			}
			if (room < (128u << 10) && !last) {
				uint64_t want = meta_bytes - (at + b);

				if (want > UFS_GPT_SCAN_CHUNK) {
					want = UFS_GPT_SCAN_CHUNK;
				}
				want -= want % 4096;
				if (want >= 4096 && ufshc_read(0, meta_base + at + b, lp_buf, want) == 0) {
					cand = lp_buf;
					room = want;
				}
			}
			ks = ufs_lp_parse(cand, room, data_sectors, "system_gsi", got_sys, &pw_s);
			kv = ufs_lp_parse(cand, room, data_sectors, "userdata_gsi", got_var, &pw_v);
			if (ks == 0 || kv == 0) {
				if (pw_v != NULL) {
					last_parse_why = pw_v;
				} else if (pw_s != NULL) {
					last_parse_why = pw_s;
				}
				continue;
			}
			if (found++ == 0) {
				memcpy(first_sys, got_sys, ks * sizeof(*got_sys));
				memcpy(first_var, got_var, kv * sizeof(*got_var));
				first_sys_n = ks;
				first_var_n = kv;
			} else if (ks != first_sys_n || kv != first_var_n ||
			    memcmp(first_sys, got_sys, ks * sizeof(*got_sys)) != 0 ||
			    memcmp(first_var, got_var, kv * sizeof(*got_var)) != 0) {
				why = "precondition 3: conflicting copies of dual lp_metadata";
				goto fail;
			}
		}
	}
	if (found == 0 || first_sys_n == 0 || first_var_n == 0 ||
	    first_sys_n > HC_WINDOWS_MAX || first_var_n > HC_WINDOWS_MAX) {
		why = last_parse_why != NULL ? last_parse_why : "precondition 3: no lp_metadata copy containing both system_gsi and userdata_gsi";
		goto fail;
	}

	sys_ext = kalloc_data(first_sys_n * sizeof(*sys_ext), Z_WAITOK);
	var_ext = kalloc_data(first_var_n * sizeof(*var_ext), Z_WAITOK);
	if (sys_ext == NULL || var_ext == NULL) {
		why = "precondition 3: no memory for extent tables";
		goto fail;
	}

	/* Validate system_gsi extents: non-empty, 4K-aligned, inside userdata, no 64-bit overflow */
	for (uint32_t x = 0; x < first_sys_n; x++) {
		uint64_t ext_off, ext_bytes;

		if (first_sys[x].count == 0 || (first_sys[x].sector % 8) != 0 || (first_sys[x].count % 8) != 0) {
			why = "precondition 3: system_gsi extent is empty or not 4K-aligned";
			goto fail;
		}
		if (first_sys[x].sector > UINT64_MAX / 512 || first_sys[x].count > UINT64_MAX / 512) {
			why = "precondition 3: system_gsi extent overflows 64 bits";
			goto fail;
		}
		ext_off = first_sys[x].sector * 512;
		ext_bytes = first_sys[x].count * 512;
		if (ext_off > data_bytes || ext_bytes > data_bytes - ext_off || ext_bytes > UINT64_MAX - sys_total) {
			why = "precondition 3: system_gsi extent outside userdata";
			goto fail;
		}
		sys_ext[sys_m].image_at = sys_total;
		sys_ext[sys_m].unit_at = data_base + ext_off;
		sys_ext[sys_m].len = ext_bytes;
		sys_total += ext_bytes;
		sys_m++;
	}

	/* Validate userdata_gsi extents: non-empty, 4K-aligned, inside userdata, no 64-bit overflow */
	for (uint32_t x = 0; x < first_var_n; x++) {
		uint64_t ext_off, ext_bytes;

		if (first_var[x].count == 0 || (first_var[x].sector % 8) != 0 || (first_var[x].count % 8) != 0) {
			why = "precondition 3: userdata_gsi extent is empty or not 4K-aligned";
			goto fail;
		}
		if (first_var[x].sector > UINT64_MAX / 512 || first_var[x].count > UINT64_MAX / 512) {
			why = "precondition 3: userdata_gsi extent overflows 64 bits";
			goto fail;
		}
		ext_off = first_var[x].sector * 512;
		ext_bytes = first_var[x].count * 512;
		if (ext_off > data_bytes || ext_bytes > data_bytes - ext_off || ext_bytes > UINT64_MAX - var_total) {
			why = "precondition 3: userdata_gsi extent outside userdata";
			goto fail;
		}
		var_ext[var_m].image_at = var_total;
		var_ext[var_m].unit_at = data_base + ext_off;
		var_ext[var_m].len = ext_bytes;
		var_total += ext_bytes;
		var_m++;
	}
	if (sys_m == 0 || var_m == 0 || sys_total == 0 || var_total == 0) {
		why = "precondition 3: empty system_gsi or userdata_gsi extent list";
		goto fail;
	}

	/* Sort union of system_gsi + userdata_gsi extents by physical unit_at: proves internal non-overlap AND 100% disjointness */
	{
		uint32_t total_m = sys_m + var_m;

		all_ext = kalloc_data(total_m * sizeof(*all_ext), Z_WAITOK);
		if (all_ext == NULL) {
			why = "precondition 3: no memory for overlap/disjoint check";
			goto fail;
		}
		memcpy(all_ext, sys_ext, sys_m * sizeof(*all_ext));
		memcpy(all_ext + sys_m, var_ext, var_m * sizeof(*all_ext));
		for (uint32_t gap = total_m / 2; gap > 0; gap /= 2) {
			for (uint32_t i = gap; i < total_m; i++) {
				struct ufs_dsu_extent t = all_ext[i];
				uint32_t j = i;

				for (; j >= gap && ufs_extent_order(&all_ext[j - gap], &t) > 0; j -= gap) {
					all_ext[j] = all_ext[j - gap];
				}
				all_ext[j] = t;
			}
		}
		for (uint32_t i = 1; i < total_m; i++) {
			if (all_ext[i].unit_at < all_ext[i - 1].unit_at ||
			    all_ext[i].unit_at - all_ext[i - 1].unit_at < all_ext[i - 1].len) {
				why = "precondition 3: overlapping extents within or between system_gsi and userdata_gsi";
				kfree_data(all_ext, total_m * sizeof(*all_ext));
				all_ext = NULL;
				goto fail;
			}
		}
		kfree_data(all_ext, total_m * sizeof(*all_ext));
		all_ext = NULL;
	}

	/* Preconditions (4) & (5): native block-0 readback ownership magic guards on both partitions */
	blk0 = kalloc_data(4096, Z_WAITOK);
	if (blk0 == NULL) {
		why = "precondition 4: no memory for block-0 magic readback";
		goto fail;
	}
	if (ufshc_read(0, sys_ext[0].unit_at, blk0, 4096) != 0) {
		why = "precondition 4: native read of system_gsi block 0 failed";
		goto fail;
	}
	if (!ufs_dsu_sys_magic_ok(blk0)) {
		why = "precondition 4: system_gsi block 0 fails HAKIOS-DSU-OP15 / NXSB magic guard";
		goto fail;
	}
	if (ufshc_read(0, var_ext[0].unit_at, blk0, 4096) != 0) {
		why = "precondition 5: native read of userdata_gsi block 0 failed";
		goto fail;
	}
	if (!ufs_dsu_var_magic_ok(blk0)) {
		why = "precondition 5: userdata_gsi block 0 fails HAKIOS-VAR-INIT0 / NXSB magic guard";
		goto fail;
	}

	/* Precondition (6): build ufshc_window strictly from userdata_gsi, sort+validate, seal write-once, enable writes */
	win = kalloc_data(var_m * sizeof(*win), Z_WAITOK);
	if (win == NULL) {
		why = "precondition 6: no memory for write window table";
		goto fail;
	}
	for (uint32_t x = 0; x < var_m; x++) {
		uint64_t lba = var_ext[x].unit_at / 4096;
		uint64_t blks = var_ext[x].len / 4096;

		if (var_ext[x].unit_at % 4096 != 0 || var_ext[x].len % 4096 != 0 ||
		    lba < data_lba || lba > data_lba + data_blocks || blks > (data_lba + data_blocks) - lba) {
			why = "precondition 6: userdata_gsi window outside userdata bounds";
			goto fail;
		}
		win[x].lun = 0;
		win[x].first = lba;
		win[x].blocks = blks;
	}
	if ((why = ufshc_windows_check(win, var_m)) != NULL) {
		goto fail;
	}
	if (ufshc_windows_set(win, var_m) != 0) {
		why = "precondition 6: ufshc_windows_set failed to seal userdata_gsi windows";
		goto fail;
	}

	/* Precondition (7): activate DSU var backing, publish /dev/ufs_darwin_var + /dev/rufs_darwin_var + disk0, then enable writes */
	if (ufs_dsu_var_ext != NULL) {
		kfree_data(ufs_dsu_var_ext, ufs_dsu_var_ext_cap * sizeof(*ufs_dsu_var_ext));
	}
	ufs_dsu_var_ext = var_ext;
	ufs_dsu_var_ext_cap = first_var_n;
	ufs_dsu_var_n = var_m;
	ufs_dsu_var_bytes = var_total;
	var_ext = NULL;                 /* ownership transferred to ufs_dsu_var_ext */
	ufs_var_dsu_on = true;

	bnode = devfs_make_node(makedev(ufs_bmajor, UFS_VAR_MINOR), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "ufs_darwin_var");
	if (bnode == NULL) {
		why = "precondition 7: devfs_make_node(ufs_darwin_var) failed";
		goto fail;
	}
	cnode = devfs_make_node(makedev(ufs_cmajor, UFS_VAR_MINOR), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rufs_darwin_var");
	if (cnode == NULL) {
		why = "precondition 7: devfs_make_node(rufs_darwin_var) failed";
		goto fail;
	}
	if (!ufs_disk0_published) {
		if (hakios_media_publish("disk0", ufs_dsu_var_bytes, 4096, ufs_bmajor, UFS_VAR_MINOR) != 0) {
			why = "precondition 7: hakios_media_publish(disk0) failed";
			goto fail;
		}
		ufs_disk0_published = true;
	}
	ufshc_writes_enable(true);
	if (!ufshc_can_write()) {
		why = "precondition 6: ufshc_can_write is false after sealing userdata_gsi windows";
		goto fail;
	}
	ufs_nwr_on = true;
	ufs_ro_latched = false;         /* ufs_write_part stays -1; ufs_request() refuses BLOCK_OP_WRITE on !UFS_OWN */
	{
		uint64_t first_lba = win[0].first;
		uint64_t last_lba = win[var_m - 1].first + win[var_m - 1].blocks - 1;

		printf("ufs: dsu var: /dev/ufs_darwin_var backed by userdata_gsi (%u extents, %llu MiB, LBA %llu..%llu, "
		    "sealed write-once on LUN 0)\n", var_m, var_total >> 20, first_lba, last_lba);
	}
	ok = true;

fail:
	if (!ok) {
		/* Precondition (8): fail-closed cleanup + irreversible RO latch */
		if (cnode != NULL) {
			devfs_remove(cnode);
		}
		if (bnode != NULL) {
			devfs_remove(bnode);
		}
		ufs_var_dsu_on = false;
		ufs_nwr_on = false;
		ufs_nwr = 0;
		ufs_ro_latched = true;
		ufshc_writes_enable(false);
		ufshc_latch_ro();
		if (ufs_dsu_var_ext != NULL) {
			kfree_data(ufs_dsu_var_ext, ufs_dsu_var_ext_cap * sizeof(*ufs_dsu_var_ext));
			ufs_dsu_var_ext = NULL;
			ufs_dsu_var_ext_cap = 0;
			ufs_dsu_var_n = 0;
			ufs_dsu_var_bytes = 0;
		}
		printf("ufs: dsu var: REFUSED (%s); RO latched, /dev/ufs_darwin_var not published\n",
		    why != NULL ? why : "unknown failure");
	}
	if (win != NULL) {
		kfree_data(win, var_m * sizeof(*win));
	}
	if (blk0 != NULL) {
		kfree_data(blk0, 4096);
	}
	if (sys_ext != NULL) {
		kfree_data(sys_ext, first_sys_n * sizeof(*sys_ext));
	}
	if (var_ext != NULL) {
		kfree_data(var_ext, first_var_n * sizeof(*var_ext));
	}
	if (first_var != NULL) {
		kfree_data(first_var, HC_WINDOWS_MAX * sizeof(*first_var));
	}
	if (first_sys != NULL) {
		kfree_data(first_sys, HC_WINDOWS_MAX * sizeof(*first_sys));
	}
	if (got_var != NULL) {
		kfree_data(got_var, HC_WINDOWS_MAX * sizeof(*got_var));
	}
	if (got_sys != NULL) {
		kfree_data(got_sys, HC_WINDOWS_MAX * sizeof(*got_sys));
	}
	if (lp_buf != NULL) {
		kfree_data(lp_buf, UFS_GPT_SCAN_CHUNK);
	}
	if (w_scan != NULL) {
		kfree_data(w_scan, UFS_GPT_SCAN_CHUNK);
	}
	return ok;
}

/*
 * Configure staged native write modes (ufs_nw=1 dry-run, ufs_nw=2 shadow CRC, ufs_nwr=1 real native writes,
 * ufs_scratch_test=1 scoped M7.2B scratch test, var_apfs=1|format DSU userdata_gsi backing).
 * Native writes can ONLY be enabled when explicit ufs_nwr=1 AND NOT ufs_ro=1 AND multi-extent windows validate & seal.
 */
static void
ufs_nw_setup(void)
{
	/*
	 * ufs_nw=1: dry-run native write planner (checks every piece with ufshc_write_check(), writes 0 native bytes).
	 * ufs_nw=2: shadow CRC verification (reads loader writes back natively and compares CRCs).
	 * ufs_nwr=1: real native UFS writes (WRITE(10)+FUA + SYNCHRONIZE CACHE(10) + readback verify), only when ufs_ro=0.
	 * ufs_scratch_test=1: opt-in M7.2B scoped 64 MiB scratch write/readback/Hibern8 test (requires ufs_nwr=1 ufs_ro=0).
	 */
	PE_parse_boot_argn("ufs_nw", &ufs_nw, sizeof(ufs_nw));
	PE_parse_boot_argn("ufs_nwr", &ufs_nwr, sizeof(ufs_nwr));
	PE_parse_boot_argn("ufs_scratch_test", &ufs_scratch_test, sizeof(ufs_scratch_test));
	if (ufs_nw > 2) {
		ufs_nw = 0;
	}
	if (ufs_nwr > 1) {
		ufs_nwr = 0;
	}
	if (ufs_nw == 1 && ufs_nwr == 0 && ufs_native_on) {
		if (!ufs_dsu_native || ufs_dsu_n == 0) {
			(void)ufs_dsu_find(NULL);
		}
		if (ufs_dsu_native && ufs_dsu_n > 0) {
			ufs_dsu_dryrun();
		} else {
			printf("ufs: dsu dryrun: skipped (no native DSU extents discovered)\n");
		}
	}
	if (ufs_scratch_test != 0) {
		ufs_scratch_test_run();
		ufs_ro_latched = true;
		ufshc_latch_ro();
		ufs_nw = 0;
		ufs_nwr = 0;
		ufs_nwr_on = false;
		return;
	}
	if (ufs_write_part < 0 && ufs_nwr == 1 && ufs_ro_explicit_zero && ufs_var_apfs_requested()) {
		(void)ufs_dsu_var_setup();
		return;
	}
	if (ufs_ro_latched) {
		if (ufs_nw != 0 || ufs_nwr != 0) {
			printf("ufs: nw: refused: read-only latch is set (ufs_ro=1)\n");
		}
		ufs_nw = 0;
		ufs_nwr = 0;
		ufs_nwr_on = false;
		return;
	}
	if (ufs_nw == 0 && ufs_nwr == 0) {
		return;
	}
	{
		const char *why = NULL;

		if (ufs_write_part < 0 || !ufs_native_on) {
			why = "darwin takes no writes this run (ufs_write=1), or native reads are not active";
		} else {
			(void)ufs_plan_make(&why);
		}
		if (why != NULL) {
			printf("ufs: nw: off: %s\n", why);
			ufs_nw = 0;
			ufs_nwr = 0;
			return;
		}
	}
	if (ufs_nwr == 1) {
		if (ufshc_windows_set(ufs_plan, ufs_plan_n) != 0) {
			printf("ufs: nw: write windows were not sealed: native writes stay off\n");
			ufs_nwr = 0;
		} else {
			ufshc_writes_enable(true);
			ufs_nwr_on = true;
		}
	}
	printf("ufs: nw: writes through the loader%s%s; native writes %s\n",
	    ufs_nw == 1 ? ", each native write planned (ufs_nw=1, dry run)" : "",
	    ufs_nw == 2 ? ", each read back natively (ufs_nw=2, shadow)" : "",
	    ufs_nwr_on ? "ON for the store (ufs_nwr=1)" : "off");
}

/*
 * ufs_native_check=1: what this kernel's own driver reads is what the loader reads, byte for
 * byte. Spans are read a batch at a time, first all through the loader (UEFI's list in), then
 * all here (this kernel's list in, proved), and compared.
 */
struct ufs_span {
	uint32_t part;
	uint64_t offset, len;
};

#define UFS_CMP_BUFFER      (32u << 20)

static uint8_t *ufs_cmp_x, *ufs_cmp_y;
static uint64_t ufs_cmp_mailbox_ns, ufs_cmp_native_ns, ufs_cmp_bytes, ufs_cmp_spans, ufs_cmp_differ, ufs_cmp_failed;

static bool
ufs_compare_batch(const struct ufs_span *s, uint32_t n, const char *what, bool quiet)
{
	uint64_t at, t, ns, hx = 0xcbf29ce484222325ULL, hy = hx, bytes = 0, mailbox_ns, native_ns;
	bool same = true;
	int e = 0;

	t = mach_absolute_time();
	if (ufs_native_out("the loader reads, to compare") != 0) {
		e = EIO;
	}
	at = 0;
	for (uint32_t i = 0; e == 0 && i < n; at += s[i].len, i++) {
		e = ufs_read_mailbox(s[i].part, s[i].offset, ufs_cmp_x + at, s[i].len);
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - t, &mailbox_ns);
	t = mach_absolute_time();
	if (e == 0 && ufs_native_in(true) != 0) {
		e = EIO;
	}
	at = 0;
	for (uint32_t i = 0; e == 0 && i < n; at += s[i].len, i++) {
		e = ufs_read_native(s[i].part, s[i].offset, ufs_cmp_y + at, s[i].len);
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - t, &native_ns);
	ufs_cmp_mailbox_ns += mailbox_ns;
	ufs_cmp_native_ns += native_ns;
	if (e != 0) {
		printf("ufs: native check: %s: a read failed (%d): STOP\n", what, e);
		ufs_cmp_failed++;
		return false;
	}
	at = 0;
	for (uint32_t i = 0; i < n; i++) {
		if (memcmp(ufs_cmp_x + at, ufs_cmp_y + at, s[i].len) != 0) {
			uint64_t k = 0;

			while (ufs_cmp_x[at + k] == ufs_cmp_y[at + k]) {
				k++;
			}
			printf("ufs: native check: %s %s: DIFFERENT at byte %llu (%02x through the loader, %02x here): STOP\n",
			    ufs_page->part[s[i].part].name, what, s[i].offset + k, ufs_cmp_x[at + k], ufs_cmp_y[at + k]);
			same = false;
			ufs_cmp_differ++;
		}
		hx = ufs_fnv(hx, ufs_cmp_x + at, s[i].len);
		hy = ufs_fnv(hy, ufs_cmp_y + at, s[i].len);
		at += s[i].len;
		bytes += s[i].len;
	}
	ufs_cmp_spans += n;
	ufs_cmp_bytes += bytes;
	if (!quiet || !same) {
		printf("ufs: native check: %s %s: %u span(s), %llu bytes from %llu: %s (fnv %llx / %llx); loader %llu ms, here "
		    "%llu ms (switches included)\n", ufs_page->part[s[0].part].name, what, n, bytes, s[0].offset,
		    same ? "the same" : "NOT THE SAME", hx, hy, mailbox_ns / 1000000, native_ns / 1000000);
	}
	return same;
}

/* Bytes [offset, offset + len) of an entry, compared a buffer at a time; FNV-1a of the first ref bytes too */
static bool
ufs_compare(uint32_t part, uint64_t offset, uint64_t len, uint64_t ref, const char *what)
{
	uint64_t done = 0, href = 0xcbf29ce484222325ULL;
	bool same = true;

	while (done < len && same) {
		struct ufs_span s = { part, offset + done, len - done < UFS_CMP_BUFFER ? len - done : UFS_CMP_BUFFER };

		same = ufs_compare_batch(&s, 1, what, true);
		if (same && ref > done) {
			href = ufs_fnv(href, ufs_cmp_x, ref - done < s.len ? ref - done : s.len);
		}
		done += s.len;
	}
	printf("ufs: native check: %s %s: %llu bytes from %llu: %s%s", ufs_page->part[part].name, what, done, offset,
	    same ? "the same" : "NOT THE SAME", ref ? "" : "\n");
	if (ref) {
		printf("; fnv %llx over the first %llu bytes (the loader's own survey hashes them)\n", href, ref);
	}
	return same;
}

static void
ufs_native_check(void)
{
	uint8_t *h = kalloc_data(4096, Z_WAITOK);
	uint32_t part;
	bool going = true;

	ufs_cmp_x = kalloc_data(UFS_CMP_BUFFER, Z_WAITOK);
	ufs_cmp_y = kalloc_data(UFS_CMP_BUFFER, Z_WAITOK);
	if (h == NULL || ufs_cmp_x == NULL || ufs_cmp_y == NULL) {
		printf("ufs: native check: no memory\n");
		return;
	}
	printf("ufs: native check: through the loader and through this kernel's own driver, compared\n");
	/* every unit's GPT: protective MBR, header, table; the backup table and header at the end */
	for (uint32_t i = 0; going && i < ufs_parts; i++) {
		volatile struct loader_block_part *e = &ufs_page->part[i];
		uint64_t entries_lba, count, size, table, alt, alt_entries;
		uint32_t want, got, header_size;

		if ((e->flags & BLOCK_PART_UNIT) == 0 || ufs_lun[i] == 0xff) {
			continue;
		}
		if (ufs_native_out("the loader reads, to compare") != 0 || ufs_read_mailbox(i, 4096, h, 4096) != 0) {
			going = false;
			break;
		}
		entries_lba = *(uint64_t *)(h + 72);
		count = *(uint32_t *)(h + 80);
		size = *(uint32_t *)(h + 84);
		alt = *(uint64_t *)(h + 32);
		table = (count * size + 4095) / 4096;
		want = *(uint32_t *)(h + 16);
		*(uint32_t *)(h + 16) = 0;
		/* (the header's own size, read off the disk: 92 bytes at least and a block at most, or no sum is taken over it) */
		header_size = *(uint32_t *)(h + 12);
		got = header_size >= 92 && header_size <= 4096 ? crc32(0, h, header_size) : ~want;
		printf("ufs: native check: %s (LUN %u): GPT header crc %s (%x), table at block %llu, %llu entries of %llu bytes, "
		    "backup header at block %llu\n", e->name, ufs_lun[i], got == want ? "right" : "WRONG", got, entries_lba, count,
		    size, alt);
		going = ufs_compare(i, 0, (entries_lba + table) * 4096, 0, "GPT (MBR, header, table)");
		if (!going || alt >= e->blocks || ufs_native_out("the loader reads, to compare") != 0 ||
		    ufs_read_mailbox(i, alt * 4096, h, 4096) != 0 || memcmp(h, "EFI PART", 8) != 0 ||
		    (alt_entries = *(uint64_t *)(h + 72)) > alt) {
			printf("ufs: native check: %s: no backup GPT header at block %llu: STOP\n", e->name, alt);
			going = false;
			break;
		}
		going = ufs_compare(i, alt_entries * 4096, (alt + 1 - alt_entries) * 4096, 0, "backup GPT (table, header)");
	}
	/* the partitions there are images of, whole */
	for (part = 0; going && part < ufs_parts; part++) {
		if ((ufs_page->part[part].flags & BLOCK_PART_UNIT) || ufs_lun[part] == 0xff) {
			continue;
		}
		for (unsigned r = 0; going && r < sizeof(ufs_references) / sizeof(ufs_references[0]); r++) {
			if (ufs_is_reference((const char *)ufs_page->part[part].name, ufs_references[r].name)) {
				going = ufs_compare(part, 0, ufs_part_bytes(part), ufs_references[r].bytes, "whole");
			}
		}
	}
	/* super's geometry and metadata */
	if (going && (part = ufs_entry("super")) < BLOCK_MAX_PARTS && ufs_lun[part] != 0xff) {
		going = ufs_compare(part, 0, 8 << 20, 0, "first 8 MB (geometry, metadata)");
	}
	/* darwin: 32 spread megabytes, 256 scattered blocks, 32 pieces that begin and end inside a block */
	if (going && (part = ufs_entry("darwin")) < BLOCK_MAX_PARTS && ufs_lun[part] != 0xff) {
		struct ufs_span s[256];
		uint64_t bytes = ufs_part_bytes(part), seed = 0x9e3779b97f4a7c15ULL;

		for (uint32_t k = 0; k < 32; k++) {
			s[k] = (struct ufs_span){ part, (bytes - (1 << 20)) / 32 * k / 4096 * 4096, 1 << 20 };
		}
		going = ufs_compare_batch(s, 32, "spread megabytes", false);
		for (uint32_t k = 0; k < 256; k++) {
			seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
			s[k] = (struct ufs_span){ part, (seed >> 16) % (bytes / 4096) * 4096, 4096 };
		}
		going = going && ufs_compare_batch(s, 256, "scattered blocks", false);
		for (uint32_t k = 0; k < 32; k++) {
			seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
			s[k] = (struct ufs_span){ part, (seed >> 16) % (bytes - (2 << 20)), 1 + (seed >> 40) % (512 << 10) };
		}
		going = going && ufs_compare_batch(s, 32, "unaligned pieces", false);
	}
	kfree_data(h, 4096);
	printf("ufs: native check %s: %llu spans, %llu bytes, %llu NOT THE SAME, %llu failed reads; through the loader %llu ms, "
	    "through this kernel's own driver %llu ms (list switches included)\n", going ? "done" : "STOPPED", ufs_cmp_spans,
	    ufs_cmp_bytes, ufs_cmp_differ, ufs_cmp_failed, ufs_cmp_mailbox_ns / 1000000, ufs_cmp_native_ns / 1000000);
	ufs_native_out("after the check");
	ufshc_report("after the check");
}

/*
 * ufs_native_bench=1 (with ufs_native=1): what the flash gives with N reads in flight -- N
 * threads each reading at random places of darwin, a size at a time -- MB/s and microseconds a
 * read, for 1, 2, 4, 8, 16 and 31 threads. Then back to the loader.
 */
struct ufs_nb {
	uint32_t part, size, per_thread;
	uint64_t span, seed;
	volatile uint32_t left;
	int error;
};

static void
ufs_nb_thread(void *arg, __unused wait_result_t wr)
{
	struct ufs_nb *nb = arg;
	uint8_t *buf = kalloc_data(nb->size, Z_WAITOK);
	uint64_t seed = os_atomic_add(&nb->seed, 0x9e3779b97f4a7c15ULL, relaxed);

	for (uint32_t i = 0; buf != NULL && i < nb->per_thread; i++) {
		int e;

		seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
		e = ufs_read_native(nb->part, (seed >> 20) % (nb->span / nb->size) * nb->size, buf, nb->size);
		if (e != 0) {
			nb->error = e;
		}
	}
	if (buf != NULL) {
		kfree_data(buf, nb->size);
	}
	lck_mtx_lock(&ufs_lock);
	nb->left--;
	wakeup(nb);
	lck_mtx_unlock(&ufs_lock);
}

static void
ufs_native_bench(void)
{
	static const uint32_t sizes[] = { 4096, 32768, 131072, 524288 };
	static const uint32_t threads[] = { 1, 2, 4, 8, 16, 31 };
	uint32_t part = ufs_entry("darwin");

	if (part >= BLOCK_MAX_PARTS || ufs_lun[part] == 0xff) {
		printf("ufs: native bench: no darwin\n");
		return;
	}
	for (unsigned z = 0; z < sizeof(sizes) / sizeof(sizes[0]); z++) {
		for (unsigned t = 0; t < sizeof(threads) / sizeof(threads[0]); t++) {
			struct ufs_nb nb = {
				.part = part, .size = sizes[z], .span = ufs_part_bytes(part),
				.per_thread = (sizes[z] <= 32768 ? 8192 : 2048) / threads[t] + 1, .seed = 12345 + z * 100 + t,
			};
			uint64_t started = mach_absolute_time(), ns, bytes;

			nb.left = threads[t];
			for (uint32_t i = 0; i < threads[t]; i++) {
				thread_t th;

				if (kernel_thread_start(ufs_nb_thread, &nb, &th) == KERN_SUCCESS) {
					thread_deallocate(th);
				} else {
					lck_mtx_lock(&ufs_lock);
					nb.left--;
					lck_mtx_unlock(&ufs_lock);
				}
			}
			lck_mtx_lock(&ufs_lock);
			while (nb.left > 0) {
				msleep(&nb, &ufs_lock, PRIBIO, "ufsbench", NULL);
			}
			lck_mtx_unlock(&ufs_lock);
			absolutetime_to_nanoseconds(mach_absolute_time() - started, &ns);
			bytes = (uint64_t)nb.per_thread * threads[t] * sizes[z];
			printf("ufs: native bench: %6u bytes, %2u in flight: %4llu MB/s, %6llu reads/s, %5llu us a read%s\n",
			    sizes[z], threads[t], ns ? bytes * 1000 / ns : 0, ns ? (bytes / sizes[z]) * 1000000000ULL / ns : 0,
			    ns / 1000 * threads[t] / (bytes / sizes[z]), nb.error ? " (ERRORS)" : "");
		}
	}
	ufshc_report("after the bench");
}

/* kern.hakios.ufs_native: 1 while reads go through this kernel's own driver; 0 or 1 may be set */
static int
ufs_sysctl_native(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = ufs_native_on, error, changed = 0;

	error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error != 0 || !changed) {
		return error;
	}
	if (value != 0) {
		if (!(ufs_native_mapped && ufshc_available()) || ufs_native_in(true) != 0) {
			return ENXIO;
		}
		ufs_native_on = true;
	} else {
		ufs_native_on = false;
		ufs_native_out("kern.hakios.ufs_native=0");
	}
	return 0;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, ufs_native, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    ufs_sysctl_native, "I", "1: the phone's storage is read by this kernel's own UFS driver, 0: through the loader");
SYSCTL_QUAD(_kern_hakios, OID_AUTO, ufs_native_fallbacks, CTLFLAG_RD | CTLFLAG_LOCKED, &ufs_native_fallbacks,
    "times a read of this kernel's own UFS driver failed and the loader's was used instead");

/* ---- the loader watched ---- */

static const char *
ufs_watch_stage_name(uint32_t stage)
{
	switch (stage) {
	case 1: return "the top of its loop";
	case 2: return "feeding the hypervisor's watchdog";
	case 3: return "the firmware's charger protocols";
	case 4: return "looking at this kernel's request";
	case 41: return "a read or write of this kernel's through the firmware's Block I/O";
	case 5: return "looking at USB";
	case 51: return "the firmware's USB: queueing the receive";
	case 52: return "the firmware's USB: its events";
	case 53: return "a USB command";
	case 54: return "the firmware's USB: waiting for a transfer";
	case 55: return "feeding the watchdog from a USB wait";
	case 6: return "the pause between passes";
	default: return "a stage this kernel does not know";
	}
}

/*
 * Once a second: has the loader gone round its loop? Silent for three seconds, said once with where it stands (the stage,
 * its detail, how long it has been in it); said again when it goes round again. The log stays in memory across the
 * watchdog's reset, where "fastboot oem peek" finds it.
 */
static void
ufs_watch_loader(void *param __unused, wait_result_t wr __unused)
{
	uint64_t last = ufs_watch->beats, quiet = 0, rounds = 0;
	bool said = false;

	for (;;) {
		uint64_t beats;

		IOSleep(1000);
		beats = ufs_watch->beats;
		/* (said again once the log is kept: what the kernel prints as it starts does not reach the run's log) */
		if (++rounds == 30) {
			printf("ufs: the loader's loop is watched (%llu passes so far)\n", beats);
		}
		if (beats != last) {
			if (said) {
				printf("ufs: the loader goes round again after %llu s silent (%llu passes now)\n", quiet, beats);
			}
			last = beats;
			quiet = 0;
			said = false;
			continue;
		}
		if (++quiet >= 3 && !said) {
			uint64_t now = __builtin_arm_rsr64("CNTVCT_EL0"), at = ufs_watch->stage_at, freq = ufs_watch->freq;
			uint32_t stage = ufs_watch->stage, detail = ufs_watch->detail;

			said = true;
			printf("ufs: THE LOADER IS SILENT: no pass of its loop for %llu s (%llu passes); it is at stage %u, %s, detail %#x, "
			    "for %llu ms; this kernel's request %u, answered %u\n", quiet, beats, stage, ufs_watch_stage_name(stage), detail,
			    freq != 0 && now > at ? (now - at) * 1000 / freq : 0, ufs_page->ask.request, ufs_page->answer.answered);
		}
	}
}

static void
ufs_watch_start(void)
{
	thread_t thread;

	ufs_watch = (volatile struct loader_watch *)((volatile uint8_t *)ufs_page + sizeof(struct loader_block));
	if (ufs_watch->magic != WATCH_MAGIC) {
		printf("ufs: the loader keeps no watch of its loop (an older loader)\n");
		ufs_watch = NULL;
		return;
	}
	if (kernel_thread_start(ufs_watch_loader, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
		printf("ufs: the loader's loop is watched (%llu passes so far)\n", ufs_watch->beats);
	}
}

/*
 * Prime UEFI's slot 0 with a benign 1-block READ(10) on LUN 0 before ufshc_probe() inspects it:
 * an older loader/hook (without ufs_service.c's own seed) may leave SYNCHRONIZE CACHE(10) (CDB 0x35)
 * on LUN 4 in slot 0 after flushing/deleting its log, which causes ufshc_probe() to refuse takeover.
 * Strictly read-only (BLOCK_OP_READ of 1 native block at LBA 0 through the loader mailbox).
 */
static void
ufs_prime_slot0(void)
{
	uint32_t target = BLOCK_MAX_PARTS;
	uint32_t bs;
	uint8_t *tmp;
	int error;

	if (!ufs_ready || ufs_page == NULL || ufs_dead || ufs_closing || ufshc_list_in()) {
		return;
	}
	/*
	 * Pick a LUN 0 entry (explicit lun == 0, or lun == 0xff with unit == 0 when UEFI's device path
	 * omits LUN, as on Qualcomm UFSDxe). Prefer the whole unit0 (BLOCK_PART_UNIT) with 4096-byte
	 * blocks, then any 4096-byte LUN 0 partition, then any LUN 0 entry with blocks > 0.
	 */
	for (uint32_t i = 0; i < ufs_parts; i++) {
		volatile struct loader_block_part *e = &ufs_page->part[i];

		if (e->blocks == 0 || e->block_size == 0 || e->block_size > ufs_buffer_size) {
			continue;
		}
		if (!(e->lun == 0 || (e->lun == 0xff && e->unit == 0))) {
			continue;
		}
		if ((e->flags & BLOCK_PART_UNIT) != 0 && e->block_size == 4096) {
			target = i;
			break;
		}
		if (target == BLOCK_MAX_PARTS ||
		    (e->block_size == 4096 && ufs_page->part[target].block_size != 4096)) {
			target = i;
		}
	}
	if (target == BLOCK_MAX_PARTS) {
		printf("ufs: native: slot-0 prime skipped: no LUN 0 partition or unit\n");
		return;
	}
	bs = ufs_page->part[target].block_size;
	tmp = kalloc_data(bs, Z_WAITOK);
	if (tmp == NULL) {
		printf("ufs: native: slot-0 prime skipped: no memory\n");
		return;
	}
	error = ufs_read_mailbox(target, 0, tmp, bs);
	kfree_data(tmp, bs);
	if (error != 0) {
		printf("ufs: native: slot-0 prime failed on %s (unit %u, %u B, error %d)\n",
		    ufs_page->part[target].name, ufs_page->part[target].unit, bs, error);
	} else {
		printf("ufs: native: primed UEFI slot 0 via 1-block read of %s (unit %u, lba 0, %u B)\n",
		    ufs_page->part[target].name, ufs_page->part[target].unit, bs);
	}
}

/* ---- bringing it up ---- */

void
hakios_ufs_init(void)
{
	uint64_t pa = 0, buffer_pa;
	uint32_t check = 0, made = 0;
	vm_offset_t base;

	if (!PE_parse_boot_argn("ufs_shared_pa", &pa, sizeof(pa)) || pa == 0) {
		return;                 /* the loader was not asked for ufs=2: there is nothing to read through */
	}
	base = ml_io_map_unmappable((vm_offset_t)(pa & ~(UFS_PAGE - 1)),
	    ((pa & (UFS_PAGE - 1)) + sizeof(struct loader_block) + sizeof(struct loader_watch) + UFS_PAGE - 1) & ~(UFS_PAGE - 1),
	    VM_WIMG_WCOMB);
	ufs_page = (volatile struct loader_block *)(base + (pa & (UFS_PAGE - 1)));
	if (ufs_page->magic != BLOCK_MAGIC || ufs_page->version != BLOCK_VERSION ||
	    ufs_page->size != sizeof(struct loader_block) || ufs_page->parts > BLOCK_MAX_PARTS) {
		printf("ufs: the loader's page at %llx is not one this kernel knows (magic %llx, version %u, size %u)\n",
		    pa, ufs_page->magic, ufs_page->version, ufs_page->size);
		return;
	}
	if (ufs_page_wrong() != NULL) {
		printf("ufs: the loader's page at %llx is not used: %s\n", pa, ufs_page_wrong());
		return;
	}
	ufs_parts = ufs_page->parts;
	ufs_buffer_size = ufs_page->buffer_size;
	buffer_pa = ufs_page->buffer_pa;
	ufs_buffer = (uint8_t *)(ml_io_map_unmappable((vm_offset_t)(buffer_pa & ~(UFS_PAGE - 1)),
	    ((buffer_pa & (UFS_PAGE - 1)) + ufs_buffer_size + UFS_PAGE - 1) & ~(UFS_PAGE - 1), VM_WIMG_DEFAULT) +
	    (buffer_pa & (UFS_PAGE - 1)));
	ufs_seq = ufs_page->answer.answered;      /* a loader that served an earlier kernel counts on from there */
	ufs_watch_start();

	ufs_bmajor = bdevsw_add(-1, &ufs_bdevsw);
	ufs_cmajor = ufs_bmajor < 0 ? -1 : cdevsw_add_with_bdev(-1, &ufs_cdevsw, ufs_bmajor);
	if (ufs_cmajor < 0) {
		printf("ufs: no device numbers to be had\n");
		return;
	}
	for (uint32_t i = 0; i < ufs_parts; i++) {
		char name[48];

		ufs_bsize[i] = ufs_page->part[i].block_size;
		if (ufs_page->part[i].flags & BLOCK_PART_UNIT) {
			continue;               /* the units are for this kernel's own driver to be checked against */
		}
		snprintf(name, sizeof(name), "ufs_%s", ufs_page->part[i].name);
		if (devfs_make_node(makedev(ufs_bmajor, i), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "%s", name) == NULL) {
			printf("ufs: no node for %s (the same name twice?)\n", name);
			continue;
		}
		snprintf(name, sizeof(name), "rufs_%s", ufs_page->part[i].name);
		(void)devfs_make_node(makedev(ufs_cmajor, i), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "%s", name);
		made++;
	}
	ufs_ready = true;
	/* darwin, iOS's whole storage, as IOKit's disk0 (iokit/Kernel/BoardMedia.cpp: MobileGestalt's disk capacity) */
	for (uint32_t i = 0; i < ufs_parts; i++) {
		if (!(ufs_page->part[i].flags & BLOCK_PART_UNIT) && strncmp((const char *)ufs_page->part[i].name, "darwin", 7) == 0) {
			if (hakios_media_publish("disk0", ufs_page->part[i].blocks * ufs_page->part[i].block_size,
			    ufs_page->part[i].block_size, ufs_bmajor, (int)i) == 0) {
				ufs_disk0_published = true;
			}
			break;
		}
	}
	printf("ufs: %u partitions of the phone's storage as /dev/ufs_NAME and /dev/rufs_NAME, read only, "
	    "through the loader's page at %llx and its %u KB buffer\n", made, pa, ufs_buffer_size >> 10);
	ufs_workers_start();

	/*
	 * ufs_ro=1: irreversible read-only latch for all UFS devices (default 1 whenever the board has no storage { };
	 * never weakened to writable if storage.blocks == 0). Rejects write windows and BLOCK_OP_WRITE with EPERM.
	 * Exceptions (strictly opt-in, requiring explicit ufs_nwr=1 and ufs_ro=0):
	 *   - M7.2B scratch test (ufs_scratch_test=1 ufs_nwr=1 ufs_ro=0): defers ufshc_latch_ro(), then latches RO right after.
	 *   - M7.3 DSU /private/var (var_apfs=1|format ufs_nwr=1 ufs_ro=0 with ufs_scratch_test=0): defers ufshc_latch_ro()
	 *     until ufs_dsu_var_setup() validates all 8 preconditions and seals userdata_gsi write-once; fails closed to RO otherwise.
	 */
	bool scratch_defer_ro = false;
	bool dsu_var_defer_ro = false;
	{
		uint32_t ro = !UFS_OWN ? 1 : 0;
		uint32_t scratch_req = 0, nwr_req = 0;
		bool ro_explicit = PE_parse_boot_argn("ufs_ro", &ro, sizeof(ro)) != 0;
		bool var_apfs_req = ufs_var_apfs_requested();

		PE_parse_boot_argn("ufs_scratch_test", &scratch_req, sizeof(scratch_req));
		PE_parse_boot_argn("ufs_nwr", &nwr_req, sizeof(nwr_req));
		ufs_scratch_test = scratch_req;
		ufs_ro_explicit_zero = ro_explicit && (ro == 0);
		if (scratch_req == 1 && nwr_req == 1 && ufs_ro_explicit_zero) {
			if (!UFS_OWN) {
				ufs_ro_latched = true;
			}
			scratch_defer_ro = true;
		} else if (var_apfs_req && nwr_req == 1 && ufs_ro_explicit_zero && scratch_req == 0) {
			if (!UFS_OWN) {
				ufs_ro_latched = true;
			}
			dsu_var_defer_ro = true;
		} else if (!UFS_OWN || ro != 0) {
			ufs_ro_latched = true;
			ufshc_latch_ro();
		}
	}

	/*
	 * ufs_write=1: /dev/rufs_darwin takes writes, past the Darwin volume and the cryptexes. darwin
	 * has to be the partition the port was set up with, in everything the loader's table says of
	 * it; the loader looks at its GUIDs besides, and refuses the same bounds of its own accord.
	 */
	check = 0;
	if (PE_parse_boot_argn("ufs_write", &check, sizeof(check)) && check == 1) {
		uint32_t offered = ufs_page->write_part_plus_one;

		if (!UFS_OWN) {
			printf("ufs: nothing takes writes: this board's file does not say which partition is the port's own (storage { })\n");
			offered = 0;
		} else if (ufs_ro_latched) {
			printf("ufs: nothing takes writes: read-only latch is set (ufs_ro=1)\n");
			offered = 0;
		} else if (offered == 0 || offered > ufs_parts || ufs_page->write_first != UFS_WRITE_FIRST) {
			printf("ufs: the loader offers no partition to write into (ufs_write=1 on its command "
			    "line too, and a loader that knows about writes, built with the same board file)\n");
			offered = 0;
		}
		for (uint32_t i = 0; offered != 0 && i < ufs_parts; i++) {
			const char *why = NULL;

			if (strncmp((const char *)ufs_page->part[i].name, "darwin", 7) != 0) {
				continue;
			}
			if (i != offered - 1) {
				why = "the loader offers another partition";
			} else if (ufs_page->part[i].flags & BLOCK_PART_UNIT) {
				why = "it is a whole logical unit, not the partition";
			} else if (ufs_page->part[i].unit != 0) {
				/* the first unit UEFI lists, which this kernel's own driver reads as LUN 0 and
				 * has compared with the loader's reads; the device path this firmware gives
				 * says no logical unit number at all, so part[].lun is 0xff for every unit */
				why = "it is not on the first logical unit";
			} else if (ufs_page->part[i].start_lba != UFS_DARWIN_FIRST) {
				why = "it does not begin where it did";
			} else if (ufs_page->part[i].blocks != UFS_DARWIN_BLOCKS) {
				why = "it is not the size it was";
			} else if (ufs_page->part[i].block_size != 4096) {
				why = "its blocks are not 4096 bytes";
			}
			if (why != NULL) {
				printf("ufs: darwin: no write will be asked for: %s\n", why);
				continue;
			}
			ufs_write_part = (int)i;
		}
		if (ufs_write_part >= 0) {
			printf("ufs: /dev/rufs_darwin takes writes, whole blocks from %llu on (%llu MB of it); "
			    "everything else of the storage is read only\n", UFS_WRITE_FIRST,
			    (UFS_DARWIN_BLOCKS - UFS_WRITE_FIRST) * 4096 >> 20);
		} else {
			printf("ufs: nothing takes writes: darwin is not among the partitions\n");
		}
	}

	/*
	 * ufs_native=1: through this kernel's own driver instead, its own transfer list in the
	 * controller for the run, if all is as expected; 2: only look; 3: a dry run -- the list in and
	 * out again, and in once more for the end of the run to take out, no command sent.
	 */
	check = 0;
	memset(ufs_lun, 0xff, sizeof(ufs_lun));
	if (PE_parse_boot_argn("ufs_native", &check, sizeof(check)) && check != 0) {
		struct ufshc_loader offer = {
			.hc_pa = ufs_page->native.hc_pa, .area_pa = ufs_page->native.area_pa,
			.area_size = ufs_page->native.area_size, .ucd_offset = ufs_page->native.ucd_offset,
			.ucd_size = ufs_page->native.ucd_size, .slots = ufs_page->native.slots,
			.uefi_lo = ufs_page->native.uefi_utrlba, .uefi_hi = ufs_page->native.uefi_utrlbau,
			.take_back = &ufs_page->loader_native.take_back, .list_in = &ufs_page->kernel_native.list_in,
			.switched_in = (uint32_t *)&ufs_page->kernel_native.switched_in,
			.switched_out = (uint32_t *)&ufs_page->kernel_native.switched_out,
			.cnr_at_switch = &ufs_page->kernel_native.cnr_at_switch,
		};
		uint32_t mode = check, compare = 0;

		PE_parse_boot_argn("ufs_native_check", &compare, sizeof(compare));
		if (mode != 2) {
			ufs_prime_slot0();
		}
		if (!ufshc_probe(&offer, mode == 2)) {
			if (mode != 2) {
				printf("ufs: this kernel's own UFS driver is not used: through the loader\n");
			}
		} else if (mode == 3) {
			printf("ufs: native: dry run: this kernel's list in and out, no command\n");
			if (ufs_native_in(false) == 0) {
				IOSleep(1000);
				ufs_native_out("dry run");
				IOSleep(500);
				ufs_native_in(false);
				printf("ufs: native: dry run: the list stays in for the end of the run\n");
			}
		} else if (ufs_dsu_find(ufs_read_mailbox) && ufs_native_map(true) &&
		    (ufs_dsu_part == BLOCK_MAX_PARTS || ufs_dsu_ext != NULL || ufs_dsu_find(NULL)) &&
		    ufs_dsu_map()) {
			ufs_native_mapped = true;
			if (compare != 0) {
				/* right here, in bsd_init's thread, and then back to the loader */
				ufs_native_check();
				hakios_ufs_report("after the check");
				loader_return();
			}
			ufs_native_on = true;
			compare = 0;
			if (PE_parse_boot_argn("ufs_native_bench", &compare, sizeof(compare)) && compare != 0) {
				ufs_native_bench();
				hakios_ufs_report("after the bench");
				loader_return();
			}
			printf("ufs: the partitions (LUN 0-%u) are read by this kernel's own UFS driver, its list in the "
			    "controller (kern.hakios.ufs_native=0: through the loader)\n", ufs_native_luns - 1);
		} else {
			if (ufshc_list_in()) {
				ufs_native_out("DSU or units could not be mapped");
			}
			printf("ufs: this kernel's own UFS driver is not used: through the loader\n");
		}
	}

	ufs_nw_setup();
	if (scratch_defer_ro) {
		ufs_ro_latched = true;
		ufshc_latch_ro();
	}
	if (dsu_var_defer_ro && !ufs_var_dsu_on) {
		ufs_ro_latched = true;
		ufshc_latch_ro();
	}

	/*
	 * The data volume, with ufs_write=1: /dev/ufs_darwin_var and /dev/rufs_darwin_var, darwin from UFS_VAR_FIRST
	 * on. Native UFS writes require explicit ufs_nwr=1 (and NOT ufs_ro=1) with sealed multi-extent windows;
	 * otherwise writes go through the loader mailbox.
	 */
	if (ufs_write_part >= 0 && !ufs_ro_latched) {
		uint32_t native = 1;

		(void)devfs_make_node(makedev(ufs_bmajor, UFS_VAR_MINOR), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "ufs_darwin_var");
		(void)devfs_make_node(makedev(ufs_cmajor, UFS_VAR_MINOR), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rufs_darwin_var");
		PE_parse_boot_argn("ufs_var_native", &native, sizeof(native));
		if (native != 0 && ufs_nwr_on && ufs_native_on && ufs_lun[ufs_write_part] == 0 &&
		    ufs_lun_offset[ufs_write_part] % 4096 == 0) {
			uint64_t first = ufs_lun_offset[ufs_write_part] / 4096;

			ufs_var_lun = ufs_lun[ufs_write_part];
			ufs_var_lba = first + UFS_VAR_FIRST;
			ufs_var_native = ufshc_can_write();
		}
		printf("ufs: /dev/ufs_darwin_var: the data volume, darwin's blocks %llu..%llu (%llu MB), written %s\n",
		    UFS_VAR_FIRST, (uint64_t)ufs_page->part[ufs_write_part].blocks - 1, ufs_var_bytes() >> 20,
		    ufs_var_native ? "by this kernel's own driver, into the sealed window only" : "through the loader");
	}

	if (PE_parse_boot_argn("ufs_bench", &check, sizeof(check)) && check != 0) {
		/* right here, in bsd_init's thread, and then back to the loader: nothing else is wanted */
		ufs_bench(NULL, THREAD_AWAKENED);
		loader_return();
	}
	check = 0;
	if (PE_parse_boot_argn("ufs_check", &check, sizeof(check)) && check == 2) {
		/* right here, whichever way the partitions are read (ufs_native=), and back to the loader */
		ufs_check((void *)1, THREAD_AWAKENED);
		hakios_ufs_report("after the check");
		loader_return();
	}
	if (check == 1) {
		thread_t thread;

		if (kernel_thread_start(ufs_check, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		}
	}
}

/*
 * The run is ending (loader_return, before the other processors are stopped): nothing more is asked
 * of the loader, and a request it has not answered yet is waited for (2 s at most), so that the loader
 * is never in the middle of a read of the storage while this kernel takes the processors and the
 * interrupt controller away -- which, with the system volume read from the storage (DSU=2), it was.
 */
void
hakios_ufs_close(void)
{
	uint64_t deadline;

	if (ufs_page == NULL) {
		return;
	}
	ufs_closing = true;
	ufs_barrier();
	clock_interval_to_deadline(2, NSEC_PER_SEC, &deadline);
	/* (and one that is being raised: it sees ufs_closing and is not, or is raised and answered -- ufs_request) */
	while ((ufs_asking || ufs_page->answer.answered != ufs_page->ask.request) && mach_absolute_time() < deadline) {
		__builtin_arm_yield();
	}
}
