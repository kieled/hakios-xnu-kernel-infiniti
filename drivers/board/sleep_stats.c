/*
 * Read-only SoC sleep statistics and idle wakeup profiler for SM8850 (OnePlus 15 / infiniti).
 * Ported from lopro104/hakios_kernel_google_sunfish (drivers/board/sleep_stats.c) with all
 * SM7150-specific GCC/DISPCC/VIDEOCC/CAMCC/GPUCC/RSC/PDC MMIO scans strictly omitted.
 *
 * Nothing here writes to the chip, and nothing runs in the background:
 *   sysctl kern.hakios.sleep_stats   AOP rpmh-stats-v4 (0x0c3f0000, verified in OnePlus 15
 *                                    dumps/phone.dts) + SMEM subsystem sleep records 605..610
 *   sysctl kern.hakios.wakewho       Per-CPU timer wakeup profiler (boot-arg wakewho=1)
 *
 * Records:
 *   - aosd, cxsd, ddr: AOP message RAM at 0x0c3f0000 (reg = <0x0 0x0c3f0000 0x0 0x400>), offset
 *     word at 0x0c3f0004; 32 bytes each: 4-char name, count, last entered, last left, total time
 *     in 19.2 MHz ticks (Linux drivers/soc/qcom/qcom_stats.c).
 *   - mpss, adsp, cdsp, slpi, gpu, display: SMEM items 605..610 (hosts 1, 2, 5, 3, 0, 0).
 */
#include <kern/kalloc.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "mmio.h"
#include "smem.h"

#define AOP_STATS_BASE          0x0c3f0000u     /* OnePlus 15 dumps/phone.dts: rpmh-stats-v4@c3f0000 */
#define AOP_STATS_OFFSET_OFF    0x0004u         /* 0x0c3f0004: offset word to aosd/cxsd/ddr records */
#define AOP_STATS_SIZE          0x1000u
#define RECORD_SIZE             32u
#define TICKS_PER_MS            19200u

static bool
is_sm8850_stats_capable(void)
{
	const struct hakios_board *board = hakios_board();

	if (board == NULL || board->soc == NULL) {
		return false;
	}
	return strcmp(board->soc, "sm8850") == 0 || strcmp(board->soc, "kaanapali") == 0;
}

static size_t
record_print(char *out, size_t size, const char *name, const uint32_t w[8])
{
	const uint64_t entered = (uint64_t)w[3] << 32 | w[2];
	const uint64_t left = (uint64_t)w[5] << 32 | w[4];
	const uint64_t now = __builtin_arm_rsr64("CNTVCT_EL0");
	uint64_t slept = (uint64_t)w[7] << 32 | w[6];
	const bool asleep = entered > left && entered <= now;

	slept += asleep ? now - entered : 0;
	return (size_t)scnprintf(out, size, "%s: %u times, %llu ms%s\n",
	    name, w[1], slept / TICKS_PER_MS, asleep ? ", asleep now" : "");
}

static int
sysctl_sleep_stats SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2, oidp)
	static const struct { const char *name; uint16_t host; uint16_t item; } masters[] = {
		{ "mpss", 1, 605 }, { "adsp", 2, 606 }, { "cdsp", 5, 607 },
		{ "slpi", 3, 608 }, { "gpu", 0, 609 }, { "display", 0, 610 },
	};
	static vm_offset_t aop_page;
	static struct hakios_smem smem;
	const struct hakios_board *board = hakios_board();
	char text[1024];
	size_t at;
	uint32_t offset, rec_off = 0, w[8];
	bool aop_ok = false;

	if (!is_sm8850_stats_capable()) {
		return ENOTSUP;
	}
	if (aop_page == 0) {
		aop_page = ml_io_map(AOP_STATS_BASE, AOP_STATS_SIZE);
	}
	at = (size_t)scnprintf(text, sizeof(text), "since the start: %llu ms\n",
	    __builtin_arm_rsr64("CNTVCT_EL0") / TICKS_PER_MS);
	if (aop_page != 0) {
		offset = rd(aop_page + AOP_STATS_OFFSET_OFF);
		/*
		 * Accept either AOP message-RAM relative offset in the 0x0c3f0000 page
		 * (0xf0000..0xf0fa0) or page-local offset within rpmh-stats-v4 (0x0008..0x03a0).
		 * Never dereference outside the mapped 0x0c3f0000 page.
		 */
		if (offset >= 0xf0000u && offset <= 0xf1000u - 3u * RECORD_SIZE && (offset & 3u) == 0) {
			rec_off = offset & 0xfffu;
			aop_ok = true;
		} else if (offset >= 8u && offset <= 0x400u - 3u * RECORD_SIZE && (offset & 3u) == 0) {
			rec_off = offset;
			aop_ok = true;
		}
		if (aop_ok) {
			for (uint32_t i = 0; i < 3; i++) {
				char name[5] = "";

				for (uint32_t k = 0; k < 8; k++) {
					w[k] = rd(aop_page + rec_off + i * RECORD_SIZE + k * 4u);
				}
				for (uint32_t c = 0; c < 4; c++) {
					const char letter = (char)(w[0] >> (8u * c));

					name[c] = letter >= '!' && letter <= '~' ? letter : (letter == 0 ? 0 : '?');
				}
				at += record_print(text + at, sizeof(text) - at, name[0] ? name : "aop", w);
			}
		} else {
			at += (size_t)scnprintf(text + at, sizeof(text) - at,
			    "aop: records at offset %#x: not looked at\n", offset);
		}
	}
	if (smem.at == NULL && board->ipc.smem != 0 && board->ipc.smem_size != 0) {
		smem.at = (const volatile uint8_t *)ml_io_map_wcomb(board->ipc.smem, board->ipc.smem_size);
		smem.size = smem.at != NULL ? board->ipc.smem_size : 0;
	}
	for (unsigned i = 0; i < sizeof(masters) / sizeof(masters[0]); i++) {
		uint32_t size = 0;
		uint32_t item = smem.at == NULL ? 0 :
		    hakios_smem_item(&smem, 0, masters[i].host, masters[i].item, &size);

		if (item == 0 || size < sizeof(w) || !hakios_smem_peek(&smem, item, w, sizeof(w))) {
			at += (size_t)scnprintf(text + at, sizeof(text) - at, "%s: no record\n", masters[i].name);
			continue;
		}
		at += record_print(text + at, sizeof(text) - at, masters[i].name, w);
	}
	return SYSCTL_OUT(req, text, at + 1);
}

#if defined(GENERIC_PSCI_SMP)
extern size_t hakios_wakewho_print(char *out, size_t size);
#endif

static int
sysctl_wakewho SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2, oidp)
	const size_t size = 8192;
	char *text;
	size_t len;
	int error;

	if ((text = kalloc_data(size, Z_WAITOK | Z_ZERO)) == NULL) {
		return ENOMEM;
	}
#if defined(GENERIC_PSCI_SMP)
	len = hakios_wakewho_print(text, size);
#else
	len = (size_t)scnprintf(text, size, "wakewho unavailable (no GENERIC_PSCI_SMP)\n");
#endif
	error = SYSCTL_OUT(req, text, len < size ? len + 1 : size);
	kfree_data(text, size);
	return error;
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, sleep_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sleep_stats, "A", "read-only SM8850 AOP and SMEM subsystem sleep records");
SYSCTL_PROC(_kern_hakios, OID_AUTO, wakewho, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_wakewho, "A", "per-CPU timer wakeup profiler (boot-arg wakewho=1)");
