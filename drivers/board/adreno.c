/*
 * The GPU: an Adreno of the A660 family (642, 642L, 643), woken step by step up to a picture that
 * it fills and the panel shows. Where its blocks are is the SoC file's adreno { }, what differs
 * from one GPU to the next the board's gpu { }; nothing here is touched unless a boot-arg asks for it.
 *
 * Boot-arg gpu=1, on the phone and with the GPU's firmware in the small image: the GPU is
 * started while the system starts and kept for the window server to draw with (the service
 * HakiosGPU; "the GPU kept on" below). Should a step fail, one line says which, and the system
 * draws in software as it does without the boot-arg.
 *
 * The steps are how this was found out, and they stay for looking: how much of the GPU a kernel
 * under Qualcomm's hypervisor may reach was not known, and an access the hypervisor does not
 * like ends the run, at once or a quarter of a minute later, and often without a word. adreno=N
 * performs steps 1 to N and stops; a step says what it is about to touch before it touches it
 * and what it found after, reads come before writes, and a step that does not find what it
 * needs ends the sequence instead of going on blind.
 *
 *   1  reads   what feeds the GPU from outside: its clocks in the global clock controller, and
 *              the names RPMh knows its supplies by
 *   2  reads   the fuses that say which GPU this is
 *   3  reads   the GPU's own clock controller, as the boot loader left it
 *   4  writes  the "CX" power switch on: the half of the GPU block that is not the 3D core --
 *              the power management processor ("GMU"), the bus interface, the GPU's SMMU
 *   5  writes  the clocks of that half on, and measures with the SoC's frequency counter whether
 *              they run: the control register of one of them does not say
 *   6  reads   the first words from the GPU block itself: registers of the GMU (among them a
 *              counter that should be seen counting) and of the bus interface
 *   7  reads   the GMU's own channel to RPMh
 *   8  reads   the SMMU in front of the GPU: its ID registers, and which stream goes where
 *   9  reads   that SMMU's first translation context
 *  10  writes  two words into the GMU's memory and reads them back: the way its firmware goes
 *  11  asks    TrustZone questions that pass no memory: whether it takes calls from this kernel,
 *              and which firmware images it says it authenticates
 *  12  asks    TrustZone to check the signature of the GPU's "zap shader", the signed image
 *              without which the 3D core stays locked in secure mode: its header goes from the
 *              small image (fw/a660_zap.mdt) into memory of ours that TrustZone is pointed at
 *  13  writes  page tables for the memory the GMU's firmware asks for, and the SMMU: a
 *              translation context with those tables, and the GMU's requests sent through it
 *  14  writes  the GMU's firmware (fw/a660_gmu.bin) into its own memory and into that memory
 *  15  writes  the GMU's configuration, and lets its processor out of reset: the firmware runs
 *  16  writes  the GMU's connection to RPMh; starts its message queues ("HFI")
 *  17  talks   to the GMU: the tables it needs, and the request to power the 3D core, whose
 *              registers are then read
 *  18  writes  the 3D core's translation context, with its ring and its microcode
 *              (fw/a660_sqe.fw) in it
 *  19  asks    TrustZone to load the zap shader (and first to give up the one a kernel before
 *              this one may have left; the stop at the end of a run asks for that too)
 *  20  writes  the 3D core's registers; starts its command processor and gives it its first
 *              command
 *  21  commands the 3D core out of secure mode, and to write a word into a page of ours
 *  22  commands a picture filled with three colours, and shows it on the panel
 * When the steps are over, what they started is stopped again, in reverse, and the CX half
 * switched off: nothing of the GPU block outlives the run (its SMMU contexts point into this
 * kernel's memory), and the next one starts from what the phone's own start leaves.
 *
 * The firmware is the phone's own, from /vendor/firmware of its Android. There is no register that holds the chip ID (0x06030500,
 * "qcom,chipid" in the device tree): the fuses of step 2 are all the hardware says about
 * itself, and the GMU's version is a property of its firmware.
 *
 * More boot-args:
 *   adreno_only=K      step K alone (what steps 6 to 10 need, they check for themselves: within
 *                      one session of the loader, power and clocks stay as an earlier run left them)
 *   adreno_skip=MASK   leave out the steps whose bits are set (bit 2 = step 2)
 *   adreno_pause=MS    how long the newest step waits after announcing a group of accesses
 *                      (default 2200). The loader, watching from another core (bootcpu=N), writes
 *                      the end of our log to storage every two seconds, and after a silent reset
 *                      that note is all there is.
 *   adreno_fine=1      the newest step waits like that before every single access
 *   adreno_keep=1      with adreno=21: the GPU is not stopped again but kept for the system to draw
 *                      with, through the service HakiosGPU (see "the GPU kept on" below); it is
 *                      given back when the run ends (adreno_dirty=1: left as a panic leaves it)
 *   adreno_speed=N     step 17 asks the GMU for the 3D core's Nth speed: 1 315 MHz, 2 450 MHz,
 *                      3 550 MHz (the default: the most this phone's GPU is rated for)
 *   adreno_blind=1     step 20 starts the command processor with its microcode nowhere, and
 *   adreno_stream1=N   step 18 leaves the core's second stream out (0) or gives it an empty
 *                      context of its own (2): what the SMMU then records shows what the core
 *                      asks for. With 0 and the microcode in place the phone resets.
 *   adreno_watch=S     after the last step, say once a second for S seconds (default 20) that
 *                      the machine is still alive, and what was written last
 *   adreno_return=1    when all is over, go back to the loader instead of starting the system
 *   display_probe=1    before any step: read what the firmware left the display controller
 *                      doing (display_probe() below; two clocks are turned on, nothing else written)
 * The system does not go on starting until all of this is over, so that the end of the log is
 * ours; the touch screen driver's start would talk across it (leave touchscreen=1 out).
 *
 * Addresses are from the phone's own device tree ("dt:" below; the nodes qcom,kgsl-3d0@3d00000,
 * qcom,gmu@3d69000, clock-controller@3d90000, qcom,gdsc@3d9106c, kgsl-smmu@3da0000,
 * qfprom@780000), register layouts from Linux, where SC7280 is this SoC: drivers/clk/qcom/
 * {gcc,gpucc}-sc7280.c, gdsc.c, clk-rcg2.c, drivers/gpu/drm/msm/adreno/a6xx_gmu.c with
 * registers/adreno/a6xx{,_gmu}.xml, drivers/iommu/arm/arm-smmu/arm-smmu.h, drivers/soc/qcom/
 * cmd-db.c, drivers/firmware/qcom/qcom_scm{,-smc}.c, drivers/soc/qcom/mdt_loader.c. The phone's
 * vendor kernel agrees on every offset used here, and is the only source for the frequency counter.
 */
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/stat.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>  /* xnu-12377: the KMA flags and kmem_alloc moved to the internal header */

#include "kernel.h"
#include "scm.h"
#include "smmu.h"
#include "cache.h"
#include "adreno_profile.h"
#include "gen8_regs.h"

#include "board.h"
#include "log.h"
#include "time.h"

static const struct adreno_board_profile *gpu_profile;

static inline bool
is_gen8(void)
{
	return gpu_profile != NULL && gpu_profile->is_gen8;
}

static uint32_t last_step, skip_steps, pause_ms = 2200, fine, watch_seconds = 20;
static uint32_t step;                   /* the one being performed */
static uint32_t speed_bin;              /* which of the GPUs of this kind the fuses say this is (step 2) */
static uint32_t newest_step;            /* the highest one asked for: the one that has not been seen to work */
static char last_write[96] = "nothing written";
static bool quiet;                      /* repeating accesses that have been announced and seen to work: say nothing */

/*
 * The kernel's log reaches the loader when a run is over, and a run that ends in a reset
 * without a word leaves none. The loader also reads a log of the kernel's from another core
 * while it runs (loader_return.c; bench keeps it with BENCH_FOLLOW): every line said here goes there
 * as well, before the next register is touched.
 */

HAKIOS_DEFINE_SAY(true)
#define printf say

/* ---- register access ------------------------------------------------------------------------------- */

/* One access is one plain load or store of a general register: board/mmio.h says why. */
#define HAKIOS_MMIO_EXACT
#include "mmio.h"

#if defined(HAKIOS_MMIO_TEST)
/* (a test's model of the registers answers by words: a byte is taken out of the word it lies in) */
static uint32_t
rd8(vm_offset_t address)
{
	return hakios_test_rd(address & ~(vm_offset_t)3) >> 8 * (address & 3) & 0xff;
}
#else
static uint32_t __attribute__((noinline))
rd8(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldrb %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}
#endif

/* A stretch of registers; mapped when a step first needs it. */
struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static void
need(struct block *b)
{
	if (b->base == 0) {
		printf("adreno: %s is at %#x\n", b->name, b->phys);
		b->base = ml_io_map(b->phys, b->size);
	}
}

/* Time for the loader to note what has just been said, where it is not yet known to be harmless. */
static void
hold(bool single_access)
{
	if (step == newest_step && pause_ms && (!single_access || fine)) {
		sleep_ms(pause_ms);
	}
}

/* What a step is about to do, in a line. */
static void
announce(const char *what)
{
	printf("adreno: step %u: %s\n", step, what);
	hold(false);
}

/*
 * A register whose block has no clock does not answer: the load waits for ever and its core with it (on this SoC a
 * read of a display pipe the firmware left idle, its clock gated by the hardware itself: 202436-run.log, 204350-run.log),
 * while the other cores go on. So every read and write of get() and put() is watched from another core: one that has
 * not come back after WATCH_MS is said in the log ("THE BUS HUNG"), where the host's run sees it and has the loader --
 * which still answers from its own core -- restart the phone at once, not minutes later by the watchdog.
 */
#define WATCH_MS        300
static volatile uint64_t watch_since;          /* mach_absolute_time() an access began, 0: none under way */
static volatile uint32_t watch_phys;
static const char *volatile watch_name;
static thread_call_t watch_call;

static void
watch_again(void)
{
	uint64_t interval;

	nanoseconds_to_absolutetime((uint64_t)WATCH_MS / 2 * NSEC_PER_MSEC, &interval);
	thread_call_enter_delayed(watch_call, mach_absolute_time() + interval);
}

static void
watch_tick(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	static uint32_t told_phys;
	const uint64_t since = watch_since, now = mach_absolute_time();
	uint64_t ns = 0;

	if (since != 0 && now > since) {
		absolutetime_to_nanoseconds(now - since, &ns);
		if (ns >= (uint64_t)WATCH_MS * NSEC_PER_MSEC && told_phys != watch_phys) {
			told_phys = watch_phys;
			printf("adreno: THE BUS HUNG: the access to %s at %#x has not come back in %llu ms (its block's clock is off?)\n",
			    watch_name != NULL ? watch_name : "?", watch_phys, ns / NSEC_PER_MSEC);
		}
	}
	watch_again();
}

/* an access to PHYS about to begin (NAME saying what), or (PHYS 0) the last one back; for the display driver too
 * (hakios_mmio_watch) */
static void watch(const char *name, uint32_t phys);
void hakios_mmio_watch(const char *name, uint32_t phys);
void
hakios_mmio_watch(const char *name, uint32_t phys)
{
	watch(name, phys);
}

static void
watch(const char *name, uint32_t phys)
{
	if (watch_call == NULL) {
		watch_call = thread_call_allocate_with_options(watch_tick, NULL, THREAD_CALL_PRIORITY_KERNEL, 0);
		if (watch_call != NULL) {
			watch_again();
		}
	}
	if (phys == 0) {
		watch_since = 0;
		return;
	}
	watch_name = name;
	watch_phys = phys;
	watch_since = mach_absolute_time();
}

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	need(b);
	if (quiet) {
		watch(b->name, b->phys + offset);
		value = rd(b->base + offset);
		watch(NULL, 0);
		return value;
	}
	if (step == newest_step) {
		printf("adreno: %u: about to read %s %s at %#x\n", step, b->name, name, b->phys + offset);
		hold(true);
	}
	watch(b->name, b->phys + offset);
	value = rd(b->base + offset);
	watch(NULL, 0);
	printf("adreno: %u: %s %s (%#x) = %#x\n", step, b->name, name, b->phys + offset, value);
	return value;
}

static void
put(struct block *b, const char *name, uint32_t offset, uint32_t value)
{
	need(b);
	if (!quiet) {
		printf("adreno: %u: about to write %s %s at %#x: %#x\n", step, b->name, name, b->phys + offset, value);
		snprintf(last_write, sizeof(last_write), "step %u wrote %#x to %s %s at %#x", step, value, b->name, name,
		    b->phys + offset);
		hold(true);
	}
	watch(b->name, b->phys + offset);
	wr(b->base + offset, value);
	watch(NULL, 0);
}

/* Set bits of a register unless they are set. Returns what the register holds afterwards. */
static uint32_t
set(struct block *b, const char *name, uint32_t offset, uint32_t bits)
{
	uint32_t was = get(b, name, offset);

	if ((was & bits) == bits) {
		return was;
	}
	put(b, name, offset, was | bits);
	return get(b, name, offset);
}

/* Look at a register that has been read before until the masked bits have the value, for so many milliseconds. */
static bool
wait_for(struct block *b, uint32_t offset, uint32_t mask, uint32_t value, uint32_t ms)
{
	for (uint32_t i = 0; i < ms * 10; i++) {
		if ((rd(b->base + offset) & mask) == value) {
			return true;
		}
		sleep_us(100);
	}
	return (rd(b->base + offset) & mask) == value;
}

/* ---- Gen8 (Adreno 840v2 / SM8850) register constants and checked helpers ------------------------------ */

static struct block gmu, gbif, cx_misc, rscc, smmu, gpu;

/* SM8850 GCC & GPUCC byte offsets (gcc-kaanapali.c, gpucc-kaanapali.c) */
#define G8_GCC_GPU_CFG_AHB_CBCR         0x71004
#define G8_GCC_QMIP_GPU_AHB_CBCR        0x71008
#define G8_GCC_GPU_GEMNOC_GFX_CBCR      0x71010
#define CBCR_HWCG                       (1u << 1)

#define G8_GPUCC_PLL0_MODE              0x0000
#define G8_GPUCC_PLL0_OPMODE            0x0004
#define G8_GPUCC_PLL0_L_VAL             0x0010
#define G8_GPUCC_PLL0_ALPHA_VAL         0x0014
#define G8_GPUCC_PLL0_USER_CTL          0x0018
#define G8_GPUCC_PLL0_USER_CTL_U        0x001c
#define G8_GPUCC_PLL0_CONFIG_CTL        0x0020
#define G8_GPUCC_PLL0_CONFIG_CTL_U      0x0024
#define G8_GPUCC_PLL0_CONFIG_CTL_U1     0x0028
#define G8_GPUCC_SMMU_VOTE_CBCR         0x7000
#define G8_GPUCC_RSCC_XO_AON_CBCR       0x9004
#define G8_GPUCC_CXO_AON_CBCR           0x9008
#define G8_GPUCC_CX_GDSCR               0x9080
#define G8_GPUCC_CX_HW_CTRL             0x9094
#define G8_GPUCC_AHB_CBCR               0x90bc
#define G8_GPUCC_CX_GMU_CBCR            0x90d4
#define G8_GPUCC_CXO_CBCR               0x90e4
#define G8_GPUCC_HUB_CX_INT_CBCR        0x90e8
#define G8_GPUCC_MEMNOC_GFX_CBCR        0x90ec
#define G8_GPUCC_GMU_RCGR               0x9318
#define G8_GPUCC_RSCC_HUB_AON_CBCR      0x93e8
#define G8_GPUCC_HUB_AON_CBCR           0x93ec
#define G8_GPUCC_HUB_RCGR               0x93f0

/* SM8850 CX_MISC byte offsets relative to cx_misc (0x03d9e000, NOT 0x03d00000) */
#define G8_CX_MISC_HOST_INTR_CLR        (4u * 0x00031u)
#define G8_CX_MISC_HOST_INTR_MASK       (4u * 0x00033u)
#define G8_CX_MISC_AO_COUNTER_INIT_L    (4u * 0x00080u)
#define G8_CX_MISC_AO_COUNTER_INIT_H    (4u * 0x00081u)
#define G8_CX_MISC_SLICE_ENABLE         (4u * G8_CX_MISC_CX_MISC_SLICE_ENABLE_FINAL)

/* SM8850 RSCC byte offsets relative to rscc (0x03d50000) */
#define G8_RSCC_STATUS0_DRV0            (4u * 0x00004u)
#define G8_RSCC_ASLEEP                  (1u << 30)
#define G8_RSCC_SEQ_BUSY_DRV0           (4u * 0x00101u)
#define G8_RSCC_TCS_COUNT               10u
#define G8_RSCC_TCS_STATUS(i)           (4u * (0x0034au + (i) * 0x000a8u))

/* Gen8 GMU unified word offsets relative to GPU_BASE (0x03d00000), translated into gmu (0x03d37000) */
#define G8_GMU_ITCM_WORD                G8_GMU_CM3_ITCM_START           /* 0x1b400 */
#define G8_GMU_DTCM_WORD                (G8_GMU_CM3_ITCM_START + 0x1000u) /* 0x1c400 */
#define G8_GMU_ICACHE_CFG_W             0x1f400u
#define G8_GMU_DCACHE_CFG_W             0x1f401u
#define G8_GMU_SYS_BUS_CFG_W            0x1f40fu
#define G8_GMU_CX_BUS_CFG_W             0x1f50bu
#define G8_GMU_PWR_CLK_STATUS_W         0x1f7e8u
/*
 * Gen8 RPMH/FAL register map (verified from Mesa a6xx_gmu.xml:127-134 and ColorOS msm_kgsl.ko
 * gen8_gmu_register_config @ 0x57268-0x572a0, gen8_gmu_wait_for_active_transition @ 0x5983c):
 *   0x1f7e9 = G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE (written 0xf before CM3 release, polls 0 active / 3 IFPC)
 *   0x1f7ec = G8_GPU_GMU_CX_GMU_CX_FAL_INTF
 *   0x1f7ed = G8_GPU_GMU_CX_GMU_CX_FALNEXT_INTF
 */
#define G8_GMU_CX_FAL_INTF_W            G8_GPU_GMU_CX_GMU_CX_FAL_INTF           /* 0x1f7ec */
#define G8_GMU_CX_FALNEXT_INTF_W        G8_GPU_GMU_CX_GMU_CX_FALNEXT_INTF       /* 0x1f7ed */
#define G8_GMU_CM3_SYSRESET_W           0x1f800u
#define G8_GMU_CM3_CFG_W                0x1f801u
#define G8_GMU_CM3_FW_INIT_RESULT_W     0x1f81cu
#define G8_GMU_CM3_CFG2_W               0x1f82du
#define G8_GMU_ALWAYS_ON_COUNTER_L_W    G8_GMU_ALWAYS_ON_COUNTER_L      /* 0x1f840 */
#define G8_GMU_ALWAYS_ON_COUNTER_H_W    G8_GMU_ALWAYS_ON_COUNTER_H      /* 0x1f841 */
#define G8_GMU_HFI_CTRL_STATUS_W        0x1f980u
#define G8_GMU_HFI_VERSION_INFO_W       0x1f981u
#define G8_GMU_HFI_QTBL_INFO_W          0x1f984u
#define G8_GMU_HFI_QTBL_ADDR_W          0x1f985u
#define G8_GMU_HFI_CTRL_INIT_W          0x1f986u
#define G8_GMU_GMU2HOST_INTR_CLR_W      0x1f991u
#define G8_GMU_GMU2HOST_INTR_INFO_W     0x1f992u
#define G8_GMU_GMU2HOST_INTR_MASK_W     0x1f993u
#define G8_GMU_HOST2GMU_INTR_SET_W      0x1f994u
#define G8_GMU_GENERAL_8_W              0x1f9c8u
#define G8_GMU_GENERAL_9_W              0x1f9c9u
#define G8_GMU_GENERAL_10_W             0x1f9cau
#define G8_GMU_GENERAL_11_W             0x1f9cbu
#define G8_GMU_CX_PWR_CTR_EN_W          G8_GMU_CX_GMU_POWER_COUNTER_ENABLE      /* 0x1fc10 */
/*
 * Gen8 GMU XOCLK perfcounter selectors (Mesa a8xx_perfcntrs.xml:1709-1715, enum a8xx_gmu_xoclk_perfcounter_select):
 *   0x1fc40 = G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_0 (bytes 0..3 -> XOCLK_0..3)
 *   0x1fc41 = G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_1 (bytes 0..1 -> XOCLK_4..5)
 *   0x03    = A8XX_PERF_GMU_PWC_GPU_TOP_POWER_OFF_CYCLES (19.2 MHz XO cycles spent in IFPC -> /19200 = IFPC ms)
 *   0x04    = A8XX_PERF_GMU_PWC_GPU_TOP_POWER_ON_SWITCHING_CYCLES (GX power-on transition cycles)
 */
#define G8_GMU_XOCLK_POWER_OFF_CYCLES           0x03u
#define G8_GMU_XOCLK_POWER_ON_SWITCHING_CYCLES  0x04u
#define G8_GMU_AO_HOST_INTR_CLR_W       0x23b04u
#define G8_GMU_AO_HOST_INTR_STATUS_W    0x23b05u
#define G8_GMU_AO_HOST_INTR_MASK_W      0x23b06u
#define G8_GMU_RSCC_CONTROL_REQ_W       0x23b07u
#define G8_GMU_RSCC_CONTROL_ACK_W       0x23b08u
#define G8_GMU_AO_CGC_MODE_W            0x23b09u
#define G8_GMU_AO_CGC_DELAY_W           0x23b0au
#define G8_GMU_AO_CGC_HYST_W            0x23b0bu
#define G8_GMU_AO_CX_BUSY_STATUS_W      0x23b0cu
#define G8_GMU_AO_CX_BUSY_MASK_W        0x23b0eu
#define G8_GMU_AO_AHB_FENCE_CTRL_W      0x23b10u
#define G8_GMU_AHB_FENCE_RANGE_0_W      0x23b11u
#define G8_GMU_AHB_FENCE_STATUS_W       0x23b13u
#define G8_GMU_AHB_FENCE_STATUS_CLR_W   G8_GMU_AHB_FENCE_STATUS_CLR     /* 0x23b14 */
/* msm_kgsl.ko: gen8_ringbuffer_submit (0x6954c) uses bit 0 for CP_RB_WPTR (0x807); gen8_preemption_trigger (0x68564) uses bit 1 for 0x8c0 */
#define G8_AHB_FENCE_WRITEDROPPED0      (1u << 0)
#define G8_AHB_FENCE_WRITEDROPPED1      (1u << 1)
#define G8_GMU2HOST_FAULT_MASK          ((1u << 1) | (1u << 2) | (1u << 15))
#define G8_GMU_PWR_STATE_MASK           0xfu
#define G8_GMU_PWR_STATE_ACTIVE         0u
#define G8_GMU_PWR_STATE_IFPC           3u
#define G8_GMU_PWR_STATE_MINBW          6u
#define G8_GMU_PWR_STATE_SLUMBER        0xfu

#define GEN8_APERTURE(slice, pipe)      (((uint32_t)(slice) << 16) | ((uint32_t)(pipe) << 12))
#define G8_OOB_BOOT_SLUMBER             0u
#define G8_OOB_GPU_SET                  1u
#define G8_OOB_DCVS_SET                 2u
#define G8_OOB_PERFCOUNTER_SET          3u

/*
 * Boot-arg gpu_ifpc=1 (default 0 on Gen8): enable Gen8 GMU Inter-Frame Power Collapse (IFPC)
 * via HFI_FEATURE_CTRL before HFI_CORE_FW_START (matching msm_kgsl.ko:gen8_hfi_start) and
 * release OOB_BOOT_SLUMBER after the boot self-test.
 * 0 keeps GX powered continuously while the GPU is kept.
 */
static uint32_t gpu_ifpc;
static bool gen8_boot_slumber_held;
static LCK_GRP_DECLARE(g8_keepalive_lock_group, "hakios-adreno-keepalive");
static LCK_MTX_DECLARE(g8_keepalive_lock, &g8_keepalive_lock_group);
static uint32_t g8_gx_keepalive_refs;

static uint32_t gen8_cpr_rev;
static uint32_t gen8_slice_mask = 0x7u, gen8_first_slice, gen8_gmem_bytes;
static uint32_t gen8_saved_gen9;
static uint32_t gen8_active_perf_idx = 3u, gen8_active_bw_vote = 0xffff0001u;
static bool gen8_gcc_cfg_ahb_ours, gen8_gcc_ahb_ours;
static bool gen8_smmu_unsafe;           /* set when gen8_gmu_power_off() preserved SMMU to avoid a bus hang */

/* Translate a unified GPU-relative Gen8 word offset into a byte offset inside the mapped `gmu` block. */
static bool
g8_gmu_off(uint32_t word, uint32_t *byte_off)
{
	uint64_t byte_pos, delta, rel;

	if (gmu.phys < gpu.phys || gmu.size < 4u) {
		return false;
	}
	byte_pos = (uint64_t)word * 4u;
	delta = (uint64_t)(gmu.phys - gpu.phys);
	if (byte_pos < delta) {
		return false;
	}
	rel = byte_pos - delta;
	if (rel + 4u > gmu.size) {
		return false;
	}
	*byte_off = (uint32_t)rel;
	return true;
}

static uint32_t
g8_gmu_rd(uint32_t word)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		printf("adreno: %u: g8_gmu_rd out of bounds word %#x\n", step, word);
		return 0;
	}
	need(&gmu);
	return rd(gmu.base + off);
}

static void
g8_gmu_wr(uint32_t word, uint32_t value)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		printf("adreno: %u: g8_gmu_wr out of bounds word %#x\n", step, word);
		return;
	}
	need(&gmu);
	wr(gmu.base + off, value);
}

static uint32_t
g8_gmu_get(const char *name, uint32_t word)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		printf("adreno: %u: g8_gmu_get out of bounds %s (%#x)\n", step, name, word);
		return 0;
	}
	return get(&gmu, name, off);
}

static void
g8_gmu_put(const char *name, uint32_t word, uint32_t value)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		printf("adreno: %u: g8_gmu_put out of bounds %s (%#x)\n", step, name, word);
		return;
	}
	put(&gmu, name, off, value);
}

static bool
g8_gmu_wait(uint32_t word, uint32_t mask, uint32_t value, uint32_t ms)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		return false;
	}
	need(&gmu);
	return wait_for(&gmu, off, mask, value, ms);
}

static inline uint32_t
g8_oob_set_bit(unsigned type)
{
	return type <= 5u ? (1u << (30u - 2u * type)) : 0u;
}

static inline uint32_t
g8_oob_clr_bit(unsigned type)
{
	return type <= 5u ? (1u << (31u - 2u * type)) : 0u;
}

static inline uint32_t
g8_oob_ack_bit(unsigned type)
{
	return type <= 5u ? (1u << (31u - type)) : 0u;
}

static bool
g8_oob_set(unsigned type)
{
	uint32_t set_bit = g8_oob_set_bit(type), ack_bit = g8_oob_ack_bit(type), granted = 0;

	if (set_bit == 0 || ack_bit == 0) {
		return false;
	}
	g8_gmu_put("host2gmu_intr_set (oob)", G8_GMU_HOST2GMU_INTR_SET_W, set_bit);
	for (int i = 0; i < 5000 && !(granted & ack_bit); i++) {
		sleep_us(100);
		granted = g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W);
	}
	g8_gmu_put("gmu2host_intr_clr (oob)", G8_GMU_GMU2HOST_INTR_CLR_W, ack_bit);
	return (granted & ack_bit) != 0;
}

static void
g8_oob_clear(unsigned type)
{
	uint32_t clr_bit = g8_oob_clr_bit(type);

	if (clr_bit != 0) {
		g8_gmu_put("host2gmu_intr_set (oob clr)", G8_GMU_HOST2GMU_INTR_SET_W, clr_bit);
	}
}

static bool
g8_gx_is_on(void)
{
	return (g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W) & 3u) == 0;
}

/*
 * Matches msm_kgsl.ko:gen8_gmu_wait_for_active_transition (0x59824-0x598c8):
 * poll (RPMH_POWER_STATE & 0xf) == GPU_HW_ACTIVE (0) for up to 100 ms.
 */
static bool
g8_wait_for_active_transition(void)
{
	return g8_gmu_wait(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE, G8_GMU_PWR_STATE_MASK,
	    G8_GMU_PWR_STATE_ACTIVE, 100);
}

static inline bool
g8_pwr_state_healthy_ifpc(uint32_t pwr_state)
{
	/*
	 * msm_kgsl.ko:gen8_gmu_wait_for_lowest_idle (0x56c08-0x56c20) and .rodata+0x2e220:
	 * 0=ACTIVE, 1/2=ACTIVE<->IFPC transition, 3=IFPC, 4/5=IFPC<->MINBW transition, 6=MINBW;
	 * 0xf=SLUMBER (init/shutdown only, never valid while GPU is kept).
	 */
	return (pwr_state & ~G8_GMU_PWR_STATE_MASK) == 0 && pwr_state <= G8_GMU_PWR_STATE_MINBW;
}

static void
g8_aperture(uint32_t slice, uint32_t pipe)
{
	need(&gpu);
	wr(gpu.base + 4u * G8_CP_APERTURE_CNTL_HOST, GEN8_APERTURE(slice, pipe));
	hakios_barrier();
}

static void
g8_aperture_default(void)
{
	g8_aperture(gen8_first_slice, 0);
}

static bool
g8_gx_keepalive_acquire(void)
{
	bool ok = true;

	if (!is_gen8() || gpu_ifpc == 0) {
		return true;
	}
	lck_mtx_lock(&g8_keepalive_lock);
	if (g8_gx_keepalive_refs++ == 0) {
		g8_gmu_wr(G8_GMU_GMU_PWR_COL_KEEPALIVE, 1u);
		hakios_barrier();
	}
	if (g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W) != 0 || !g8_gx_is_on()) {
		ok = false;
		for (int i = 0; i < 200; i++) {
			spin_us(10);
			if (g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W) == 0 && g8_gx_is_on()) {
				ok = true;
				break;
			}
		}
	}
	if (!ok && --g8_gx_keepalive_refs == 0) {
		g8_gmu_wr(G8_GMU_GMU_PWR_COL_KEEPALIVE, 0u);
		hakios_barrier();
	}
	lck_mtx_unlock(&g8_keepalive_lock);
	return ok;
}

static void
g8_gx_keepalive_release(void)
{
	if (!is_gen8() || gpu_ifpc == 0) {
		return;
	}
	lck_mtx_lock(&g8_keepalive_lock);
	if (g8_gx_keepalive_refs > 0 && --g8_gx_keepalive_refs == 0) {
		g8_gmu_wr(G8_GMU_GMU_PWR_COL_KEEPALIVE, 0u);
		hakios_barrier();
	}
	lck_mtx_unlock(&g8_keepalive_lock);
}

/*
 * Matches msm_kgsl.ko:gen8_fenced_write (0x4ff94-0x50120): write the fenced GX register,
 * dsb sy, and poll GMU_AHB_FENCE_STATUS (0x23b13) with 10 us retries up to 2 ms (200 checks).
 * Host must NOT write AHB_FENCE_STATUS_CLR (0x23b14) here: the dropped write triggers GMU
 * IFPC wake and GMU firmware itself opens the AHB fence and clears AHB_FENCE_STATUS.
 */
static bool
g8_fenced_write(uint32_t gpu_word_reg, uint32_t value, uint32_t fence_mask)
{
	uint32_t status = 0;

	need(&gpu);
	wr(gpu.base + 4u * gpu_word_reg, value);
	for (int i = 0; i < 200; i++) {
		hakios_barrier();
		status = g8_gmu_rd(G8_GMU_AHB_FENCE_STATUS_W);
		if ((status & fence_mask) == 0) {
			return true;
		}
		spin_us(10);
		wr(gpu.base + 4u * gpu_word_reg, value);
	}
	printf("adreno: %u: fenced write %#x = %#x blocked (ahb_fence_status %#x, fence_ctrl %#x, pwr_state %#x, pwr_clk %#x)\n",
	    step, gpu_word_reg, value, status, g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W),
	    g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE), g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W));
	return false;
}

/* ---- step 1: the clocks from outside, and RPMh's names ------------------------------------------------ */

/*
 * dt: clock-controller@100000 (qcom,yupik-gcc). The GPU's clocks there, by the names the GPU's
 * nodes give them: gcc_gpu_memnoc_gfx and gcc_gpu_snoc_dvm_gfx (its two bus connections),
 * "axi_clk" = gcc_ddrss_gpu_axi (memory), gcc_gpu_cfg_ahb (the registers of its clock controller);
 * and the two taps of the 600 MHz PLL that its clock controller takes as inputs. None of them is
 * among that node's protected-clocks, the ones the hypervisor keeps to itself. Offsets:
 * gcc-sc7280.c. The touch screen driver uses this controller too.
 */
static struct block gcc = { "gcc", 0, 0x80000 };                        /* soc: clocks { } gcc */
#define GCC_PLL_VOTE            0x52000         /* bit 15: gcc_gpu_gpll0_clk_src (600 MHz), bit 16: ..._div_clk_src (300 MHz) */
#define GCC_PLL_VOTE_GPU_MAIN   (1u << 15)
#define GCC_PLL_VOTE_GPU_DIV    (1u << 16)
#define GCC_GPU_CFG_AHB_CBCR    0x71004
#define GCC_GPU_MEMNOC_GFX_CBCR 0x7100c
#define GCC_GPU_SNOC_DVM_GFX_CBCR 0x71018
#define GCC_DDRSS_GPU_AXI_CBCR  0x71154
#define CBCR_ENABLE             (1u << 0)       /* a clock's control register: on */
#define CBCR_OFF                (1u << 31)      /* ... and whether it is in fact off */

/* dt: the reserved memory "qcom,cmd-db": the boot loader's list of what RPMh can switch (cmd-db.c);
 * where it is and how long, the SoC file's rpmh { } */
#define CMD_DB_PHYS             (hakios_board()->rpmh.cmd_db)
#define CMD_DB_SIZE             (hakios_board()->rpmh.cmd_db_size)

#include "cmd_db.h"

#define ARC_LEVELS_MAX          32

static const struct cmd_db_header *cmd_db;

/*
 * Where RPMh has a resource (0: nowhere) and, for a supply rail, the levels it knows: the GMU's
 * firmware is told the levels by their position in this list.
 */
static uint32_t
rpmh_resource(const char *name, uint16_t *levels, unsigned *level_count)
{
	if (cmd_db == NULL) {
		cmd_db = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);       /* memory, not registers */
	}
	return hakios_cmd_db_levels(cmd_db, CMD_DB_SIZE, name, levels, ARC_LEVELS_MAX, level_count);
}

static bool
rpmh_bcm(const char *name, uint32_t *address, uint32_t *unit, uint16_t *width, uint8_t *vcd)
{
	const struct cmd_db_entry *entry;
	const uint8_t *aux;
	unsigned slave = 0, len = 0;

	if (cmd_db == NULL) {
		cmd_db = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	}
	entry = hakios_cmd_db_find(cmd_db, CMD_DB_SIZE, name, CMD_DB_BCM, &slave);
	if (entry == NULL) {
		entry = hakios_cmd_db_find(cmd_db, CMD_DB_SIZE, name, CMD_DB_ANY, &slave);
	}
	if (entry == NULL || entry->address == 0) {
		return false;
	}
	aux = hakios_cmd_db_data(cmd_db, CMD_DB_SIZE, slave, entry, &len);
	if (aux == NULL || len < 7u) {
		return false;
	}
	*address = entry->address;
	*unit = (uint32_t)aux[0] | ((uint32_t)aux[1] << 8) | ((uint32_t)aux[2] << 16) | ((uint32_t)aux[3] << 24);
	*width = (uint16_t)((uint16_t)aux[4] | ((uint16_t)aux[5] << 8));
	*vcd = aux[6];
	return true;
}

static void
show_rpmh_resource(const char *name)
{
	uint16_t level[ARC_LEVELS_MAX];
	unsigned count = 0;
	uint32_t address = rpmh_resource(name, level, &count);
	char levels[256];
	int at = 0;

	if (address == 0) {
		printf("adreno: %u: RPMh has no \"%s\"\n", step, name);
		return;
	}
	levels[0] = 0;
	for (unsigned l = 0; l < count && at < (int)sizeof(levels) - 8; l++) {
		at += snprintf(levels + at, sizeof(levels) - (size_t)at, " %u", level[l]);
	}
	printf("adreno: %u: RPMh has \"%s\" at %#x; levels:%s\n", step, name, address, levels);
}

static bool
step_outside(void)
{
	announce("read the GPU's clocks in the global clock controller (registers the touch screen driver uses too)");
	get(&gcc, "pll votes", GCC_PLL_VOTE);
	if (is_gen8()) {
		get(&gcc, "gpu_cfg_ahb", G8_GCC_GPU_CFG_AHB_CBCR);
		get(&gcc, "qmip_gpu_ahb", G8_GCC_QMIP_GPU_AHB_CBCR);
		get(&gcc, "gpu_gemnoc_gfx", G8_GCC_GPU_GEMNOC_GFX_CBCR);
		announce("look up the Gen8 GPU's supply rails and BCMs in the command database");
		show_rpmh_resource("gfx.lvl");
		show_rpmh_resource("gmxc.lvl");
		show_rpmh_resource("cx.lvl");
		show_rpmh_resource("mx.lvl");
		show_rpmh_resource("SH0");
		show_rpmh_resource("MC0");
		show_rpmh_resource("ACV");
		show_rpmh_resource("CN0");
		return true;
	}
	get(&gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR);
	get(&gcc, "gpu_memnoc_gfx", GCC_GPU_MEMNOC_GFX_CBCR);
	get(&gcc, "gpu_snoc_dvm_gfx", GCC_GPU_SNOC_DVM_GFX_CBCR);
	get(&gcc, "ddrss_gpu_axi", GCC_DDRSS_GPU_AXI_CBCR);

	announce("look up the GPU's supply rails in the boot loader's list of RPMh resources (the command database)");
	show_rpmh_resource("gfx.lvl");          /* the 3D core's own rail (dt: VDD_GFX_LEVEL, PM8350C S7) */
	show_rpmh_resource("cx.lvl");           /* the rail of the CX half, shared with most of the SoC */
	show_rpmh_resource("mx.lvl");           /* memories */
	return true;
}

/* ---- step 2: the fuses ------------------------------------------------------------------------------- */

/*
 * dt: qfprom@780000 with gpu_speed_bin@1e9 (two bytes, 8 bits from bit 5) and gpu_gaming_bin@1f5
 * (bit 5). Linux has the same cell 0x4000 further on, in the error-corrected copy of the fuses
 * (sc7280.dtsi: efuse@784000), and that is the copy it reads under this hypervisor on sibling
 * boards; so that one first.
 */
static struct block qfprom = { "qfprom", 0, 0x7000 };                   /* soc: adreno { } qfprom */
#define QFPROM_CORRECTED        0x4000
#define QFPROM_GPU_SPEED_BIN    (gpu_profile ? gpu_profile->speed_fuse : 0x1e9)
#define QFPROM_GPU_GAMING_BIN   (gpu_profile ? gpu_profile->gaming_fuse : 0x1f5)

static uint32_t
get8(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	need(b);
	if (step == newest_step) {
		printf("adreno: %u: about to read %s %s at %#x (a byte)\n", step, b->name, name, b->phys + offset);
		hold(true);
	}
	value = rd8(b->base + offset);
	printf("adreno: %u: %s %s (%#x) = %#x\n", step, b->name, name, b->phys + offset, value);
	return value;
}

/* SM8850 qcom,canoe-qfprom (nvmem_qfprom.ko: qfprom_reg_read) requires 32-bit aligned readl(); ldrb faults into 900E. */
static bool
g8_qfprom_u16(const char *name, uint32_t offset, uint32_t *out)
{
	uint32_t aligned = offset & ~3u;
	uint32_t shift = (offset & 3u) * 8u;
	uint32_t span = (offset & 3u) == 3u ? 8u : 4u;
	uint32_t lo;

	if (aligned > qfprom.size || qfprom.size - aligned < span) {
		printf("adreno: %u: qfprom %s offset %#x out of range (%#x)\n", step, name, offset, qfprom.size);
		return false;
	}
	lo = get(&qfprom, name, aligned);
	if ((offset & 3u) == 3u) {
		uint32_t hi = get(&qfprom, name, aligned + 4u);

		*out = ((lo >> 24) & 0xffu) | ((hi & 0xffu) << 8);
		return true;
	}
	*out = (lo >> shift) & 0xffffu;
	return true;
}

static bool
step_fuses(void)
{
	uint32_t bin, gaming;

	if (is_gen8()) {
		announce("read the Gen8 GPU's QFPROM speed bin and CPR revision fuses (32-bit aligned)");
		if (!g8_qfprom_u16("speed bin", QFPROM_GPU_SPEED_BIN, &bin)) {
			return false;
		}
		speed_bin = (bin >> 3) & 0x1ffu;
		if (gpu_profile->cpr_fuse != 0) {
			uint32_t cpr = 0;

			if (!g8_qfprom_u16("cpr_rev", gpu_profile->cpr_fuse, &cpr)) {
				return false;
			}
			gen8_cpr_rev = (cpr >> 6) & 0xfu;
		} else {
			gen8_cpr_rev = 0;
		}
		printf("adreno: %u: Gen8 speed bin %#x (%u): %s; cpr_rev %u\n", step, speed_bin, speed_bin,
		    gpu_profile->model, gen8_cpr_rev);
		return true;
	}

	announce("read the GPU's fuses in the error-corrected copy (0x784000), which Linux reads");
	bin = get8(&qfprom, "speed bin, low", QFPROM_CORRECTED + QFPROM_GPU_SPEED_BIN);
	bin |= get8(&qfprom, "speed bin, high", QFPROM_CORRECTED + QFPROM_GPU_SPEED_BIN + 1) << 8;
	bin = bin >> 5 & 0xff;
	speed_bin = bin;
	gaming = get8(&qfprom, "gaming bin", QFPROM_CORRECTED + QFPROM_GPU_GAMING_BIN) >> 5 & 1;
	/* dt: qcom,gpu-models: some speed bins are sold under another name (gpu { } alt-model, alt-bins: on the first phone 0xac and 0xbe as the 643) */
	printf("adreno: %u: speed bin %u: %s; gaming bin %u\n", step, bin,
	    gpu_profile == NULL ? "unknown" :
	    gpu_profile->alt_model != NULL && (bin == gpu_profile->alt_bins[0] || bin == gpu_profile->alt_bins[1]) ?
	    gpu_profile->alt_model : gpu_profile->model,
	    gaming);

	announce("read the same fuses where the phone's device tree has them (0x780000)");
	bin = get8(&qfprom, "raw speed bin, low", QFPROM_GPU_SPEED_BIN);
	bin |= get8(&qfprom, "raw speed bin, high", QFPROM_GPU_SPEED_BIN + 1) << 8;
	printf("adreno: %u: raw speed bin %u\n", step, bin >> 5 & 0xff);
	return true;
}

/* ---- step 3: the GPU's clock controller ----------------------------------------------------------------- */

/*
 * dt: clock-controller@3d90000 (qcom,yupik-gpucc), 0x9000 long; offsets: gpucc-sc7280.c. Its
 * registers answer only while gcc_gpu_cfg_ahb runs, which Linux turns on for good when it
 * starts (gcc-sc7280.c, the end of the probe function).
 */
static struct block gpucc = { "gpucc", 0, 0x9000 };                     /* soc: adreno { } gpucc */
#define GPUCC_PLL0_MODE         0x0000          /* the 3D core's PLL: bit 31 locked, bit 0 output on; +4: times 19.2 MHz */
#define GPUCC_PLL1_MODE         0x0100          /* a 500 MHz PLL, an alternative source for the GMU's clock */
#define GPUCC_CXO_AON_CBCR      0x1004
#define GPUCC_GX_SW_RESET       0x1008          /* dt: gpu_gx_sw_reset */
#define GPUCC_GX_GDSCR          0x100c          /* dt: gpu_gx_gdsc, the 3D core's power switch: the GMU's to operate */
#define GPUCC_GX_GMU_CBCR       0x1064
#define GPUCC_CX_GDSCR          0x106c          /* dt: gpu_cx_gdsc */
#define GPUCC_AHB_CBCR          0x1078          /* gpu_cc_ahb_clk: the register bus inside the GPU block */
#define GPUCC_CX_GMU_CBCR       0x1098          /* gpu_cc_cx_gmu_clk: the GMU */
#define GPUCC_CXO_CBCR          0x109c          /* gpu_cc_cxo_clk: the crystal, for the GMU's timers */
#define GPUCC_GMU_RCGR          0x1120          /* gpu_cc_gmu_clk_src: +0 command, +4 source and divider */
#define GPUCC_CB_CBCR           0x1170          /* gpu_cc_cb_clk: Linux keeps it on always */
#define GPUCC_HUB_AON_CBCR      0x1178          /* gpu_cc_hub_aon_clk */
#define GPUCC_HUB_RCGR          0x117c          /* gpu_cc_hub_clk_src */
#define GPUCC_HUB_CX_INT_CBCR   0x1204          /* gpu_cc_hub_cx_int_clk */
#define GPUCC_CX_HW_CTRL        0x1540          /* dt: gpu_cx_hw_ctrl: bit 31 is where the vendor's driver sees CX come on */
#define GPUCC_GX_DOMAIN_MISC    0x158c          /* dt: gpu_gx_domain_addr */
#define GPUCC_SMMU_VOTE_CBCR    0x5000          /* gpu_cc_hlos1_vote_gpu_smmu_clk: our vote for the SMMU's clock */

#define GDSC_SW_COLLAPSE        (1u << 0)       /* a power switch's control register (gdsc.c): off, by software */
#define GDSC_HW_CONTROL         (1u << 1)       /* something else than software operates it */
#define GDSC_POWER_ON           (1u << 31)

static bool
g8_gcc_cbcr_enable(const char *name, uint32_t cbcr, bool *ours)
{
	uint32_t v;

	need(&gcc);
	*ours = *ours || !(rd(gcc.base + cbcr) & CBCR_ENABLE);
	v = set(&gcc, name, cbcr, CBCR_ENABLE);
	if ((v & CBCR_OFF) && !(v & CBCR_HWCG) && !wait_for(&gcc, cbcr, CBCR_OFF, 0, 10)) {
		printf("adreno: %u: %s stays off (%#x): SM8850 gpucc would not answer\n", step, name, rd(gcc.base + cbcr));
		return false;
	}
	if (v & CBCR_HWCG) {
		sleep_us(10);
		if (!(rd(gcc.base + cbcr) & CBCR_ENABLE)) {
			return false;
		}
	}
	return true;
}

static bool
step_gpucc(void)
{
	if (is_gen8()) {
		announce("enable gcc_gpu_cfg_ahb_clk (0x71004) and gcc_qmip_gpu_ahb_clk (0x71008) so SM8850 gpucc answers");
		if (!g8_gcc_cbcr_enable("gpu_cfg_ahb", G8_GCC_GPU_CFG_AHB_CBCR, &gen8_gcc_cfg_ahb_ours) ||
		    !g8_gcc_cbcr_enable("qmip_gpu_ahb", G8_GCC_QMIP_GPU_AHB_CBCR, &gen8_gcc_ahb_ours)) {
			return false;
		}
		announce("read the SM8850 GPU clock controller as the boot loader left it");
		get(&gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR);
		get(&gpucc, "cx_hw_ctrl", G8_GPUCC_CX_HW_CTRL);
		get(&gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE);
		get(&gpucc, "pll0 opmode", G8_GPUCC_PLL0_OPMODE);
		get(&gpucc, "pll0 l_val", G8_GPUCC_PLL0_L_VAL);
		get(&gpucc, "gmu_clk_src cmd", G8_GPUCC_GMU_RCGR);
		get(&gpucc, "gmu_clk_src cfg", G8_GPUCC_GMU_RCGR + 4);
		get(&gpucc, "hub_clk_src cmd", G8_GPUCC_HUB_RCGR);
		get(&gpucc, "hub_clk_src cfg", G8_GPUCC_HUB_RCGR + 4);
		get(&gpucc, "rscc_xo_aon", G8_GPUCC_RSCC_XO_AON_CBCR);
		get(&gpucc, "cxo_aon", G8_GPUCC_CXO_AON_CBCR);
		get(&gpucc, "rscc_hub_aon", G8_GPUCC_RSCC_HUB_AON_CBCR);
		get(&gpucc, "ahb", G8_GPUCC_AHB_CBCR);
		get(&gpucc, "cx_gmu", G8_GPUCC_CX_GMU_CBCR);
		get(&gpucc, "cxo", G8_GPUCC_CXO_CBCR);
		get(&gpucc, "hub_cx_int", G8_GPUCC_HUB_CX_INT_CBCR);
		get(&gpucc, "memnoc_gfx", G8_GPUCC_MEMNOC_GFX_CBCR);
		get(&gpucc, "hub_aon", G8_GPUCC_HUB_AON_CBCR);
		get(&gpucc, "smmu vote", G8_GPUCC_SMMU_VOTE_CBCR);
		return true;
	}
	announce("make sure the clock of the GPU clock controller's registers runs (gcc_gpu_cfg_ahb)");
	if ((set(&gcc, "gpu_cfg_ahb", GCC_GPU_CFG_AHB_CBCR, CBCR_ENABLE) & CBCR_OFF) &&
	    !wait_for(&gcc, GCC_GPU_CFG_AHB_CBCR, CBCR_OFF, 0, 10)) {
		printf("adreno: %u: it stays off (%#x): the GPU's clock controller would not answer\n", step,
		    rd(gcc.base + GCC_GPU_CFG_AHB_CBCR));
		return false;
	}

	announce("read the GPU's clock controller as it is: the first access to the GPU's part of the SoC");
	get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
	get(&gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&gpucc, "gx_sw_reset", GPUCC_GX_SW_RESET);
	get(&gpucc, "gx_domain_misc", GPUCC_GX_DOMAIN_MISC);
	get(&gpucc, "pll0 mode", GPUCC_PLL0_MODE);
	get(&gpucc, "pll0 multiplier", GPUCC_PLL0_MODE + 4);
	get(&gpucc, "pll1 mode", GPUCC_PLL1_MODE);
	get(&gpucc, "pll1 multiplier", GPUCC_PLL1_MODE + 4);
	get(&gpucc, "gmu_clk_src command", GPUCC_GMU_RCGR);
	get(&gpucc, "gmu_clk_src source", GPUCC_GMU_RCGR + 4);
	get(&gpucc, "hub_clk_src command", GPUCC_HUB_RCGR);
	get(&gpucc, "hub_clk_src source", GPUCC_HUB_RCGR + 4);
	get(&gpucc, "cxo_aon", GPUCC_CXO_AON_CBCR);
	get(&gpucc, "gx_gmu", GPUCC_GX_GMU_CBCR);
	get(&gpucc, "ahb", GPUCC_AHB_CBCR);
	get(&gpucc, "cx_gmu", GPUCC_CX_GMU_CBCR);
	get(&gpucc, "cxo", GPUCC_CXO_CBCR);
	get(&gpucc, "cb", GPUCC_CB_CBCR);
	get(&gpucc, "hub_aon", GPUCC_HUB_AON_CBCR);
	get(&gpucc, "hub_cx_int", GPUCC_HUB_CX_INT_CBCR);
	get(&gpucc, "smmu vote", GPUCC_SMMU_VOTE_CBCR);
	return true;
}

/* ---- step 4: CX power --------------------------------------------------------------------------------- */

/* Not to touch the GPU's clock controller without the clock of its registers: where step 3 has not been. */
static bool
gpucc_answers(void)
{
	need(&gcc);
	need(&gpucc);
	if (is_gen8()) {
		uint32_t cfg = rd(gcc.base + G8_GCC_GPU_CFG_AHB_CBCR);
		uint32_t qmip = rd(gcc.base + G8_GCC_QMIP_GPU_AHB_CBCR);

		if (!(cfg & CBCR_ENABLE) || ((cfg & CBCR_OFF) && !(cfg & CBCR_HWCG)) ||
		    !(qmip & CBCR_ENABLE) || ((qmip & CBCR_OFF) && !(qmip & CBCR_HWCG))) {
			printf("adreno: %u: SM8850 gpucc has no clock (gpu_cfg_ahb %#x, qmip_gpu_ahb %#x): step 3\n", step, cfg,
			    qmip);
			return false;
		}
		return true;
	}
	if (rd(gcc.base + GCC_GPU_CFG_AHB_CBCR) & CBCR_OFF) {
		printf("adreno: %u: the GPU clock controller's registers have no clock (gcc gpu_cfg_ahb %#x): step 3\n", step,
		    rd(gcc.base + GCC_GPU_CFG_AHB_CBCR));
		return false;
	}
	return true;
}

static bool
cx_is_on(void)
{
	if (is_gen8()) {
		return ((rd(gpucc.base + G8_GPUCC_CX_GDSCR) | rd(gpucc.base + G8_GPUCC_CX_HW_CTRL)) & GDSC_POWER_ON) != 0;
	}
	return (rd(gpucc.base + GPUCC_CX_GDSCR) | rd(gpucc.base + GPUCC_CX_HW_CTRL)) & GDSC_POWER_ON;
}

static bool stale_stop(void);
static bool cx_ours;                    /* step 4 switched CX on: gpu_block_stop() switches it off if a step failed */

/*
 * The switch hangs on the rail "cx.lvl", which is up for as long as the SoC runs at all; the
 * vendor's driver (gdsc-regulator.c) clears the collapse bit and waits for bit 31 of the register
 * the device tree calls hw-ctrl-addr, Linux for bit 31 of the control register itself.
 */
static bool
step_cx_power(void)
{
	uint32_t gdscr;
	const uint32_t cx_gdscr = is_gen8() ? G8_GPUCC_CX_GDSCR : GPUCC_CX_GDSCR;
	const uint32_t cx_hw_ctrl = is_gen8() ? G8_GPUCC_CX_HW_CTRL : GPUCC_CX_HW_CTRL;

	if (!gpucc_answers()) {
		return false;
	}
	announce("switch the CX half of the GPU block on (gpu_cx_gdsc): clear the collapse bit of its power switch");
	gdscr = get(&gpucc, "cx_gdscr", cx_gdscr);
	get(&gpucc, "cx_hw_ctrl", cx_hw_ctrl);
	if (cx_is_on()) {
		/*
		 * A kernel that kept the GPU for the system to use (adreno_keep) leaves it running when
		 * its run ends. What it left -- the GMU's processor, the 3D core's power, the GMU's
		 * votes in RPMh, the SMMU's contexts pointing into memory that is somebody else's now --
		 * is taken down as gpu_block_stop() would have, and the start is from nothing.
		 */
		printf("adreno: %u: CX is on already: an earlier kernel left the GPU block running; stopping it first\n", step);
		if (!stale_stop()) {
			printf("adreno: %u: stale GPU block could not be stopped safely; refusing to proceed\n", step);
			return false;
		}
		if (cx_is_on()) {
			printf("adreno: %u: CX stays on: going on with it as it is\n", step);
			return true;
		}
		gdscr = rd(gpucc.base + cx_gdscr);
	}
	if (gdscr & GDSC_HW_CONTROL) {
		printf("adreno: %u: the switch is under hardware control: not ours to operate\n", step);
		return false;
	}
	put(&gpucc, "cx_gdscr", cx_gdscr, gdscr & ~GDSC_SW_COLLAPSE);
	cx_ours = true;
	for (int i = 0; i < 500 && !cx_is_on(); i++) {
		sleep_us(100);
	}
	get(&gpucc, "cx_gdscr", cx_gdscr);
	get(&gpucc, "cx_hw_ctrl", cx_hw_ctrl);
	if (!cx_is_on()) {
		printf("adreno: %u: CX does not come on\n", step);
		return false;
	}
	printf("adreno: %u: CX is on\n", step);
	if (!is_gen8() && (rd(gpucc.base + GPUCC_GX_GDSCR) & GDSC_POWER_ON)) {
		/*
		 * The 3D core kept its power while the rest of the block lost it: an ending that went
		 * wrong (a GMU that did not answer, before gpu_block_stop() switched the core off
		 * itself). Such a core is where it was, in the middle of things, and does not take the
		 * steps' commands (seen: step 21); switching it off from here has hung the whole phone
		 * (seen once). Left alone: no GPU until the phone has been restarted.
		 */
		printf("adreno: %u: THE 3D CORE HAS POWER ALREADY, left on by an earlier kernel: not usable until the phone is "
		    "restarted\n", step);
		return false;
	}
	return true;
}

/* ---- step 5: clocks ------------------------------------------------------------------------------------ */

#define RCG_UPDATE              (1u << 0)       /* command register (clk-rcg2.c): take the new source and divider */
#define RCG_SOURCE_MASK         0x371fu         /* [4:0] 2*divider-1, [10:8] source, [13:12] mode */
#define RCG_GPLL0_DIV(twice)    (6u << 8 | ((twice) - 1))       /* source 6: the 300 MHz tap; twice the divider wanted */

/* Turn a clock on and see it run. Not every clock's status can be believed (halt_check in Linux): `must` says which. */
static bool
clock_on(struct block *b, const char *name, uint32_t cbcr, bool must)
{
	if (!(set(b, name, cbcr, CBCR_ENABLE) & CBCR_OFF) || wait_for(b, cbcr, CBCR_OFF, 0, 10)) {
		return true;
	}
	printf("adreno: %u: %s %s stays off (%#x)%s\n", step, b->name, name, rd(b->base + cbcr),
	    must ? "" : "; its status bit is not one to rely on, going on");
	return !must;
}

static bool
clock_source(const char *name, uint32_t rcgr, uint32_t source)
{
	uint32_t was = get(&gpucc, name, rcgr + 4);

	if ((was & RCG_SOURCE_MASK) == source) {
		return true;
	}
	put(&gpucc, name, rcgr + 4, (was & ~RCG_SOURCE_MASK) | source);
	put(&gpucc, name, rcgr, rd(gpucc.base + rcgr) | RCG_UPDATE);
	if (!wait_for(&gpucc, rcgr, RCG_UPDATE, 0, 10)) {
		printf("adreno: %u: %s does not take its new source (command %#x)\n", step, name, rd(gpucc.base + rcgr));
		return false;
	}
	get(&gpucc, name, rcgr + 4);
	return true;
}

static bool measure_clocks(void);

/*
 * What of the global clock controller step 5 turned on itself (it was off when the phone started): given back by
 * gpu_block_stop() once CX is off, so the memory interconnect is not kept from its low power after the run.
 */
static struct {
	bool pll_vote, pll_main_vote, memnoc, snoc, ddrss;
} gcc_ours;

/*
 * The clocks the device tree gives the GMU and the SMMU, at the rates both the vendor's driver
 * and Linux bring the GMU up with: 200 MHz for the GMU, 150 MHz for the "hub" (a6xx_gmu_resume).
 * Both come from the 300 MHz tap of the global 600 MHz PLL, which runs anyway: no PLL of the
 * GPU's own has to be started.
 */
/* Configure and lock SM8850 gpu_cc_pll0 (Taycan Eko T: 950 MHz VCO -> OUT_EVEN 475 MHz) if not already locked. */
static bool
gen8_pll0_up(void)
{
	uint32_t mode = get(&gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE);
	uint32_t opmode = get(&gpucc, "pll0 opmode", G8_GPUCC_PLL0_OPMODE);

	if ((mode & (1u << 31)) && (mode & 1u) && (opmode & 1u)) {
		set(&gpucc, "pll0 user_ctl", G8_GPUCC_PLL0_USER_CTL, 0x3u);
		return true;
	}
	put(&gpucc, "pll0 l_val", G8_GPUCC_PLL0_L_VAL, (0x48u << 16) | 0x31u);
	put(&gpucc, "pll0 alpha_val", G8_GPUCC_PLL0_ALPHA_VAL, 0x7aaau);
	put(&gpucc, "pll0 config_ctl", G8_GPUCC_PLL0_CONFIG_CTL, 0x25c400e7u);
	put(&gpucc, "pll0 config_ctl_u", G8_GPUCC_PLL0_CONFIG_CTL_U, 0x0a8062e0u);
	put(&gpucc, "pll0 config_ctl_u1", G8_GPUCC_PLL0_CONFIG_CTL_U1, 0xf51dea20u);
	put(&gpucc, "pll0 user_ctl", G8_GPUCC_PLL0_USER_CTL, 0x00000408u);
	put(&gpucc, "pll0 user_ctl_u", G8_GPUCC_PLL0_USER_CTL_U, 0x00000002u);
	put(&gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE, mode & ~1u);
	put(&gpucc, "pll0 opmode", G8_GPUCC_PLL0_OPMODE, 0);
	put(&gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE, (mode & ~1u) | (1u << 2));
	put(&gpucc, "pll0 opmode", G8_GPUCC_PLL0_OPMODE, 1);
	if (!wait_for(&gpucc, G8_GPUCC_PLL0_MODE, 1u << 31, 1u << 31, 10)) {
		printf("adreno: %u: SM8850 gpu_cc_pll0 did not lock (mode %#x)\n", step, rd(gpucc.base + G8_GPUCC_PLL0_MODE));
		return false;
	}
	set(&gpucc, "pll0 user_ctl", G8_GPUCC_PLL0_USER_CTL, 0x7u);
	set(&gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE, 1u);
	return true;
}

static void
gen8_update_slices(void)
{
	uint32_t raw = get(&cx_misc, "slice_enable_final", G8_CX_MISC_SLICE_ENABLE);
	uint32_t mask = raw & 0xfu;
	uint32_t slices;

	gen8_slice_mask = mask != 0 ? mask : 0x7u;
	gen8_first_slice = (uint32_t)__builtin_ctz(gen8_slice_mask);
	slices = (uint32_t)__builtin_popcount(gen8_slice_mask);
	if (slices > 3u) {
		slices = 3u;
	}
	gen8_gmem_bytes = gpu_profile != NULL ? (gpu_profile->gmem_bytes / 3u) * slices : 0;
	printf("adreno: %u: Gen8 slices mask %#x (first %u, count %u -> GMEM %#x bytes)\n", step, gen8_slice_mask,
	    gen8_first_slice, slices, gen8_gmem_bytes);
}

static bool
step_clocks(void)
{
	if (!gpucc_answers()) {
		return false;
	}
	if (!cx_is_on()) {
		printf("adreno: %u: CX is off: step 4\n", step);
		return false;
	}
	if (is_gen8()) {
		announce("enable SM8850 GCC GPU clocks, GPUCC AON CBCRs, Taycan Eko T PLL0 (475 MHz), RCGs and branches");
		gcc_ours.pll_vote = gcc_ours.pll_vote || !(rd(gcc.base + GCC_PLL_VOTE) & GCC_PLL_VOTE_GPU_DIV);
		gcc_ours.memnoc = gcc_ours.memnoc || !(rd(gcc.base + G8_GCC_GPU_GEMNOC_GFX_CBCR) & CBCR_ENABLE);
		set(&gcc, "pll votes", GCC_PLL_VOTE, GCC_PLL_VOTE_GPU_DIV);
		if (!clock_on(&gcc, "gpu_gemnoc_gfx", G8_GCC_GPU_GEMNOC_GFX_CBCR, false)) {
			return false;
		}
		if (!clock_on(&gpucc, "rscc_xo_aon", G8_GPUCC_RSCC_XO_AON_CBCR, false) ||
		    !clock_on(&gpucc, "cxo_aon", G8_GPUCC_CXO_AON_CBCR, false) ||
		    !clock_on(&gpucc, "rscc_hub_aon", G8_GPUCC_RSCC_HUB_AON_CBCR, false)) {
			return false;
		}
		if (!gen8_pll0_up()) {
			return false;
		}
		/*
		 * SM8850 (kaanapali) GPUCC RCGs (verified from Linux gpucc-kaanapali.c):
		 *   - gpu_cc_gmu_clk_src: parent 2 (pll0_out_even 475 MHz) / 1
		 *   - gpu_cc_hub_clk_src: configurable via boot-arg gpu_hub_mhz (default 300 MHz):
		 *       150 MHz: parent 6 (GPLL0_DIV 300 MHz) / 2   -> (6u << 8) | 3u
		 *       200 MHz: parent 5 (GPLL0_MAIN 600 MHz) / 3  -> (5u << 8) | 5u
		 *       300 MHz: parent 5 (GPLL0_MAIN 600 MHz) / 2  -> (5u << 8) | 3u
		 *       400 MHz: parent 5 (GPLL0_MAIN 600 MHz) / 1.5 -> (5u << 8) | 2u
		 * If switching to >= 200 MHz fails, fall back cleanly to 150 MHz (GPLL0_DIV / 2).
		 */
		uint32_t hub_mhz = 300u, hub_cfg = RCG_GPLL0_DIV(4);

		PE_parse_boot_argn("gpu_hub_mhz", &hub_mhz, sizeof(hub_mhz));
		if (hub_mhz == 400u) {
			hub_cfg = (5u << 8) | 2u;
		} else if (hub_mhz == 300u) {
			hub_cfg = (5u << 8) | 3u;
		} else if (hub_mhz == 200u) {
			hub_cfg = (5u << 8) | 5u;
		} else {
			hub_mhz = 150u;
			hub_cfg = RCG_GPLL0_DIV(4);
		}
		if (hub_mhz >= 200u) {
			gcc_ours.pll_main_vote = gcc_ours.pll_main_vote ||
			    !(rd(gcc.base + GCC_PLL_VOTE) & GCC_PLL_VOTE_GPU_MAIN);
			set(&gcc, "pll main vote", GCC_PLL_VOTE, GCC_PLL_VOTE_GPU_MAIN);
		}
		if (!clock_source("gmu_clk_src", G8_GPUCC_GMU_RCGR, (2u << 8) | 1u)) {
			return false;
		}
		if (!clock_source("hub_clk_src", G8_GPUCC_HUB_RCGR, hub_cfg)) {
			if (hub_mhz != 150u) {
				printf("adreno: %u: hub_clk_src %u MHz failed; falling back to 150 MHz\n", step, hub_mhz);
				if (!clock_source("hub_clk_src", G8_GPUCC_HUB_RCGR, RCG_GPLL0_DIV(4))) {
					return false;
				}
				hub_mhz = 150u;
			} else {
				return false;
			}
		}
		printf("adreno: %u: SM8850 GPUCC hub_clk_src set to %u MHz\n", step, hub_mhz);
		if (!clock_on(&gpucc, "ahb", G8_GPUCC_AHB_CBCR, false) ||
		    !clock_on(&gpucc, "cxo", G8_GPUCC_CXO_CBCR, true) ||
		    !clock_on(&gpucc, "hub_aon", G8_GPUCC_HUB_AON_CBCR, true) ||
		    !clock_on(&gpucc, "hub_cx_int", G8_GPUCC_HUB_CX_INT_CBCR, true) ||
		    !clock_on(&gpucc, "memnoc_gfx", G8_GPUCC_MEMNOC_GFX_CBCR, false) ||
		    !clock_on(&gpucc, "cx_gmu", G8_GPUCC_CX_GMU_CBCR, true) ||
		    !clock_on(&gpucc, "smmu vote", G8_GPUCC_SMMU_VOTE_CBCR, true)) {
			return false;
		}
		gen8_update_slices();
		return true;
	}
	announce("in the global clock controller: ask for the 300 MHz tap for the GPU; the GPU's bus and memory clocks on");
	gcc_ours.pll_vote = gcc_ours.pll_vote || !(rd(gcc.base + GCC_PLL_VOTE) & GCC_PLL_VOTE_GPU_DIV);
	gcc_ours.memnoc = gcc_ours.memnoc || !(rd(gcc.base + GCC_GPU_MEMNOC_GFX_CBCR) & CBCR_ENABLE);
	gcc_ours.snoc = gcc_ours.snoc || !(rd(gcc.base + GCC_GPU_SNOC_DVM_GFX_CBCR) & CBCR_ENABLE);
	gcc_ours.ddrss = gcc_ours.ddrss || !(rd(gcc.base + GCC_DDRSS_GPU_AXI_CBCR) & CBCR_ENABLE);
	set(&gcc, "pll votes", GCC_PLL_VOTE, GCC_PLL_VOTE_GPU_DIV);
	if (!clock_on(&gcc, "gpu_memnoc_gfx", GCC_GPU_MEMNOC_GFX_CBCR, false) ||
	    !clock_on(&gcc, "gpu_snoc_dvm_gfx", GCC_GPU_SNOC_DVM_GFX_CBCR, true) ||
	    !clock_on(&gcc, "ddrss_gpu_axi", GCC_DDRSS_GPU_AXI_CBCR, false)) {
		return false;
	}

	announce("in the GPU's clock controller: the GMU's clock to 200 MHz, the hub's to 150 MHz");
	if (!clock_source("gmu_clk_src", GPUCC_GMU_RCGR, RCG_GPLL0_DIV(3)) ||       /* 300 MHz / 1.5 */
	    !clock_source("hub_clk_src", GPUCC_HUB_RCGR, RCG_GPLL0_DIV(4))) {       /* 300 MHz / 2 */
		return false;
	}

	announce("in the GPU's clock controller: the clocks of the GMU and of the SMMU on");
	if (!clock_on(&gpucc, "cb", GPUCC_CB_CBCR, false) ||
	    !clock_on(&gpucc, "cxo", GPUCC_CXO_CBCR, true) ||
	    !clock_on(&gpucc, "ahb", GPUCC_AHB_CBCR, false) ||
	    !clock_on(&gpucc, "hub_aon", GPUCC_HUB_AON_CBCR, true) ||
	    !clock_on(&gpucc, "hub_cx_int", GPUCC_HUB_CX_INT_CBCR, true) ||
	    !clock_on(&gpucc, "cx_gmu", GPUCC_CX_GMU_CBCR, true) ||
	    !clock_on(&gpucc, "smmu vote", GPUCC_SMMU_VOTE_CBCR, false)) {
		return false;
	}
	return measure_clocks();
}

/*
 * Whether a clock runs is not always to be had from its control register: the one of the register
 * bus inside the GPU block, gpu_cc_ahb, reads 0 on this phone before and after its enable bit is
 * written (Linux, for which it has "no bit to check", writes the bit and waits 10 us). The SoC can
 * measure instead: a clock controller can put any of its clocks on a debug output, and the global
 * controller counts what it is given there against the crystal. The vendor's kernel shows the
 * result as "clk_measure"; registers, selections and procedure are its debugcc-yupik.c and
 * clk-debug.c (mainline Linux has no counterpart).
 */
#define GCC_DEBUG_MUX           0x62000         /* [9:0] which clock goes to the counter */
#define GCC_DEBUG_MUX_GPUCC     (gpu_profile ? gpu_profile->gcc_debug_gpucc : 0x146)
#define GCC_DEBUG_DIV           0x62004         /* [3:0] divider - 1; both controllers divide by 2 */
#define GCC_DEBUG_CBCR          0x62008
#define GCC_XO_DIV4_CBCR        0x6200c         /* the counter's time base: the crystal / 4, 4.8 MHz */
#define GCC_MEASURE_CTL         0x62038         /* [19:0] how many ticks of the time base to count for */
#define MEASURE_RUN             (1u << 20)
#define MEASURE_CLEAR           (1u << 21)
#define GCC_MEASURE_STATUS      0x6203c         /* [24:0] the count */
#define MEASURE_DONE            (1u << 25)
#define MEASURE_BRIEF           0x1000          /* ticks: a millisecond */
#define MEASURE_FULL            0x20000         /* 27 ms */
#define MEASURE_FAILED          0xffffffffu
#define GPUCC_DEBUG_DIV         0x10fc
#define GPUCC_DEBUG_CBCR        0x1100
#define GPUCC_DEBUG_MUX         0x1568          /* [7:0] which of the GPU's clocks */
#define GPUCC_DEBUG_CXO_AON     0x0b
#define GPUCC_DEBUG_GX_GFX3D    0x0d            /* the 3D core's own clock */
#define GPUCC_DEBUG_GX_GMU      0x11
#define GPUCC_DEBUG_AHB         0x12
#define GPUCC_DEBUG_CX_GMU      0x1a
#define GPUCC_DEBUG_CXO         0x1b
#define GPUCC_DEBUG_HUB_CX_INT  0x1c
#define GPUCC_DEBUG_CB          0x26
#define GPUCC_DEBUG_HUB_AON     0x27

/* Let the counter run for so many ticks of its time base; what it counted of the clock on its input. */
static uint32_t
count_clock(uint32_t ticks)
{
	uint32_t control = get(&gcc, "measure control", GCC_MEASURE_CTL) & ~(MEASURE_RUN | MEASURE_CLEAR | 0xfffffu);
	uint32_t status = 0;

	put(&gcc, "measure control", GCC_MEASURE_CTL, control | MEASURE_CLEAR);
	sleep_us(10);
	put(&gcc, "measure control", GCC_MEASURE_CTL, control | ticks);
	put(&gcc, "measure control", GCC_MEASURE_CTL, control | ticks | MEASURE_RUN);
	for (int i = 0; i < 2000 && !(status & MEASURE_DONE); i++) {
		sleep_us(100);
		status = rd(gcc.base + GCC_MEASURE_STATUS);
	}
	put(&gcc, "measure control", GCC_MEASURE_CTL, control | ticks);
	return status & MEASURE_DONE ? get(&gcc, "measure status", GCC_MEASURE_STATUS) & 0x1ffffff : MEASURE_FAILED;
}

/*
 * The rate in Hz of one of the GPU clock controller's clocks; 0 if it does not run, MEASURE_FAILED
 * if the counter does not finish. Everything that is changed for it is put back.
 */
static LCK_GRP_DECLARE(measure_lck_grp, "hakios-adreno-measure");
static LCK_MTX_DECLARE(measure_lock, &measure_lck_grp);   /* one user of the debug muxes at a time: bring-up, recovery, the thermal lines */

static uint32_t measure_locked(uint32_t select);

static uint32_t
measure(uint32_t select)
{
	uint32_t hz;

	lck_mtx_lock(&measure_lock);
	hz = measure_locked(select);
	lck_mtx_unlock(&measure_lock);
	return hz;
}

static uint32_t
measure_locked(uint32_t select)
{
	uint32_t gpu_mux = get(&gpucc, "debug mux", GPUCC_DEBUG_MUX), gpu_div = get(&gpucc, "debug divider", GPUCC_DEBUG_DIV);
	uint32_t gpu_cbcr = get(&gpucc, "debug output", GPUCC_DEBUG_CBCR), mux = get(&gcc, "debug mux", GCC_DEBUG_MUX);
	uint32_t div = get(&gcc, "debug divider", GCC_DEBUG_DIV), cbcr = get(&gcc, "debug input", GCC_DEBUG_CBCR);
	uint32_t base = get(&gcc, "crystal/4", GCC_XO_DIV4_CBCR), control = get(&gcc, "measure control", GCC_MEASURE_CTL);
	uint32_t brief, full;

	put(&gpucc, "debug mux", GPUCC_DEBUG_MUX, (gpu_mux & ~0xffu) | select);
	put(&gpucc, "debug divider", GPUCC_DEBUG_DIV, (gpu_div & ~0xfu) | 1);
	put(&gpucc, "debug output", GPUCC_DEBUG_CBCR, gpu_cbcr | CBCR_ENABLE);
	put(&gcc, "debug mux", GCC_DEBUG_MUX, (mux & ~0x3ffu) | GCC_DEBUG_MUX_GPUCC);
	put(&gcc, "debug divider", GCC_DEBUG_DIV, (div & ~0xfu) | 1);
	put(&gcc, "debug input", GCC_DEBUG_CBCR, cbcr | CBCR_ENABLE);
	put(&gcc, "crystal/4", GCC_XO_DIV4_CBCR, base | CBCR_ENABLE);
	/* a counter whose input stands still keeps its last count: the two counts differ only if the clock runs */
	brief = count_clock(MEASURE_BRIEF);
	full = brief == MEASURE_FAILED ? MEASURE_FAILED : count_clock(MEASURE_FULL);
	put(&gcc, "measure control", GCC_MEASURE_CTL, control);
	put(&gcc, "crystal/4", GCC_XO_DIV4_CBCR, base);
	put(&gcc, "debug input", GCC_DEBUG_CBCR, cbcr);
	put(&gcc, "debug divider", GCC_DEBUG_DIV, div);
	put(&gcc, "debug mux", GCC_DEBUG_MUX, mux);
	put(&gpucc, "debug output", GPUCC_DEBUG_CBCR, gpu_cbcr);
	put(&gpucc, "debug divider", GPUCC_DEBUG_DIV, gpu_div);
	put(&gpucc, "debug mux", GPUCC_DEBUG_MUX, gpu_mux);

	if (full == MEASURE_FAILED) {
		return MEASURE_FAILED;
	}
	if (full == brief) {
		return 0;
	}
	/* the vendor's formula; times 4 for the two dividers on the way to the counter */
	return (uint32_t)(((uint64_t)full * 10 + 15) * 4800000 / ((uint64_t)MEASURE_FULL * 10 + 35) * 4);
}

static uint32_t
measure_quietly(uint32_t select)
{
	uint32_t hz;

	quiet = true;
	hz = measure(select);
	quiet = false;
	return hz;
}

/*
 * Measure the clocks step 5 has turned on. The crystal's comes first and aloud: its rate is known,
 * so it shows whether the counter can be believed; one that is off (the 3D core's) comes last.
 */
static bool
measure_clocks(void)
{
	static const struct {
		const char *name;
		uint32_t select;
	} clocks[] = {
		{ "cx_gmu (200 MHz was asked for)", GPUCC_DEBUG_CX_GMU }, { "hub_cx_int (from 150 MHz)", GPUCC_DEBUG_HUB_CX_INT },
		{ "hub_aon", GPUCC_DEBUG_HUB_AON }, { "cb", GPUCC_DEBUG_CB }, { "cxo_aon", GPUCC_DEBUG_CXO_AON },
		{ "gx_gmu (should be off)", GPUCC_DEBUG_GX_GMU }, { "ahb, THE ONE IN QUESTION,", GPUCC_DEBUG_AHB },
	};
	uint32_t hz, ahb_hz = MEASURE_FAILED;

	announce("measure the GPU block's clocks with the SoC's frequency counter (the debug registers of gcc and of "
	    "gpucc)");
	hz = measure(GPUCC_DEBUG_CXO);
	if (hz == MEASURE_FAILED) {
		printf("adreno: %u: the counter did not finish: it cannot be used as it is set up here\n", step);
		return false;
	}
	printf("adreno: %u: measured: cxo runs at %u Hz (the crystal: 19200000)\n", step, hz);
	if (hz < 18600000 || hz > 19800000) {
		printf("adreno: %u: the counter does not show the crystal's rate: nothing it says can be used\n", step);
		return false;
	}
	for (unsigned i = 0; i < sizeof(clocks) / sizeof(clocks[0]); i++) {
		hz = measure_quietly(clocks[i].select);
		if (hz == MEASURE_FAILED) {
			printf("adreno: %u: measured: %s: the counter did not finish\n", step, clocks[i].name);
		} else {
			printf("adreno: %u: measured: %s runs at %u Hz\n", step, clocks[i].name, hz);
		}
		if (clocks[i].select == GPUCC_DEBUG_AHB) {
			ahb_hz = hz;
		}
	}
	if (ahb_hz != MEASURE_FAILED && ahb_hz >= 1000000) {
		printf("adreno: %u: THE REGISTER BUS OF THE GPU BLOCK HAS ITS CLOCK, whatever its control register says\n", step);
		return true;
	}
	/* for study: what else is there in the clock controller that could be its switch */
	printf("adreno: %u: the register bus of the GPU block has no clock; what is not 0 in gpucc 0x1000..0x15fc:\n", step);
	for (uint32_t offset = 0x1000; offset < 0x1600; offset += 16) {
		uint32_t row[4] = { rd(gpucc.base + offset), rd(gpucc.base + offset + 4), rd(gpucc.base + offset + 8),
			            rd(gpucc.base + offset + 12) };

		if (row[0] | row[1] | row[2] | row[3]) {
			printf("adreno: %u: gpucc %#x: %#x %#x %#x %#x\n", step, gpucc.phys + offset, row[0], row[1], row[2],
			    row[3]);
		}
	}
	return false;
}

/* A clock of the GPU block running: its control register says on, and the clock is not said to be off */
static bool
gpucc_running(uint32_t cbcr)
{
	return (rd(gpucc.base + cbcr) & (CBCR_ENABLE | CBCR_OFF)) == CBCR_ENABLE;
}

/* A GPUCC branch enabled (and either running or hardware-clock-gated, as votable/HWCG branches report). */
static bool
gpucc_cbcr_on(uint32_t cbcr)
{
	uint32_t v = rd(gpucc.base + cbcr);

	return (v & CBCR_ENABLE) != 0 && (!(v & CBCR_OFF) || (v & CBCR_HWCG));
}

/* SM8850 AON/AHB CBCRs (ahb 0x90bc, hub_aon 0x93ec, cxo_aon 0x9008) read back CBCR_ENABLE=0 even when unhalted (CBCR_OFF=0). */
static bool
gpucc_unhalted(uint32_t cbcr)
{
	return (rd(gpucc.base + cbcr) & CBCR_OFF) == 0;
}

/*
 * What every later step stands on: CX powered, the GMU's clock running by its control register,
 * and the register bus's clock running by measurement (see above).
 */
static bool
cx_ready(void)
{
	uint32_t gmu_clock, ahb_hz;

	if (!gpucc_answers()) {
		return false;
	}
	if (is_gen8()) {
		uint32_t hub_cx = rd(gpucc.base + G8_GPUCC_HUB_CX_INT_CBCR);
		uint32_t hub_aon = rd(gpucc.base + G8_GPUCC_HUB_AON_CBCR);
		uint32_t ahb_clock = rd(gpucc.base + G8_GPUCC_AHB_CBCR);
		uint32_t smmu_vote = rd(gpucc.base + G8_GPUCC_SMMU_VOTE_CBCR);

		gmu_clock = rd(gpucc.base + G8_GPUCC_CX_GMU_CBCR);
		if (!cx_is_on() || !gpucc_running(G8_GPUCC_CX_GMU_CBCR) || !gpucc_running(G8_GPUCC_HUB_CX_INT_CBCR) ||
		    !gpucc_unhalted(G8_GPUCC_HUB_AON_CBCR) || !gpucc_unhalted(G8_GPUCC_AHB_CBCR) ||
		    !gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR)) {
			printf("adreno: %u: Gen8 needs CX on (%s), cx_gmu (%#x), hub_cx_int (%#x), hub_aon (%#x), ahb (%#x), smmu_vote (%#x): steps 4 and 5\n",
			    step, cx_is_on() ? "on" : "off", gmu_clock, hub_cx, hub_aon, ahb_clock, smmu_vote);
			return false;
		}
		return true;
	}
	gmu_clock = rd(gpucc.base + GPUCC_CX_GMU_CBCR);
	if (!cx_is_on() || (gmu_clock & (CBCR_ENABLE | CBCR_OFF)) != CBCR_ENABLE) {
		printf("adreno: %u: needs CX on (it is %s) and the GMU's clock running (cx_gmu %#x): steps 4 and 5\n", step,
		    cx_is_on() ? "on" : "off", gmu_clock);
		return false;
	}
	ahb_hz = measure_quietly(GPUCC_DEBUG_AHB);
	if (ahb_hz == MEASURE_FAILED) {
		printf("adreno: %u: the frequency counter did not finish (step 5 shows whether it works)\n", step);
	} else {
		printf("adreno: %u: the GPU block's register bus clock (ahb) measures %u Hz\n", step, ahb_hz);
	}
	if (ahb_hz == MEASURE_FAILED || ahb_hz < 1000000) {
		printf("adreno: %u: without that clock a register of the GPU block would not answer: not touching it\n", step);
		return false;
	}
	return true;
}

/* ---- step 6: the first words from the GPU block ------------------------------------------------------- */

/*
 * dt: qcom,gmu "kgsl_gmu_reg" at 0x3d6a000, 0x34000 long. Offsets in a6xx_gmu.xml are in words.
 */
static struct block gmu = { "gmu", 0, 0x34000 };                        /* soc: adreno { } gmu */
#define GMU_WORD(n)             (4u * (n))
#define GMU_DTCM                GMU_WORD(0x1c00)        /* the processor's 16K of data memory (its code: 0x0c00) */
#define GMU_DTCM_VERSIONS       GMU_WORD(0x1c00 + 0xff8) /* five words where loaded firmware carries its versions */
#define GMU_CM3_SYSRESET        GMU_WORD(0x5000)        /* 1: the processor is held in reset */
#define GMU_CM3_BOOT_CONFIG     GMU_WORD(0x5001)
#define GMU_CM3_FW_INIT_RESULT  GMU_WORD(0x501c)        /* 0xbabeface once firmware has started */
#define GMU_CM3_CFG             GMU_WORD(0x502d)
#define GMU_ALWAYS_ON_COUNTER_L GMU_WORD(0x5088)        /* counts the 19.2 MHz crystal */
#define GMU_ALWAYS_ON_COUNTER_H GMU_WORD(0x5089)
#define GMU_SPTPRAC_PWR_CLK_STATUS GMU_WORD(0x50d0)     /* bit 6: the 3D core has no power, bit 7: no clock */
#define GMU_RPMH_POWER_STATE    GMU_WORD(0x50ec)
#define GMU_HFI_CTRL_STATUS     GMU_WORD(0x5180)
#define GMU_HFI_VERSION_INFO    GMU_WORD(0x5181)
#define GMU_GENERAL_7           GMU_WORD(0x51cc)
#define GMU_AO_HOST_INTERRUPT_STATUS GMU_WORD(0x9305)
#define GMU_RSCC_CONTROL_ACK    GMU_WORD(0x9308)
#define GMU_AO_GPU_CX_BUSY_STATUS GMU_WORD(0x930c)
#define GMU_AHB_FENCE_STATUS    GMU_WORD(0x9313)

/*
 * dt: qcom,kgsl-3d0 "kgsl_3d0_reg_memory" at 0x3d00000 is the 3D core, and without power (the GMU
 * gives it) not to be touched -- except its bus interface ("GBIF", words 0x3c00 on in a6xx.xml),
 * which is in the CX half: the vendor's driver writes GBIF_HALT before it starts the GMU.
 * "cx_misc" at 0x3d9e000 is a page of odds and ends in the CX half.
 */
static struct block gbif = { "gbif", 0, 0x1000 };                       /* the 3D core's block + 4 * 0x3c00 */
#define GBIF_SCACHE_CNTL0       (4 * 0x01)
#define GBIF_SCACHE_CNTL1       (4 * 0x02)
#define GBIF_HALT               (4 * 0x45)
#define GBIF_HALT_ACK           (4 * 0x46)

/*
 * SM8850 (kaanapali) LLCC broadcast registers (verified from OnePlus 15 dumps/phone.dts
 * cache-controller@34800000 and /proc/iomem: broadcast_or=0x34800000, broadcast_and=0x34c00000).
 * Gen8 (A8XX) GBIF SCACHE_CNTL uses 6-bit SCID fields (ported from defixoff/hakios-onyx / Linux
 * a8xx_llc_activate). Strictly opt-in via boot-arg gpu_llcc=1 (default 0); SCIDs overridable via
 * gpu_llcc_scid (default 9 = LLCC_GPU) and gpu_llcc_htw_scid (default 11 = LLCC_GPUHTW).
 */
static struct block g8_llcc_or  = { "llcc_or",  0x34800000u, 0x20000u };
static struct block g8_llcc_and = { "llcc_and", 0x34c00000u, 0x20000u };
#define LLCC_TRP_ACT_CTRLn(n)           ((n) * 0x1000u)
#define LLCC_TRP_STATUSn(n)             (4u + (n) * 0x1000u)
#define LLCC_ACT_CTRL_ACT_TRIG          (1u << 0)
#define LLCC_ACT_CTRL_OPCODE_ACTIVATE   (1u << 1)
#define LLCC_STATUS_ACT_COMPLETE        (1u << 0)
#define LLCC_SCID_MAX                   31u
static bool gen8_llcc_active;
static bool gen8_scache_saved;
static uint32_t gen8_saved_scache_cntl0;
static uint32_t gen8_saved_scache_cntl1;

static bool
gen8_llcc_activate_slice(uint32_t scid)
{
	uint32_t st;

	if (scid > LLCC_SCID_MAX) {
		return false;
	}
	need(&g8_llcc_or);
	need(&g8_llcc_and);
	if (g8_llcc_or.base == 0 || g8_llcc_and.base == 0) {
		return false;
	}
	st = rd(g8_llcc_and.base + LLCC_TRP_STATUSn(scid));
	if (st == 0xffffffffu) {
		printf("adreno: LLCC scid=%u unreadable (%#x); skipping\n", scid, st);
		return false;
	}
	if ((st & LLCC_STATUS_ACT_COMPLETE) == 0) {
		wr(g8_llcc_or.base + LLCC_TRP_ACT_CTRLn(scid), LLCC_ACT_CTRL_OPCODE_ACTIVATE);
		wr(g8_llcc_or.base + LLCC_TRP_ACT_CTRLn(scid), LLCC_ACT_CTRL_OPCODE_ACTIVATE | LLCC_ACT_CTRL_ACT_TRIG);
		for (int i = 0; i < 50; i++) {
			st = rd(g8_llcc_and.base + LLCC_TRP_STATUSn(scid));
			if ((st & LLCC_STATUS_ACT_COMPLETE) != 0) {
				break;
			}
			sleep_us(100);
		}
	}
	return (st & LLCC_STATUS_ACT_COMPLETE) != 0;
}

static void
gen8_llcc_setup(void)
{
	uint32_t enable = 0, gpu_scid = 9u, htw_scid = 11u;
	bool gpu_ok, htw_ok;

	PE_parse_boot_argn("gpu_llcc", &enable, sizeof(enable));
	if (!enable || !is_gen8()) {
		return;
	}
	PE_parse_boot_argn("gpu_llcc_scid", &gpu_scid, sizeof(gpu_scid));
	PE_parse_boot_argn("gpu_llcc_htw_scid", &htw_scid, sizeof(htw_scid));
	gpu_ok = gen8_llcc_activate_slice(gpu_scid);
	htw_ok = gen8_llcc_activate_slice(htw_scid);
	if (gpu_ok) {
		/* A8XX (Gen8) GBIF SCACHE_CNTL 6-bit SCID encoding (Linux a8xx_llc_activate):
		 *   CNTL1: [5:0], [11:6], [17:12], [23:18], [29:24]
		 *   CNTL0: [15:10], [21:16], [27:22] | BIT(8)
		 */
		uint32_t scid = gpu_scid & 0x3fu;
		uint32_t cntl1 = (scid << 0) | (scid << 6) | (scid << 12) | (scid << 18) | (scid << 24);
		uint32_t cntl0 = (scid << 10) | (scid << 16) | (scid << 22) | (1u << 8);

		need(&gbif);
		if (!gen8_scache_saved && gbif.base != 0) {
			gen8_saved_scache_cntl0 = rd(gbif.base + GBIF_SCACHE_CNTL0);
			gen8_saved_scache_cntl1 = rd(gbif.base + GBIF_SCACHE_CNTL1);
			gen8_scache_saved = true;
		}
		put(&gbif, "scache_cntl1", GBIF_SCACHE_CNTL1, cntl1);
		put(&gbif, "scache_cntl0", GBIF_SCACHE_CNTL0, cntl0);
		gen8_llcc_active = true;
		printf("adreno: Gen8 LLCC activated (gpu_scid=%u ok=%u, htw_scid=%u ok=%u, scache_cntl0=%#x scache_cntl1=%#x)\n",
		    gpu_scid, gpu_ok ? 1u : 0u, htw_scid, htw_ok ? 1u : 0u, cntl0, cntl1);
	} else {
		printf("adreno: Gen8 LLCC activation failed (gpu_scid=%u htw_scid=%u); leaving GBIF scache off\n",
		    gpu_scid, htw_scid);
	}
}

static void
gen8_llcc_teardown(void)
{
	if (gen8_llcc_active && gbif.base != 0) {
		if (gen8_scache_saved) {
			wr(gbif.base + GBIF_SCACHE_CNTL0, gen8_saved_scache_cntl0);
			wr(gbif.base + GBIF_SCACHE_CNTL1, gen8_saved_scache_cntl1);
			gen8_scache_saved = false;
		}
		gen8_llcc_active = false;
	}
}
static struct block cx_misc = { "cx_misc", 0, 0x1000 };                 /* soc: adreno { } cx_misc */
#define CX_MISC_SYSTEM_CACHE_CNTL_0 (4 * 1)
#define CX_MISC_SYSTEM_CACHE_CNTL_1 (4 * 2)

static bool
step_first_words(void)
{
	uint64_t start, nanos;
	uint32_t before, hz;

	if (!cx_ready()) {
		return false;
	}
	if (is_gen8()) {
		announce("read Gen8 GMU CX/AO registers, always-on counter (0x1f840), GBIF and slice mask");
		g8_gmu_get("cm3_sysreset", G8_GMU_CM3_SYSRESET_W);
		g8_gmu_get("cm3_cfg", G8_GMU_CM3_CFG_W);
		g8_gmu_get("cm3_fw_init_result", G8_GMU_CM3_FW_INIT_RESULT_W);
		g8_gmu_get("cm3_cfg2", G8_GMU_CM3_CFG2_W);
		g8_gmu_get("hfi_ctrl_status", G8_GMU_HFI_CTRL_STATUS_W);
		g8_gmu_get("hfi_version_info", G8_GMU_HFI_VERSION_INFO_W);
		g8_gmu_get("pwr_clk_status", G8_GMU_PWR_CLK_STATUS_W);
		g8_gmu_get("ao_host_interrupt_status", G8_GMU_AO_HOST_INTR_STATUS_W);
		g8_gmu_get("ao_gpu_cx_busy_status", G8_GMU_AO_CX_BUSY_STATUS_W);
		g8_gmu_get("ahb_fence_status", G8_GMU_AHB_FENCE_STATUS_W);
		g8_gmu_get("always_on_counter_h", G8_GMU_ALWAYS_ON_COUNTER_H_W);
		g8_gmu_get("always_on_counter_l", G8_GMU_ALWAYS_ON_COUNTER_L_W);
		start = mach_absolute_time();
		before = g8_gmu_rd(G8_GMU_ALWAYS_ON_COUNTER_L_W);
		sleep_ms(10);
		hz = g8_gmu_rd(G8_GMU_ALWAYS_ON_COUNTER_L_W) - before;
		absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
		hz = nanos ? (uint32_t)((uint64_t)hz * NSEC_PER_SEC / nanos) : 0;
		printf("adreno: %u: Gen8 always-on counter runs at %u Hz\n", step, hz);
		get(&gbif, "cx_config", 0);
		get(&gbif, "halt", GBIF_HALT);
		get(&gbif, "halt_ack", GBIF_HALT_ACK);
		gen8_update_slices();
		return true;
	}
	announce("read registers of the GMU: the first words from the GPU block itself");
	get(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET);
	get(&gmu, "cm3_boot_config", GMU_CM3_BOOT_CONFIG);
	get(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
	get(&gmu, "cm3_cfg", GMU_CM3_CFG);
	get(&gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	get(&gmu, "hfi_version_info", GMU_HFI_VERSION_INFO);
	get(&gmu, "general_7", GMU_GENERAL_7);
	get(&gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	get(&gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
	get(&gmu, "ahb_fence_status", GMU_AHB_FENCE_STATUS);
	get(&gmu, "always_on_counter_h", GMU_ALWAYS_ON_COUNTER_H);
	get(&gmu, "always_on_counter_l", GMU_ALWAYS_ON_COUNTER_L);
	start = mach_absolute_time();
	before = rd(gmu.base + GMU_ALWAYS_ON_COUNTER_L);
	sleep_ms(10);
	hz = rd(gmu.base + GMU_ALWAYS_ON_COUNTER_L) - before;
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	hz = nanos ? (uint32_t)((uint64_t)hz * NSEC_PER_SEC / nanos) : 0;
	printf("adreno: %u: the GMU's counter counts at %u Hz: %s\n", step, hz, hz > 18000000 && hz < 20500000 ?
	    "the 19.2 MHz crystal: THE GPU BLOCK IS ALIVE" : "not the crystal's 19.2 MHz (firmware may start it): see the rest");
	for (uint32_t i = 0; i < 5; i++) {
		get(&gmu, "dtcm, where firmware has its versions", GMU_DTCM_VERSIONS + 4 * i);
	}

	announce("read the GPU's bus interface and the CX odds and ends");
	get(&gbif, "scache_cntl0", GBIF_SCACHE_CNTL0);
	get(&gbif, "halt", GBIF_HALT);
	get(&gbif, "halt_ack", GBIF_HALT_ACK);
	get(&cx_misc, "system_cache_cntl_0", CX_MISC_SYSTEM_CACHE_CNTL_0);
	get(&cx_misc, "system_cache_cntl_1", CX_MISC_SYSTEM_CACHE_CNTL_1);
	return true;
}

/* ---- step 7: the GMU's channel to RPMh ----------------------------------------------------------------- */

/*
 * dt: qcom,kgsl-3d0 "rscc" at 0x3de0000: the same kind of command slots through which this
 * kernel asks RPMh for the touch screen's supply, but the GMU's own; through them its firmware
 * raises the 3D core's rail. Offsets in words: a6xx_gmu.xml, domain A6XX_RSCC.
 */
static struct block rscc = { "rscc", 0, 0x2000 };                       /* soc: adreno { } rscc */
#define RSCC_RSC_STATUS0_DRV0   (4 * 0x004)
#define RSCC_PDC_SLAVE_ID_DRV0  (4 * 0x00b)
#define RSCC_SEQ_BUSY_DRV0      (4 * 0x101)
#define RSCC_SEQ_MEM_0_DRV0     (4 * 0x180)
#define RSCC_TCS0_DRV0_STATUS   (4 * 0x346)
#define RSCC_ASLEEP             (1u << 16)      /* of rsc_status0: handed over to the always-on sequencer */
#define RSCC_DRV_CONFIG         0x00c
#define RSCC_SLOTS              0xd00           /* +0 interrupts enabled, +4 pending */
#define RSCC_SLOT_SIZE          0x2a0

/*
 * The channel's state and its four command slots (Linux's rpmh-rsc.c: slot n at 0xd00 + 0x2a0 n:
 * +0x10 commands whose completion is waited for, +0x14 control, +0x18 idle, +0x1c commands
 * enabled, then 20 bytes a command from +0x30: number, address, data, status).
 */
static void
rscc_show(void)
{
	get(&rscc, "drv config", RSCC_DRV_CONFIG);
	get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	get(&rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	get(&rscc, "slots' interrupts enabled", RSCC_SLOTS);
	get(&rscc, "slots' interrupts pending", RSCC_SLOTS + 4);
	for (uint32_t slot = 0; slot < 4; slot++) {
		vm_offset_t at = rscc.base + RSCC_SLOTS + RSCC_SLOT_SIZE * slot;

		printf("adreno: %u: rscc slot %u: wait %#x, control %#x, idle %#x, enabled %#x; commands (number, address, data, "
		    "status):\n", step, slot, rd(at + 0x10), rd(at + 0x14), rd(at + 0x18), rd(at + 0x1c));
		printf("adreno: %u:   %x %x %x %x | %x %x %x %x | %x %x %x %x | %x %x %x %x\n", step,
		    rd(at + 0x30), rd(at + 0x34), rd(at + 0x38), rd(at + 0x3c), rd(at + 0x44), rd(at + 0x48), rd(at + 0x4c),
		    rd(at + 0x50), rd(at + 0x58), rd(at + 0x5c), rd(at + 0x60), rd(at + 0x64), rd(at + 0x6c), rd(at + 0x70),
		    rd(at + 0x74), rd(at + 0x78));
	}
}

static bool
step_rscc(void)
{
	if (!cx_ready()) {
		return false;
	}
	announce("read the GMU's RPMh channel");
	if (is_gen8()) {
		get(&rscc, "rsc_status0_drv0", G8_RSCC_STATUS0_DRV0);
		get(&rscc, "seq_busy_drv0", G8_RSCC_SEQ_BUSY_DRV0);
		get(&rscc, "tcs0_drv0_status", G8_RSCC_TCS_STATUS(0));
		g8_gmu_get("rscc_control_ack", G8_GMU_RSCC_CONTROL_ACK_W);
		return true;
	}
	get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
	get(&rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0);
	get(&rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	get(&rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0);
	get(&rscc, "tcs0_drv0_status", RSCC_TCS0_DRV0_STATUS);
	get(&gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
	return true;
}

/* ---- steps 8 and 9: the SMMU --------------------------------------------------------------------------- */

/*
 * dt: kgsl-smmu@3da0000 (qcom,qsmmu-v500: an Arm MMU-500), 0x20000 long, with "qcom,skip-init":
 * the vendor's driver leaves its stream table as it finds it. Its streams (dt: qcom,kgsl-iommu
 * and qcom,gmu, "iommus"): 0 the GPU, 1 its low-priority twin, 2 secure content, 5 the GMU.
 * The global registers here are the ones the hypervisor imitates; offsets: arm-smmu.h.
 */
static struct block smmu = { "smmu", 0, 0x20000 };                      /* soc: adreno { } smmu */
#define SMMU_IDR7               0x03c

static uint32_t smmu_page, smmu_pages, smmu_contexts, smmu_matches;

/* The layout of the SMMU's register space from its ID registers; false if it is not what the device tree says. */
static bool
smmu_layout(void)
{
	uint32_t idr0, idr1;

	if (is_gen8() && (!gpucc_answers() || !cx_is_on() || !gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR))) {
		printf("adreno: %u: Gen8 SMMU vote clock or CX is off: refusing SMMU register reads\n", step);
		return false;
	}
	idr0 = get(&smmu, "idr0", SMMU_IDR0);
	idr1 = get(&smmu, "idr1", SMMU_IDR1);

	smmu_page = idr1 >> 31 ? 0x10000 : 0x1000;
	smmu_pages = 2u << (idr1 >> 28 & 7);
	smmu_contexts = idr1 & 0xff;
	smmu_matches = idr0 & 0xff;
	printf("adreno: %u: SMMU: %u stream match registers, %u contexts, %u pages of %#x before the contexts' own\n", step,
	    smmu_matches, smmu_contexts, smmu_pages, smmu_page);
	if (is_gen8()) {
		if (smmu_pages == 0 || smmu_page == 0 || (uint64_t)2u * smmu_pages * smmu_page > smmu.size) {
			printf("adreno: %u: that makes %#llx of registers, exceeding %#x: not reading further\n", step,
			    (unsigned long long)2u * smmu_pages * smmu_page, smmu.size);
			return false;
		}
		return true;
	}
	if (2 * smmu_pages * smmu_page != smmu.size) {
		printf("adreno: %u: that makes %#x of registers, the device tree says %#x: not reading further\n", step,
		    2 * smmu_pages * smmu_page, smmu.size);
		return false;
	}
	return true;
}

static bool
step_smmu(void)
{
	if (!cx_ready()) {
		return false;
	}
	announce("read the ID registers of the GPU's SMMU: global registers, which the hypervisor answers for");
	if (!smmu_layout()) {
		return false;
	}
	get(&smmu, "idr2", SMMU_IDR2);
	get(&smmu, "idr7", SMMU_IDR7);
	get(&smmu, "scr0", SMMU_SCR0);
	get(&smmu, "sgfsr", SMMU_SGFSR);

	announce("read the SMMU's stream table and the kinds of its contexts, as the boot loader and hypervisor left them");
	for (uint32_t i = 0; i < smmu_matches && i < 16; i++) {
		get(&smmu, "smr", SMMU_SMR(i));
		get(&smmu, "s2cr", SMMU_S2CR(i));
	}
	for (uint32_t i = 0; i < smmu_contexts && i < 16; i++) {
		get(&smmu, "cbar", smmu_page + SMMU_CBAR(i));
	}
	return true;
}

/*
 * Only context 0, the one both the vendor's driver and Linux give the GPU itself: of the others
 * at least one belongs to TrustZone (secure content), and not all can be expected to answer.
 */
static bool
step_smmu_context(void)
{
	uint32_t context;

	if (!cx_ready()) {
		return false;
	}
	announce("read translation context 0 of the SMMU: registers of the hardware itself, not the hypervisor's");
	if (!smmu_layout()) {
		return false;
	}
	context = smmu_pages * smmu_page;
	get(&smmu, "cb0 sctlr", context + SMMU_CB_SCTLR);
	get(&smmu, "cb0 ttbr0, low", context + SMMU_CB_TTBR0);
	get(&smmu, "cb0 ttbr0, high", context + SMMU_CB_TTBR0 + 4);
	get(&smmu, "cb0 tcr", context + SMMU_CB_TCR);
	get(&smmu, "cb0 fsr", context + SMMU_CB_FSR);
	return true;
}

/* ---- step 10: the GMU's memory -------------------------------------------------------------------------- */

/*
 * Firmware is loaded by writing it through these registers into the processor's memory while
 * the processor is held in reset (a6xx_gmu_fw_load). Two words of data memory go there and back,
 * and what was there is put back.
 */
static bool
step_gmu_memory(void)
{
	static const uint32_t pattern[2] = { 0x600d0001, 0x0a110002 };
	uint32_t was[2], back[2];

	if (!cx_ready()) {
		return false;
	}
	if (is_gen8()) {
		uint32_t dtcm_off = 0;

		announce("hold the Gen8 GMU processor in reset, write two words into DTCM (word 0x1c400), read them back");
		if ((g8_gmu_get("cm3_fw_init_result", G8_GMU_CM3_FW_INIT_RESULT_W) & 0x1ffu) == 0x100u) {
			printf("adreno: %u: firmware is running in the Gen8 GMU: leaving its memory alone\n", step);
			return false;
		}
		if (!g8_gmu_off(G8_GMU_DTCM_WORD, &dtcm_off)) {
			return false;
		}
		g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 1);
		g8_gmu_get("cm3_sysreset", G8_GMU_CM3_SYSRESET_W);
		for (int i = 0; i < 2; i++) {
			was[i] = get(&gmu, "dtcm", dtcm_off + 4 * i);
		}
		for (int i = 0; i < 2; i++) {
			put(&gmu, "dtcm", dtcm_off + 4 * i, pattern[i]);
		}
		for (int i = 0; i < 2; i++) {
			back[i] = get(&gmu, "dtcm", dtcm_off + 4 * i);
		}
		for (int i = 0; i < 2; i++) {
			put(&gmu, "dtcm", dtcm_off + 4 * i, was[i]);
		}
		return back[0] == pattern[0] && back[1] == pattern[1];
	}
	announce("hold the GMU's processor in reset, write two words into its data memory (the GMU's block + 0x7000), read them back");
	if (get(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT) == 0xbabeface) {
		printf("adreno: %u: firmware is running in the GMU: leaving its memory alone\n", step);
		return false;
	}
	put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	get(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET);
	for (int i = 0; i < 2; i++) {
		was[i] = get(&gmu, "dtcm", GMU_DTCM + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		put(&gmu, "dtcm", GMU_DTCM + 4 * i, pattern[i]);
	}
	for (int i = 0; i < 2; i++) {
		back[i] = get(&gmu, "dtcm", GMU_DTCM + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		put(&gmu, "dtcm", GMU_DTCM + 4 * i, was[i]);
	}
	printf("adreno: %u: the GMU's memory %s\n", step, back[0] == pattern[0] && back[1] == pattern[1] ?
	    "TAKES WHAT IS WRITTEN: its firmware can be loaded" : "does not hold what was written");
	return back[0] == pattern[0] && back[1] == pattern[1];
}

/* ---- memory the GPU block reaches ------------------------------------------------------------------- */

/*
 * Whatever in the GPU block reads or writes memory -- the GMU's processor, later the 3D core --
 * does it through the SMMU, which makes of the address it uses ("the GPU's address" below) a
 * physical one by walking page tables of ours, as a processor's MMU does: here always three
 * levels of 4K pages, 39 bits of address (dt: qcom,use-3-lvl-tables). The SMMU has seven such
 * translations ("contexts") and a table of which stream of requests -- 0 is the 3D core, 5 the
 * GMU (dt: iommus) -- goes through which. Formats and the order of programming: Linux
 * drivers/iommu/io-pgtable-arm.c and arm-smmu.c.
 */
#define PTE_TABLE               3ull
#define PTE_PAGE                3ull
#define PTE_CACHED              (1ull << 2)     /* memory attribute 1 of SMMU_MAIR0; without it 0, uncached */
#define PTE_UNPRIVILEGED        (1ull << 6)     /* the 3D core's accesses are; the GMU's are not */
#define PTE_SHARED              (2ull << 8)
#define PTE_SHARED_INNER        (3ull << 8)
#define PTE_ACCESSED            (1ull << 10)
#define PTE_NOT_GLOBAL          (1ull << 11)
#define PTE_ADDRESS             0x0000fffffffff000ull
#define PTE_GMU                 (PTE_SHARED | PTE_ACCESSED | PTE_NOT_GLOBAL)

static inline uint64_t
pte_gmu(void)
{
	return is_gen8() ? (PTE_SHARED_INNER | PTE_ACCESSED | PTE_NOT_GLOBAL) : PTE_GMU;
}

static inline uint64_t
pte_core(void)
{
	return pte_gmu() | PTE_UNPRIVILEGED;
}

#define SMMU_S2CR_FAULT         (2u << 16)
#define SMMU_SMR_VALID          (1u << 31)
#define SMMU_STREAM_MASK        0x400           /* dt: the second cell of every "iommus" of this SMMU */
#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 12) /* on; faults recorded, no interrupt */

static inline uint32_t
smmu_stream_mask(void)
{
	return is_gen8() ? 0u : SMMU_STREAM_MASK;
}

/* Push what this processor has written to a stretch of memory out of its cache, and forget it: the GPU block reads memory. */
static void
to_memory(vm_offset_t start, vm_size_t size)
{
	hakios_cache_flush(start, start + size);
	hakios_barrier();
}

#define SPACE_TABLES            2064            /* full 4 GiB VA (2048 L3 + 4 L2 + 1 L1 + margin) */

struct gpu_space {
	const char *name;
	uint32_t context;               /* which of the SMMU's */
	uint32_t control;               /* bits of its control register besides the usual */
	uint32_t table_count;
	uint64_t *root;
	struct {
		uint64_t phys;
		uint64_t *table;
		bool changed;           /* since it was last written out of this processor's cache (space_commit()) */
		uint16_t live;          /* live PTE count for L3 tables (0..512) */
		int16_t next_free;      /* intrusive freelist / retire-list link (-1 = end) */
	} tables[SPACE_TABLES];
	uint64_t *last_entry, *last_table;      /* the level 2 entry looked up last, and its table */
	uint32_t last_changed;                  /* the table an entry was written in last */
	int16_t free_head, retire_head;         /* recycled / TLBI-pending L3 table index lists (-1 = empty) */
	bool lists_inited;
};

static inline void
space_init_lists(struct gpu_space *space)
{
	if (!space->lists_inited) {
		space->free_head = -1;
		space->retire_head = -1;
		space->lists_inited = true;
	}
}

static uint64_t *
space_new_table(struct gpu_space *space)
{
	static vm_offset_t spare;
	static unsigned spare_left;
	uint64_t *table;

	space_init_lists(space);
	if (space->free_head >= 0) {
		int16_t idx = space->free_head;

		space->free_head = space->tables[idx].next_free;
		space->tables[idx].next_free = -1;
		space->tables[idx].live = 0;
		space->tables[idx].changed = true;
		return space->tables[idx].table;
	}
	if (space->table_count == SPACE_TABLES) {
		return NULL;
	}
	if (spare_left == 0) {
		if (kmem_alloc(kernel_map, &spare, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
		    KERN_SUCCESS) {
			return NULL;
		}
		spare_left = PAGE_SIZE / 4096;
	}
	table = (uint64_t *)(spare + PAGE_SIZE - 4096 * spare_left--);
	space->tables[space->table_count].phys = kvtophys((vm_offset_t)table);
	/*
	 * (zeroed in this processor's cache: memory under it holds whatever was there before. Once an entry leads here
	 * the SMMU reads that, so it goes out with the next commit even if nothing is ever written into it -- a mapping
	 * that fails at the level below leaves it so)
	 */
	space->tables[space->table_count].changed = true;
	space->tables[space->table_count].live = 0;
	space->tables[space->table_count].next_free = -1;
	space->tables[space->table_count++].table = table;
	return table;
}

static int32_t
space_find_table(const struct gpu_space *space, const uint64_t *table)
{
	if (space->table_count > 0 && space->last_changed < space->table_count &&
	    space->tables[space->last_changed].table == table) {
		return (int32_t)space->last_changed;
	}
	for (uint32_t i = space->table_count; i-- > 0;) {
		if (space->tables[i].table == table) {
			return (int32_t)i;
		}
	}
	return -1;
}

/* Reclaim retired L3 tables ONLY after SMMU TLBIASID + TLBSYNC has completed (or SMMU context is off). */
static void
space_reclaim_retired(struct gpu_space *space)
{
	space_init_lists(space);
	while (space->retire_head >= 0) {
		int16_t idx = space->retire_head;

		space->retire_head = space->tables[idx].next_free;
		bzero(space->tables[idx].table, 4096);
		to_memory((vm_offset_t)space->tables[idx].table, 4096);
		space->tables[idx].changed = false;
		space->tables[idx].live = 0;
		space->tables[idx].next_free = space->free_head;
		space->free_head = idx;
	}
}

/* The table an entry of a higher table leads to; made if the entry is empty. */
/* An entry of one of the tables has been written: that table is to go out to memory. */
static void
space_changed(struct gpu_space *space, const uint64_t *entry)
{
	if ((uintptr_t)entry - (uintptr_t)space->tables[space->last_changed].table < 4096) {
		space->tables[space->last_changed].changed = true;      /* page after page of one buffer */
		return;
	}
	for (uint32_t i = space->table_count; i-- > 0;) {
		if ((uintptr_t)entry - (uintptr_t)space->tables[i].table < 4096) {
			space->tables[i].changed = true;
			space->last_changed = i;
			return;
		}
	}
}

/* The SMMU reads the tables from memory, not from this processor's cache. */
static void
space_commit(struct gpu_space *space)
{
	for (uint32_t i = 0; i < space->table_count; i++) {
		if (space->tables[i].changed) {
			to_memory((vm_offset_t)space->tables[i].table, 4096);
			space->tables[i].changed = false;
		}
	}
}

static uint64_t *
space_next(struct gpu_space *space, uint64_t *entry, bool make)
{
	uint64_t *table;

	if (*entry & 1) {
		for (uint32_t i = 0; i < space->table_count; i++) {
			if (space->tables[i].phys == (*entry & PTE_ADDRESS)) {
				return space->tables[i].table;
			}
		}
		return NULL;
	}
	if (!make) {
		return NULL;
	}
	table = space_new_table(space);
	if (table != NULL) {
		*entry = kvtophys((vm_offset_t)table) | PTE_TABLE;
		space_changed(space, entry);
	}
	return table;
}

/* One 4K page; with phys and attributes 0, none there any more (an address without tables had none: none are made for it). */
static bool
space_map(struct gpu_space *space, uint64_t address, uint64_t phys, uint64_t attributes)
{
	bool unmap = phys == 0 && attributes == 0;
	uint64_t *level2, *level3, *l2_entry, *l3_pte;
	uint64_t old_pte, new_pte;
	int32_t l3_idx;

	if (address >> 39) {
		return false;
	}
	space_init_lists(space);
	if (space->root == NULL && (unmap || (space->root = space_new_table(space)) == NULL)) {
		return unmap;
	}
	level2 = space_next(space, &space->root[address >> 30 & 0x1ff], !unmap);
	if (level2 == NULL) {
		return unmap;
	}
	l2_entry = &level2[address >> 21 & 0x1ff];
	if (space->last_entry == l2_entry) {
		level3 = space->last_table;             /* page after page of one buffer: the same table */
	} else {
		level3 = space_next(space, l2_entry, !unmap);
		space->last_entry = l2_entry;
		space->last_table = level3;
	}
	if (level3 == NULL) {
		space->last_entry = NULL;
		return unmap;
	}
	l3_pte = &level3[address >> 12 & 0x1ff];
	old_pte = *l3_pte;
	new_pte = unmap ? 0 : phys | attributes | PTE_PAGE;
	*l3_pte = new_pte;
	space_changed(space, level3);
	l3_idx = space_find_table(space, level3);
	if (l3_idx >= 0) {
		if (old_pte == 0 && new_pte != 0) {
			space->tables[l3_idx].live++;
		} else if (old_pte != 0 && new_pte == 0) {
			if (space->tables[l3_idx].live > 0) {
				space->tables[l3_idx].live--;
			}
			if (space->tables[l3_idx].live == 0) {
				*l2_entry = 0;
				space_changed(space, l2_entry);
				if (space->last_entry == l2_entry || space->last_table == level3) {
					space->last_entry = NULL;
					space->last_table = NULL;
				}
				space->tables[l3_idx].next_free = space->retire_head;
				space->retire_head = (int16_t)l3_idx;
			}
		}
	}
	return true;
}

/* Memory of ours that the GPU block sees at an address of its own. */
struct gpu_block {
	uint64_t address;               /* the GPU's */
	uint32_t size;
	vm_offset_t memory;             /* ours */
};

static bool
block_new(struct gpu_space *space, struct gpu_block *block, uint64_t address, uint32_t size, uint64_t attributes)
{
	block->address = address;
	block->size = (size + 4095) & ~4095u;
	if (kmem_alloc(kernel_map, &block->memory, round_page(block->size), KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		block->memory = 0;
		block->size = 0;
		block->address = 0;
		return false;
	}
	for (uint32_t offset = 0; offset < block->size; offset += 4096) {
		if (!space_map(space, address + offset, kvtophys(block->memory + offset), attributes)) {
			for (uint32_t undo = 0; undo < offset; undo += 4096) {
				(void)space_map(space, address + undo, 0, 0);
			}
			space_commit(space);
			kmem_free(kernel_map, block->memory, round_page(block->size));
			block->memory = 0;
			block->size = 0;
			block->address = 0;
			return false;
		}
	}
	to_memory(block->memory, block->size);
	printf("adreno: %u: %s sees %#llx..%#llx in memory of ours (%#llx)\n", step, space->name, address,
	    address + block->size - 1, kvtophys(block->memory));
	return true;
}

static void
block_free(struct gpu_space *space, struct gpu_block *block)
{
	if (block->memory == 0) {
		block->size = 0;
		block->address = 0;
		return;
	}
	for (uint32_t offset = 0; offset < block->size; offset += 4096) {
		(void)space_map(space, block->address + offset, 0, 0);
	}
	space_commit(space);
	kmem_free(kernel_map, block->memory, round_page(block->size));
	block->memory = 0;
	block->size = 0;
	block->address = 0;
}

/*
 * A second view of a block without this processor's cache in between, for memory that both
 * sides write a word at a time. Only blocks of one page of ours: those are in one piece.
 */
static vm_offset_t
block_uncached(const struct gpu_block *block)
{
	uint64_t phys = kvtophys(block->memory);

	for (uint32_t offset = 0; offset < block->size; offset += 4096) {
		if (kvtophys(block->memory + offset) != phys + offset) {
			return 0;
		}
	}
	return ml_io_map_wcomb(phys, block->size);
}

static uint32_t
smmu_context(const struct gpu_space *space)
{
	return (smmu_pages + space->context) * smmu_page;
}

/* What a context has recorded of a request it could not serve. */
static bool
space_faulted(const struct gpu_space *space)
{
	uint32_t context = smmu_context(space), status = rd(smmu.base + context + SMMU_CB_FSR);

	if ((status & SMMU_FSR_ALL) == 0) {             /* bits 10:9 only tell the format of the syndrome */
		return false;
	}
	printf("adreno: %u: THE SMMU REFUSED %s: status %#x, address %#llx, syndrome %#x\n", step, space->name, status,
	    (uint64_t)rd(smmu.base + context + SMMU_CB_FAR + 4) << 32 | rd(smmu.base + context + SMMU_CB_FAR),
	    rd(smmu.base + context + SMMU_CB_FSYNR0));
	return true;
}

/*
 * One more stream through a context that is on. A match is taken only as the device tree has
 * it, a stream and the mask 0x400: one entry for streams 0 and 1 (mask 0x401) reads back 0.
 */
static bool
space_stream(struct gpu_space *space, uint32_t match, uint32_t stream)
{
	const uint32_t smr = SMMU_SMR_VALID | (smmu_stream_mask() << 16) | stream;

	put(&smmu, "s2cr", SMMU_S2CR(match), space->context);
	put(&smmu, "smr", SMMU_SMR(match), smr);
	if (get(&smmu, "smr", SMMU_SMR(match)) != smr ||
	    (get(&smmu, "s2cr", SMMU_S2CR(match)) & 0x300ff) != space->context) {
		printf("adreno: %u: the SMMU did not take what was written: stream %u is not going through context %u\n", step,
		    stream, space->context);
		return false;
	}
	return true;
}

/* Give a context our tables and send a stream through it; `match` is the entry of the stream table to use. */
static bool
space_on(struct gpu_space *space, uint32_t match, uint32_t stream)
{
	uint32_t context = smmu_context(space);
	uint64_t root = space->tables[0].phys | (uint64_t)space->context << 48;        /* tagged with the context's number */
	const uint32_t smr = SMMU_SMR_VALID | (smmu_stream_mask() << 16) | stream;
	const uint32_t tcr2 = is_gen8() ? SMMU_TCR2_PA((rd(smmu.base + SMMU_IDR2) >> 4) & 7u) : SMMU_TCR2;

	for (uint32_t i = 0; i < space->table_count; i++) {
		to_memory((vm_offset_t)space->tables[i].table, 4096);
	}
	put(&smmu, "cb sctlr", context + SMMU_CB_SCTLR, 0);
	put(&smmu, "cba2r", smmu_page + SMMU_CBA2R(space->context), SMMU_CBA2R_64_BIT);
	put(&smmu, "cbar", smmu_page + SMMU_CBAR(space->context), SMMU_CBAR_STAGE_1);
	if (is_gen8()) {
		put(&smmu, "cb actlr", context + SMMU_CB_ACTLR, SMMU_ACTLR_QSMMU500_GPU);
	}
	put(&smmu, "cb tcr2", context + SMMU_CB_TCR2, tcr2);
	put(&smmu, "cb tcr", context + SMMU_CB_TCR, SMMU_TCR_39_BITS);
	put(&smmu, "cb ttbr0, low", context + SMMU_CB_TTBR0, (uint32_t)root);
	put(&smmu, "cb ttbr0, high", context + SMMU_CB_TTBR0 + 4, (uint32_t)(root >> 32));
	put(&smmu, "cb ttbr1, low", context + SMMU_CB_TTBR1, 0);
	put(&smmu, "cb ttbr1, high", context + SMMU_CB_TTBR1 + 4, 0);
	put(&smmu, "cb mair0", context + SMMU_CB_MAIR0, SMMU_MAIR0);
	put(&smmu, "cb mair1", context + SMMU_CB_MAIR1, 0);
	put(&smmu, "cb fsr", context + SMMU_CB_FSR, SMMU_FSR_ALL);
	put(&smmu, "cb tlbiasid", context + SMMU_CB_TLBIASID, space->context);
	put(&smmu, "cb tlbsync", context + SMMU_CB_TLBSYNC, 1);
	if (!wait_for(&smmu, context + SMMU_CB_TLBSTATUS, 1, 0, 100)) {
		printf("adreno: %u: the SMMU does not finish forgetting old translations (%#x)\n", step,
		    rd(smmu.base + context + SMMU_CB_TLBSTATUS));
		return false;
	}
	put(&smmu, "cb sctlr", context + SMMU_CB_SCTLR, SMMU_SCTLR_ON | space->control);
	put(&smmu, "s2cr", SMMU_S2CR(match), space->context);
	put(&smmu, "smr", SMMU_SMR(match), smr);

	/* the global ones are the hypervisor's to grant: see what it made of them */
	if (get(&smmu, "smr", SMMU_SMR(match)) != smr ||
	    (get(&smmu, "s2cr", SMMU_S2CR(match)) & 0x300ff) != space->context ||
	    (get(&smmu, "cbar", smmu_page + SMMU_CBAR(space->context)) & 0x30000) != (SMMU_CBAR_STAGE_1 & 0x30000) ||
	    !(get(&smmu, "cb sctlr", context + SMMU_CB_SCTLR) & 1) ||
	    get(&smmu, "cb ttbr0, low", context + SMMU_CB_TTBR0) != (uint32_t)root ||
	    get(&smmu, "cb ttbr0, high", context + SMMU_CB_TTBR0 + 4) != (uint32_t)(root >> 32)) {
		printf("adreno: %u: the SMMU did not take what was written: stream %u is not going through context %u\n", step,
		    stream, space->context);
		return false;
	}
	get(&smmu, "cb tcr", context + SMMU_CB_TCR);
	get(&smmu, "cba2r", smmu_page + SMMU_CBA2R(space->context));
	get(&smmu, "cb tcr2", context + SMMU_CB_TCR2);
	get(&smmu, "cb fsr", context + SMMU_CB_FSR);
	get(&smmu, "sgfsr", SMMU_SGFSR);
	return true;
}

/* A stream goes nowhere again, and its context translates nothing. */
static void
space_off(struct gpu_space *space, uint32_t match)
{
	put(&smmu, "smr", SMMU_SMR(match), 0);
	put(&smmu, "s2cr", SMMU_S2CR(match), SMMU_S2CR_FAULT);
	put(&smmu, "cb sctlr", smmu_context(space) + SMMU_CB_SCTLR, 0);
}

/* ---- step 11: TrustZone -------------------------------------------------------------------------------- */

/*
 * The 3D core comes out of reset in "secure" mode, and on a phone only TrustZone lets it out: it
 * does when handed the vendor's signed zap shader to authenticate (a6xx_gpu.c: a6xx_hw_init;
 * qcom_scm.c: qcom_scm_pas_*; the GPU is image 13). Whether it will do that for this kernel
 * decides whether there can be a GPU at all. Questions that pass no memory show whether it
 * listens: the one Linux asks before anything else (is the call "is this call available"
 * available), whether the calls that authenticate an image are, and which images it says it
 * "supports". The last is asked of the GPU's and, for comparison, of images this phone is known
 * to start that way (dt: qcom,pas-id of the audio, modem and video firmware): no GPU driver asks
 * it, Linux's or the vendor's, so what the answer for the GPU means is not known beforehand.
 * A call is an SMC, which the hypervisor passes on; convention: qcom_scm-smc.c.
 */
#define PAS_GPU                 13

static int32_t
scm4(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third,
    uint64_t fourth, uint64_t *answer)
{
	int result;

	printf("adreno: %u: about to ask TrustZone %s: smc %#llx, arguments %#llx, %#llx, %#llx, %#llx\n", step, what, function,
	    first, second, third, fourth);
	snprintf(last_write, sizeof(last_write), "step %u asked TrustZone %#llx(%#llx, %#llx)", step, function, first, second);
	hold(true);
	result = hakios_scm_call4(function, arguments, first, second, third, fourth, answer);
	if (result == SCM_GAVE_UP) {
		printf("adreno: %u: TrustZone keeps saying the call was interrupted\n", step);
		return -1;
	}
	printf("adreno: %u: TrustZone returns %d, answer %#llx\n", step, result, *answer);
	return result;
}

/* One call. What TrustZone returns: 0 or an error of its own, and a word of answer. */
static int32_t
scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third,
    uint64_t *answer)
{
	int result;

	printf("adreno: %u: about to ask TrustZone %s: smc %#llx, arguments %#llx, %#llx, %#llx\n", step, what, function, first,
	    second, third);
	snprintf(last_write, sizeof(last_write), "step %u asked TrustZone %#llx(%#llx, %#llx)", step, function, first, second);
	hold(true);
	result = hakios_scm_call(function, arguments, first, second, third, answer);
	if (result == SCM_GAVE_UP) {
		printf("adreno: %u: TrustZone keeps saying the call was interrupted\n", step);
		return -1;
	}
	printf("adreno: %u: TrustZone returns %d, answer %#llx\n", step, result, *answer);
	return result;
}

static bool
step_trustzone(void)
{
	static const struct {
		const char *name;
		uint32_t id;
	} images[] = { { "audio", 1 }, { "modem", 4 }, { "video", 9 }, { "GPU zap shader", PAS_GPU } };
	uint64_t answer = 0, how = SCM_FAST | SCM_64 | SCM_SIP;
	uint32_t fast[4] = { 0 }, slow[4] = { 0 };

	announce("ask TrustZone what Linux asks it first: is the call \"is this call available\" available");
	if (scm("whether it can be asked", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE, SCM_SIP | SCM_IS_CALL_AVAILABLE, 0,
	    0, &answer) != 0 || answer != 1) {
		how = SCM_FAST | SCM_SIP;       /* the same with 32-bit arguments, Linux's second try */
		if (scm("the same, the 32-bit way", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE, SCM_SIP | SCM_IS_CALL_AVAILABLE,
		    0, 0, &answer) != 0 || answer != 1) {
			printf("adreno: %u: TrustZone does not answer the way it answers Linux\n", step);
			return false;
		}
	}

	announce("ask TrustZone whether it has the calls that authenticate a firmware image");
	scm("for the call that takes an image's signature", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE,
	    SCM_SIP | SCM_PAS_INIT_IMAGE, 0, 0, &answer);
	scm("for the call that authenticates and starts an image", how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE,
	    SCM_SIP | SCM_PAS_AUTH_AND_RESET, 0, 0, &answer);

	announce("ask TrustZone which images it \"supports\": three this phone starts through it, and the GPU's; each asked "
	    "both ways, at once and (as Linux does) as a call that may be preempted");
	for (unsigned i = 0; i < 4; i++) {
		answer = 0;
		fast[i] = scm(images[i].name, how | SCM_PAS_IS_SUPPORTED, SCM_ONE_VALUE, images[i].id, 0, 0, &answer) == 0 && answer;
		answer = 0;
		slow[i] = scm(images[i].name, (how & ~SCM_FAST) | SCM_PAS_IS_SUPPORTED, SCM_ONE_VALUE, images[i].id, 0,
		    0, &answer) == 0 && answer;
	}
	printf("adreno: %u: \"supported\", asked at once / as Linux asks: audio %u/%u, modem %u/%u, video %u/%u, GPU %u/%u\n",
	    step, fast[0], slow[0], fast[1], slow[1], fast[2], slow[2], fast[3], slow[3]);
	printf("adreno: %u: %s\n", step, fast[3] || slow[3] ? "TrustZone lists the GPU's zap shader" :
	    fast[0] || slow[0] || fast[1] || slow[1] || fast[2] || slow[2] ?
	    "TrustZone lists others but not the GPU's: step 12 will show whether that matters" :
	    "TrustZone lists none, not even those the phone starts: this question tells nothing here");
	return true;
}

/* ---- step 12: the zap shader's signature ----------------------------------------------------------------- */

/*
 * A file of the small image that travels with the kernel -- userland/build.sh puts what is in
 * fw-gpu/ into its directory fw/ -- found in the memory of the RAM disk itself: at this point of
 * the start that image is the root if there is no system image, and not mounted at all if there
 * is one (it is /dev/md1 then; see userland/src/stage0.c).
 */
static bool image_asked_quietly;        /* image_file() says nothing: is the file there at all */

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
static const uint8_t *
image_file(const char *directory, const char *name, uint64_t *size)
{
	int disk = -1;
	const uint8_t *data = hakios_image_file(directory, name, size, &disk);  /* (board/image.c) */

	if (data != NULL) {
		if (!image_asked_quietly) {
			printf("adreno: %u: %s/%s: %llu bytes in the image of /dev/md%d\n", step, directory, name, *size, disk);
		}
		return data;
	}
	if (!image_asked_quietly) {
		printf("adreno: %u: no %s/%s in the small image: put the phone's /vendor/firmware/%s into fw-gpu/ and run "
		    "userland/build.sh\n", step, directory, name, name);
	}
	return NULL;
}

/*
 * The first of the three calls with which Linux has a zap shader loaded (mdt_loader.c:
 * qcom_mdt_pas_init, qcom_scm.c: qcom_scm_pas_init_image): TrustZone is given the image's header --
 * the ELF header and the block of hashes and certificates, which is all of the file a660_zap.mdt
 * -- and checks the signature. Nothing of the GPU is involved, so it can be asked now. The other
 * two (where the image will be, and "authenticate and start") need the 3D core powered.
 *
 * The header goes in memory of ours, page-aligned and in one piece. Qualcomm's note at that
 * call says that for these calls the hypervisor itself arranges TrustZone's access to the memory
 * ("creates SHM bridges on behalf of Linux"), and that TrustZone protects the memory while it
 * works: so it is not touched again here, and never freed.
 */
struct elf32_phdr_qcom {
	uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align;
};

static bool
gen8_zap_is_hash_segment(const struct elf32_phdr_qcom *ph)
{
	return ((ph->flags >> 24) & 7u) == 2u;
}

static bool
gen8_zap_is_load_segment(const struct elf32_phdr_qcom *ph)
{
	return !gen8_zap_is_hash_segment(ph) && ph->type == 1u && ph->memsz > 0;
}

/* Parse unified ELF32 MBN zap image (`gen80200_zap.mbn`), reconstructing metadata = PHDR[0] || hash segment. */
static bool
gen8_zap_parse(const uint8_t *file, uint64_t size, uint64_t *meta_pa_out, uint32_t *min_paddr_out, uint32_t *setup_size_out)
{
	uint32_t phoff = 0, hdr_end = 0, hash_off = 0, hash_sz = 0;
	uint16_t phentsize = 0, phnum = 0;
	uint64_t min_paddr = UINT64_MAX, max_end = 0;
	bool found_hash = false, found_load = false;

	if (file == NULL || size < 52u || memcmp(file, "\177ELF\1", 5) != 0) {
		printf("adreno: %u: that is not a 32-bit ELF MBN (%llu bytes)\n", step, size);
		return false;
	}
	memcpy(&phoff, file + 28, sizeof(phoff));
	memcpy(&phentsize, file + 42, sizeof(phentsize));
	memcpy(&phnum, file + 44, sizeof(phnum));
	if (phentsize != 32u || phnum < 2u || phnum > 32u ||
	    (uint64_t)phoff + (uint64_t)phnum * 32u > size) {
		printf("adreno: %u: invalid MBN program header table (off %#x, ent %u, num %u, size %llu)\n", step, phoff,
		    phentsize, phnum, size);
		return false;
	}
	for (uint16_t i = 0; i < phnum; i++) {
		struct elf32_phdr_qcom ph;

		memcpy(&ph, file + phoff + (uint64_t)i * 32u, sizeof(ph));
		if (i == 0) {
			hdr_end = ph.filesz != 0 ? ph.filesz : (uint32_t)(phoff + (uint32_t)phnum * 32u);
			if (ph.offset != 0 || hdr_end < (uint32_t)(phoff + (uint32_t)phnum * 32u) || (uint64_t)hdr_end > size) {
				printf("adreno: %u: invalid MBN PHDR[0] (off %#x, filesz %#x)\n", step, ph.offset, hdr_end);
				return false;
			}
		}
		if (gen8_zap_is_hash_segment(&ph)) {
			if (found_hash || ph.filesz == 0 || (uint64_t)ph.offset + ph.filesz > size) {
				printf("adreno: %u: invalid MBN hash segment (off %#x, sz %#x)\n", step, ph.offset, ph.filesz);
				return false;
			}
			hash_off = ph.offset;
			hash_sz = ph.filesz;
			found_hash = true;
		} else if (gen8_zap_is_load_segment(&ph)) {
			if (ph.filesz > ph.memsz || (uint64_t)ph.offset + ph.filesz > size ||
			    (uint64_t)ph.paddr + ph.memsz > 0x100000000ull) {
				printf("adreno: %u: invalid MBN PT_LOAD segment %u\n", step, i);
				return false;
			}
			if (ph.paddr < min_paddr) {
				min_paddr = ph.paddr;
			}
			if ((uint64_t)ph.paddr + ph.memsz > max_end) {
				max_end = (uint64_t)ph.paddr + ph.memsz;
			}
			found_load = true;
		}
	}
	if (!found_hash || !found_load || (uint64_t)hdr_end + hash_sz > PAGE_SIZE || max_end <= min_paddr) {
		printf("adreno: %u: MBN missing hash/load or metadata exceeds page (%u + %u)\n", step, hdr_end, hash_sz);
		return false;
	}
	{
		uint64_t span = max_end - min_paddr;
		uint64_t aligned = (span + 4095ull) & ~4095ull;

		if (aligned == 0 || aligned > UINT32_MAX ||
		    (gpu_profile != NULL && gpu_profile->zap_size != 0 && aligned > gpu_profile->zap_size)) {
			printf("adreno: %u: MBN load span %#llx exceeds zap carveout %#x\n", step, aligned,
			    gpu_profile ? gpu_profile->zap_size : 0);
			return false;
		}
		if (min_paddr_out != NULL) {
			*min_paddr_out = (uint32_t)min_paddr;
		}
		if (setup_size_out != NULL) {
			*setup_size_out = (uint32_t)aligned;
		}
	}
	if (meta_pa_out != NULL) {
		vm_offset_t page = 0;

		if (kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
		    KERN_SUCCESS) {
			printf("adreno: %u: no memory for MBN metadata\n", step);
			return false;
		}
		memcpy((void *)page, file, hdr_end);
		memcpy((void *)(page + hdr_end), file + hash_off, hash_sz);
		to_memory(page, PAGE_SIZE);
		*meta_pa_out = kvtophys(page);
	}
	return true;
}

/* The zap shader's header in a page of ours, as TrustZone wants it; where that page is in physical memory. */
static bool
zap_header(uint64_t *phys)
{
	const uint8_t *header;
	vm_offset_t page = 0;
	uint64_t size = 0;
	uint32_t segments, hashes;

	if (is_gen8()) {
		header = image_file(gpu_profile ? gpu_profile->firmware_directory : "fw", "gen80200_zap.mbn", &size);
		if (header == NULL) {
			return false;
		}
		return gen8_zap_parse(header, size, phys, NULL, NULL);
	}

	header = image_file(gpu_profile ? gpu_profile->firmware_directory : "fw", "a660_zap.mdt", &size);
	if (header == NULL) {
		return false;
	}
	/* a 32-bit ELF: the count of segments at 44, the table of them at 52, 32 bytes each, the file size of one at +16 */
	if (size < 52 + 2 * 32 || size > PAGE_SIZE) {
		printf("adreno: %u: that is not such a header (%llu bytes)\n", step, size);
		return false;
	}
	segments = header[44] | header[45] << 8;
	if (memcmp(header, "\177ELF\1", 5) != 0 || segments < 2) {
		printf("adreno: %u: that is not such a header (%02x %02x %02x %02x, %u segments)\n", step, header[0], header[1],
		    header[2], header[3], segments);
		return false;
	}
	memcpy(&hashes, header + 52 + 32 + 16, sizeof(hashes));
	printf("adreno: %u: an ELF header of %u segments, %u bytes with its table, then %llu bytes; by the table, %u of hashes\n",
	    step, segments, 52 + 32 * segments, size - (52 + 32 * segments), hashes);
	if (52 + 32 * segments + (uint64_t)hashes != size) {
		printf("adreno: %u: the file is not the header followed by the hashes alone: not what TrustZone takes\n", step);
		return false;
	}
	if (kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("adreno: %u: no memory\n", step);
		return false;
	}
	memcpy((void *)page, header, size);
	to_memory(page, PAGE_SIZE);             /* TrustZone reads memory, not this processor's cache */
	*phys = kvtophys(page);
	return true;
}

static bool
step_zap_signature(void)
{
	uint64_t header = 0, answer = ~0ull;
	int32_t result;

	announce("find the zap shader's header, fw/a660_zap.mdt, in the small image that came with the kernel");
	if (!zap_header(&header)) {
		return false;
	}
	announce("hand the header to TrustZone to check its signature (image 13); a call that may be preempted, as Linux's is");
	result = scm("to take the zap shader's signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_GPU,
	    header, 0, &answer);
	if (result == 0 && answer == 0) {
		printf("adreno: %u: TRUSTZONE ACCEPTS THE ZAP SHADER'S SIGNATURE FROM THIS KERNEL\n", step);
		return true;
	}
	printf("adreno: %u: TrustZone does not take it: the call returns %d, its answer is %#llx\n", step, result, answer);
	return false;
}

/* ---- step 13: memory for the GMU ------------------------------------------------------------------------ */

/*
 * The GMU is a Cortex-M3 with 16K of code memory and 16K of data memory of its own (written
 * through registers, step 10); the rest of its firmware and everything it shares with us it
 * reaches through the SMMU, at addresses the firmware file names: a file of blocks, each "this
 * goes at address A" or, with no data, "I need N bytes at address A" (vendor's
 * adreno_a6xx_gmu.c: a6xx_gmu_parse_fw, a6xx_gmu_load_fw). Besides those, where the vendor's
 * driver puts them: 16K for the firmware's log and a page for the table and queues of the
 * message protocol ("HFI").
 */
#define GMU_ITCM_ADDRESS        0x00000000u
#define GMU_DTCM_ADDRESS        0x10004000u     /* a6xx_gmu_fw_load: the 650 family's */
#define GMU_TCM_SIZE            0x4000u
#define GMU_LOG_ADDRESS         0x60002000u     /* after the two pages the firmware asks for at 0x60000000 */
#define GMU_LOG_SIZE            0x4000u
#define GMU_HFI_ADDRESS         0x60006000u
#define GMU_HFI_ADDRESS_GEN8    0x60004000u
#define GMU_HFI_SIZE_GEN8       0x4000u
#define GMU_LOG_ADDRESS_GEN8    0x60008000u
#define GMU_LOG_SIZE_GEN8       0x10000u
#define GMU_VRB_ADDRESS_GEN8    0x60018000u
#define GMU_VRB_SIZE_GEN8       0x1000u
#define GMU_DATA_TYPE_GEN8      0xefbeaddeu
#define GMU_STREAM              5
#define GMU_MATCH               1               /* entry of the stream table; 0 is kept for the 3D core */

struct gmu_firmware_block {
	uint32_t address, size, type, value;
};
#define GMU_FIRMWARE_NEEDS      1               /* types of blocks without data: memory wanted, value = bytes */
#define GMU_FIRMWARE_NEEDS_KEPT 7

static struct gpu_space gmu_space = { .name = "the GMU", .context = 1, .free_head = -1, .retire_head = -1, .lists_inited = true };
static struct gpu_block gmu_blocks[12], gmu_log, gmu_hfi, gmu_vrb;
static unsigned gmu_block_count;
static const uint8_t *gmu_firmware;
static uint64_t gmu_firmware_size;
static bool gmu_space_is_on, gmu_runs, gmu_talks, core_is_on, rsc_awake, cx_off;
static void gmu_post_mortem(void);

static bool
in_tcm(uint32_t address)
{
	return address - GMU_ITCM_ADDRESS < GMU_TCM_SIZE || address - GMU_DTCM_ADDRESS < GMU_TCM_SIZE;
}

static bool
ranges_overlap(uint64_t a, uint64_t asz, uint64_t b, uint64_t bsz)
{
	return a < b + bsz && b < a + asz;
}

static bool
step_gmu_space(void)
{
	const char *fw_name = is_gen8() ? "gen80200_gmu.bin" : "a660_gmu.bin";

	if (!cx_ready()) {
		return false;
	}
	announce("find the GMU's firmware in the small image, and make the memory it asks for");
	gmu_firmware = image_file(gpu_profile ? gpu_profile->firmware_directory : "fw", fw_name, &gmu_firmware_size);
	if (gmu_firmware == NULL) {
		return false;
	}
	gmu_block_count = 0;
	for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= gmu_firmware_size;) {
		struct gmu_firmware_block block;

		memcpy(&block, gmu_firmware + at, sizeof(block));
		if ((uint64_t)block.size > gmu_firmware_size - at - sizeof(block)) {
			printf("adreno: %u: the file ends inside a block\n", step);
			return false;
		}
		at += sizeof(block) + block.size;
		if (block.size != 0 || (block.type != GMU_FIRMWARE_NEEDS && block.type != GMU_FIRMWARE_NEEDS_KEPT) ||
		    in_tcm(block.address)) {
			continue;
		}
		if (is_gen8()) {
			uint64_t aligned = ((uint64_t)block.value + 4095ull) & ~4095ull;

			if (block.value == 0 || block.value > 0x100000u || (block.address & 4095u) != 0 ||
			    (uint64_t)block.address + aligned > 0x100000000ull) {
				printf("adreno: %u: invalid Gen8 GMU prealloc %#x bytes at %#x\n", step, block.value, block.address);
				return false;
			}
			if (ranges_overlap(block.address, aligned, GMU_HFI_ADDRESS_GEN8, GMU_HFI_SIZE_GEN8) ||
			    ranges_overlap(block.address, aligned, GMU_LOG_ADDRESS_GEN8, GMU_LOG_SIZE_GEN8) ||
			    ranges_overlap(block.address, aligned, GMU_VRB_ADDRESS_GEN8, GMU_VRB_SIZE_GEN8)) {
				printf("adreno: %u: Gen8 GMU prealloc %#x+%#llx overlaps HFI/log/VRB\n", step, block.address, aligned);
				return false;
			}
			for (unsigned i = 0; i < gmu_block_count; i++) {
				if (ranges_overlap(block.address, aligned, gmu_blocks[i].address, gmu_blocks[i].size)) {
					printf("adreno: %u: Gen8 GMU prealloc %#x+%#llx overlaps block %u\n", step, block.address,
					    aligned, i);
					return false;
				}
			}
		}
		if (gmu_block_count == sizeof(gmu_blocks) / sizeof(gmu_blocks[0]) || (block.address & 4095) ||
		    block.value > 0x100000 || !block_new(&gmu_space, &gmu_blocks[gmu_block_count++], block.address, block.value,
		    pte_gmu())) {
			printf("adreno: %u: cannot make %#x bytes at %#x for the firmware\n", step, block.value, block.address);
			return false;
		}
	}
	if (is_gen8()) {
		if (!block_new(&gmu_space, &gmu_hfi, GMU_HFI_ADDRESS_GEN8, GMU_HFI_SIZE_GEN8, pte_gmu()) ||
		    !block_new(&gmu_space, &gmu_log, GMU_LOG_ADDRESS_GEN8, GMU_LOG_SIZE_GEN8, pte_gmu()) ||
		    !block_new(&gmu_space, &gmu_vrb, GMU_VRB_ADDRESS_GEN8, GMU_VRB_SIZE_GEN8, pte_gmu())) {
			return false;
		}
	} else {
		if (!block_new(&gmu_space, &gmu_log, GMU_LOG_ADDRESS, GMU_LOG_SIZE, PTE_GMU) ||
		    !block_new(&gmu_space, &gmu_hfi, GMU_HFI_ADDRESS, PAGE_SIZE, PTE_GMU)) {
			return false;
		}
	}

	announce("give the SMMU's context 1 these tables and send the GMU's requests (stream 5) through it: the first "
	    "writes to the SMMU, the global ones (cbar, cba2r, s2cr, smr) through the hypervisor");
	if (!smmu_layout()) {
		return false;
	}
	gmu_space_is_on = true;         /* whatever of it has been written by the time something fails is taken back */
	return space_on(&gmu_space, GMU_MATCH, GMU_STREAM);
}

/* ---- step 14: the GMU's firmware ----------------------------------------------------------------------- */

#define GMU_ITCM                GMU_WORD(0x0c00)

static bool
step_gmu_firmware(void)
{
	uint32_t wrong = 0;

	if (!cx_ready() || gmu_firmware == NULL) {
		return false;
	}
	if (is_gen8()) {
		announce("load the Gen8 GMU firmware into ITCM/DTCM MMIO and ICACHE DDR");
		g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 1);
		for (int pass = 0; pass < 2; pass++) {
			for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= gmu_firmware_size;) {
				struct gmu_firmware_block block;
				const uint8_t *data = gmu_firmware + at + sizeof(block);

				memcpy(&block, gmu_firmware + at, sizeof(block));
				if ((uint64_t)block.size > gmu_firmware_size - at - sizeof(block)) {
					return false;
				}
				at += sizeof(block) + block.size;
				if (block.size == 0 || block.type != GMU_DATA_TYPE_GEN8) {
					continue;       /* skip version/metadata tags (e.g. unaligned 1B/2B tags) */
				}
				if (in_tcm(block.address) && (uint64_t)block.address + block.size <= 0x100000000ull &&
				    in_tcm(block.address + block.size - 1)) {
					uint32_t base_word;

					if ((block.address & 3u) != 0 || (block.size & 3u) != 0) {
						printf("adreno: %u: unaligned Gen8 TCM block %#x+%#x\n", step, block.address, block.size);
						return false;
					}
					base_word = block.address < GMU_DTCM_ADDRESS ?
					    G8_GMU_ITCM_WORD + ((block.address - GMU_ITCM_ADDRESS) >> 2) :
					    G8_GMU_DTCM_WORD + ((block.address - GMU_DTCM_ADDRESS) >> 2);
					for (uint32_t offset = 0; offset + 4u <= block.size; offset += 4u) {
						uint32_t word = 0, reg_off = 0;

						if (!g8_gmu_off(base_word + (offset >> 2), &reg_off)) {
							return false;
						}
						memcpy(&word, data + offset, sizeof(word));
						if (pass == 0) {
							wr(gmu.base + reg_off, word);
						} else if (rd(gmu.base + reg_off) != word) {
							wrong++;
						}
					}
					continue;
				}
				for (unsigned i = 0; pass == 0 && i <= gmu_block_count; i++) {
					if (i == gmu_block_count) {
						printf("adreno: %u: Gen8 firmware has %#x bytes for %#x with no prealloc\n", step,
						    block.size, block.address);
						return false;
					}
					if (block.address >= gmu_blocks[i].address &&
					    (uint64_t)block.address + block.size <= gmu_blocks[i].address + gmu_blocks[i].size) {
						memcpy((void *)(gmu_blocks[i].memory + (block.address - gmu_blocks[i].address)), data,
						    block.size);
						to_memory(gmu_blocks[i].memory, gmu_blocks[i].size);
						break;
					}
				}
			}
		}
		hakios_barrier();
		if (wrong != 0) {
			printf("adreno: %u: %u Gen8 TCM words did not read back as written\n", step, wrong);
			return false;
		}
		printf("adreno: %u: GEN8 GMU FIRMWARE LOADED\n", step);
		return true;
	}
	announce("load the GMU's firmware: its first 16K of code and of data through the GMU's registers (its block "
	    "+ 0x3000 and + 0x7000), the rest into the memory just made");
	put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	for (int pass = 0; pass < 2; pass++) {
		for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= gmu_firmware_size;) {
			struct gmu_firmware_block block;
			const uint8_t *data = gmu_firmware + at + sizeof(block);

			memcpy(&block, gmu_firmware + at, sizeof(block));
			at += sizeof(block) + block.size;
			if (block.size == 0) {
				continue;
			}
			/* the end is worked out in 64 bits: a block whose address and size wrap past 4 GB is not "inside the TCM" and is not written */
			if (in_tcm(block.address) && (uint64_t)block.address + block.size <= 0x100000000ull &&
			    in_tcm(block.address + block.size - 1)) {
				uint32_t registers = block.address < GMU_DTCM_ADDRESS ? GMU_ITCM + block.address - GMU_ITCM_ADDRESS :
				    GMU_DTCM + block.address - GMU_DTCM_ADDRESS;

				for (uint32_t offset = 0; offset + 4 <= block.size; offset += 4) {
					uint32_t word;

					memcpy(&word, data + offset, sizeof(word));
					if (pass == 0) {
						wr(gmu.base + registers + offset, word);
					} else if (rd(gmu.base + registers + offset) != word) {
						wrong++;
					}
				}
				if (pass == 1) {
					printf("adreno: %u: %#x bytes at the GMU's %#x, through its registers\n", step, block.size,
					    block.address);
				}
				continue;
			}
			for (unsigned i = 0; pass == 0 && i <= gmu_block_count; i++) {
				if (i == gmu_block_count) {
					printf("adreno: %u: the firmware has %#x bytes for %#x, where it asked for no memory\n", step,
					    block.size, block.address);
					return false;
				}
				/* (64-bit sum: with 32 bits a block that wraps would pass and the copy would run past the block's memory) */
				if (block.address >= gmu_blocks[i].address &&
				    (uint64_t)block.address + block.size <= gmu_blocks[i].address + gmu_blocks[i].size) {
					memcpy((void *)(gmu_blocks[i].memory + (block.address - gmu_blocks[i].address)), data, block.size);
					to_memory(gmu_blocks[i].memory, gmu_blocks[i].size);
					printf("adreno: %u: %#x bytes at the GMU's %#x, in memory\n", step, block.size, block.address);
					break;
				}
			}
		}
	}
	snprintf(last_write, sizeof(last_write), "step %u wrote the GMU's firmware into its code and data memory", step);
	if (wrong) {
		printf("adreno: %u: %u words of the GMU's own memory do not read back as written\n", step, wrong);
		return false;
	}
	printf("adreno: %u: THE GMU'S FIRMWARE IS LOADED; its versions, read back from the GMU: core %#x, power %#x, HFI %#x\n",
	    step, rd(gmu.base + GMU_DTCM_VERSIONS), rd(gmu.base + GMU_DTCM_VERSIONS + 8), rd(gmu.base + GMU_DTCM_VERSIONS + 16));
	return true;
}

/* ---- step 15: start the GMU ---------------------------------------------------------------------------- */

#define GMU_ICACHE_CONFIG       GMU_WORD(0x4c00)
#define GMU_DCACHE_CONFIG       GMU_WORD(0x4c01)
#define GMU_SYS_BUS_CONFIG      GMU_WORD(0x4c0f)
#define GMU_PWR_COL_INTER_FRAME_CTRL GMU_WORD(0x50c0)
#define GMU_RPMH_CTRL           GMU_WORD(0x50e8)
#define GMU_RPMH_CTRL_ALL       0xf11           /* the RPMh interface, and every vote the firmware may cast */
#define GMU_CX_FAL_INTF         GMU_WORD(0x50f0)
#define GMU_CX_FALNEXT_INTF     GMU_WORD(0x50f1)
#define GMU_PWR_COL_CP_MSG      GMU_WORD(0x5100)        /* at start: where the log is, and its pages - 1 */
#define GMU_PWR_COL_CP_RESP     GMU_WORD(0x5101)        /* ... and how far it was written before */
#define GMU_HFI_SFR_ADDR        GMU_WORD(0x5182)        /* at start: which GPU this is */
#define GMU_HFI_QTBL_INFO       GMU_WORD(0x5184)
#define GMU_HFI_QTBL_ADDR       GMU_WORD(0x5185)
#define GMU_HFI_CTRL_INIT       GMU_WORD(0x5186)
#define GMU_GMU2HOST_INTR_CLR   GMU_WORD(0x5191)
#define GMU_GMU2HOST_INTR_INFO  GMU_WORD(0x5192)        /* bit 0: a message for us; bit 31: the 3D core is ours */
#define GMU_HOST2GMU_INTR_SET   GMU_WORD(0x5194)        /* bit 0: a message for the GMU; bit 30, 31: see step 17 */
#define GMU_RSCC_CONTROL_REQ    GMU_WORD(0x9307)
#define GMU_AO_AHB_FENCE_CTRL   GMU_WORD(0x9310)
#define GMU_AHB_FENCE_RANGE_0   GMU_WORD(0x9311)
#define GMU_CHIP                (gpu_profile ? adreno642_gmu_chip_id(gpu_profile->chip_id) : 0x06035000)
#define GMU_STARTED_MASK        0x1ff           /* of fw_init_result, for firmware newer than core 0x20010004 */
#define GMU_STARTED             0x100
#define GMU_FAILED              0xe00

/* The table at the head of the HFI page and the three queues after it, as the vendor's driver lays them out. */
struct hfi_queue {
	uint32_t status, start, type, words, message_words, unused[5], read, write;
};
struct hfi_table {
	uint32_t version, words, first_queue, queue_words, queues, active_queues;
	struct hfi_queue queue[17];
};
#define HFI_QUEUES              3               /* 0: ours to the GMU; 1: its answers; 2: its debugging messages */
#define HFI_QUEUE_WORDS         1024
#define HFI_QUEUE_AT(n)         (((uint32_t)sizeof(struct hfi_table) + 15) / 16 * 16 + 4096 * (n))

static volatile struct hfi_table *hfi;  /* the uncached view */

/*
 * Everything the vendor's driver writes before it lets the processor go (a6xx_gmu_register_config,
 * a6xx_gmu_power_config), in its order; then out of reset (a6xx_gmu_device_start).
 */
static bool
gen8_rscc_wakeup(bool *woke_out)
{
	if (woke_out != NULL) {
		*woke_out = false;
	}
	if (!(rd(rscc.base + G8_RSCC_STATUS0_DRV0) & G8_RSCC_ASLEEP)) {
		return true;
	}
	g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 2);
	hakios_barrier();
	if (!g8_gmu_wait(G8_GMU_RSCC_CONTROL_ACK_W, 2, 2, 100) ||
	    !wait_for(&rscc, G8_RSCC_SEQ_BUSY_DRV0, ~0u, 0, 100)) {
		printf("adreno: %u: Gen8 RSCC wakeup timed out (ack %#x, busy %#x)\n", step,
		    g8_gmu_rd(G8_GMU_RSCC_CONTROL_ACK_W), rd(rscc.base + G8_RSCC_SEQ_BUSY_DRV0));
		g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 0);
		return false;
	}
	g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 0);
	if (woke_out != NULL) {
		*woke_out = true;
	}
	return true;
}

static bool
step_gmu_start(void)
{
	static const uint8_t priority[HFI_QUEUES] = { 10, 10, 40 };
	const uint32_t hfi_addr = is_gen8() ? GMU_HFI_ADDRESS_GEN8 : GMU_HFI_ADDRESS;
	uint32_t result = 0;

	if (!cx_ready() || !gmu_space_is_on) {
		return false;
	}
	hfi = (volatile struct hfi_table *)block_uncached(&gmu_hfi);
	if (hfi == NULL) {
		printf("adreno: %u: the page for the messages is not in one piece\n", step);
		return false;
	}
	hfi->words = sizeof(struct hfi_table) / 4;
	hfi->first_queue = 6;
	hfi->queue_words = sizeof(struct hfi_queue) / 4;
	hfi->queues = hfi->active_queues = HFI_QUEUES;
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		hfi->queue[i].start = hfi_addr + HFI_QUEUE_AT(i);
		hfi->queue[i].type = i | (uint32_t)priority[i] << 8;
		hfi->queue[i].words = HFI_QUEUE_WORDS;
		hfi->queue[i].status = 1;
	}
	hakios_barrier();

	if (is_gen8()) {
		uint64_t now = mach_absolute_time();
		uint64_t answer = ~0ull;
		int32_t scm_ret;
		uint32_t thr;
		bool woke_rscc = false;

		announce("call TZ gpu_init_regs(0x0f), seed Gen8 CX timer, wake RSCC if asleep, program GMU boot configuration, unmask IRQs, and release CM3 reset");
		if (g8_gmu_get("cm3_sysreset", G8_GMU_CM3_SYSRESET_W) != 1) {
			printf("adreno: %u: Gen8 GMU processor is not held in reset\n", step);
			return false;
		}
		/* Matches msm_kgsl.ko gen8_gmu_first_open -> gen8_scm_gpu_init_cx_regs(0x0f) via standard SMC. */
		scm_ret = scm("gpu_init_regs(0x0f)", SCM_64 | SCM_SIP | SCM_GPU_INIT_REGS, SCM_ONE_VALUE, 0x0f, 0, 0,
		    &answer);
		if (scm_ret != 0 && scm_ret != -4) {    /* -4 == QCOM_SCM_EOPNOTSUPP, ignored by gen8_scm_gpu_init_cx_regs */
			printf("adreno: %u: TrustZone refused gpu_init_regs(0x0f) (ret %d, ans %#llx)\n", step, scm_ret, answer);
			return false;
		}
		put(&cx_misc, "ao_counter_init_l", G8_CX_MISC_AO_COUNTER_INIT_L, (uint32_t)now);
		put(&cx_misc, "ao_counter_init_h", G8_CX_MISC_AO_COUNTER_INIT_H, (uint32_t)(now >> 32));
		hakios_barrier();
		need(&rscc);
		if (!gen8_rscc_wakeup(&woke_rscc)) {
			return false;
		}
		if (woke_rscc) {
			rsc_awake = true;
		}
		/* Initialize RPMH_POWER_STATE (0x1f7e9) to 0xf before CM3 release (msm_kgsl.ko gen8_gmu_register_config @ 0x57268). */
		g8_gmu_put("rpmh_power_state_init", G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE, 0x0000000fu);
		g8_gmu_put("cx_falnext_intf", G8_GMU_CX_FALNEXT_INTF_W, 1);
		g8_gmu_put("cx_fal_intf", G8_GMU_CX_FAL_INTF_W, 1);
		g8_gmu_put("cm3_fw_init_result", G8_GMU_CM3_FW_INIT_RESULT_W, 0);
		g8_gmu_put("cm3_cfg", G8_GMU_CM3_CFG_W, 2);
		g8_gmu_put("hfi_qtbl_addr", G8_GMU_HFI_QTBL_ADDR_W, GMU_HFI_ADDRESS_GEN8);
		g8_gmu_put("hfi_qtbl_info", G8_GMU_HFI_QTBL_INFO_W, 1);
		g8_gmu_put("ahb_fence_range_0", G8_GMU_AHB_FENCE_RANGE_0_W, 0x80c808c0u);
		g8_gmu_put("cm3_cfg2", G8_GMU_CM3_CFG2_W, 0x00004052u);
		for (uint32_t i = 0; i < 4; i++) {
			put(&gbif, "qsb_side", 4u * (3u + i), 0x00071e20u);
		}
		put(&gbif, "cx_config", 0, 0x20023000u);
		g8_gmu_put("cx_bus_cfg", G8_GMU_CX_BUS_CFG_W, 0x33u);
		put(&gbif, "halt", GBIF_HALT, 8);
		g8_gmu_put("general_11 (vrb)", G8_GMU_GENERAL_11_W, GMU_VRB_ADDRESS_GEN8);
		g8_gmu_put("general_9", G8_GMU_GENERAL_9_W, gen8_saved_gen9);
		g8_gmu_put("general_10 (chip rev)", G8_GMU_GENERAL_10_W, 0x08020100u);
		g8_gmu_put("general_8 (log)", G8_GMU_GENERAL_8_W, (GMU_LOG_ADDRESS_GEN8 & ~0xfffu) | 0xfu);
		g8_gmu_put("sys_bus_cfg", G8_GMU_SYS_BUS_CFG_W, 1);
		g8_gmu_put("icache_cfg", G8_GMU_ICACHE_CFG_W, 1);
		g8_gmu_put("dcache_cfg", G8_GMU_DCACHE_CFG_W, 1);
		thr = g8_gmu_rd(G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_0);
		g8_gmu_put("cx_pwr_ctr_select_xoclk_0", G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_0,
		    (thr & ~0xffffff00u) | 0x19171300u);

		g8_gmu_put("gmu2host_intr_clr", G8_GMU_GMU2HOST_INTR_CLR_W, 0xffffffffu);
		g8_gmu_put("ao_host_intr_clr", G8_GMU_AO_HOST_INTR_CLR_W, 0xffffffffu);
		g8_gmu_put("gmu2host_intr_mask", G8_GMU_GMU2HOST_INTR_MASK_W, 0xffff7ff9u);
		g8_gmu_put("ao_host_intr_mask", G8_GMU_AO_HOST_INTR_MASK_W, 0xffffffd6u);
		put(&cx_misc, "cx_host_intr_clr", G8_CX_MISC_HOST_INTR_CLR, 0xffffffffu);
		put(&cx_misc, "cx_host_intr_mask", G8_CX_MISC_HOST_INTR_MASK, 0x80000000u);

		gmu_runs = true;
		g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 0);
		hakios_barrier();
		for (int i = 0; i < 5000 && (result & GMU_STARTED_MASK) != GMU_STARTED && !(result & GMU_FAILED); i++) {
			sleep_us(100);
			result = g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W);
		}
		g8_gmu_get("cm3_fw_init_result", G8_GMU_CM3_FW_INIT_RESULT_W);
		g8_gmu_get("gmu2host_intr_info", G8_GMU_GMU2HOST_INTR_INFO_W);
		g8_gmu_get("ao_host_interrupt_status", G8_GMU_AO_HOST_INTR_STATUS_W);
		g8_gmu_get("hfi_ctrl_status", G8_GMU_HFI_CTRL_STATUS_W);
		if (space_faulted(&gmu_space) || (result & GMU_STARTED_MASK) != GMU_STARTED) {
			printf("adreno: %u: Gen8 GMU firmware did not come up (init %#x)\n", step, result);
			gmu_post_mortem();
			return false;
		}
		rsc_awake = true;
		printf("adreno: %u: GEN8 GMU FIRMWARE RUNS\n", step);
		return true;
	}

	announce("tell the GMU where things are, by its registers: the message table, the log, which GPU this is; its "
	    "caches and its use of RPMh; then let its processor out of reset");
	if (get(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET) != 1) {
		printf("adreno: %u: the GMU's processor is not held in reset: not configuring it while it runs\n", step);
		return false;
	}
	/*
	 * Our own leaving (gpu_block_stop) hands the GMU's RPMh channel to the always-on sequencer, and
	 * until it is taken back nothing the GMU asks of RPMh gets there: the vendor's
	 * a6xx_rscc_wakeup_sequence, before the firmware starts.
	 */
	rscc_show();
	if (rd(rscc.base + RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP) {
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 2);
		if (!wait_for(&gmu, GMU_RSCC_CONTROL_ACK, 2, 2, 100) || !wait_for(&rscc, RSCC_SEQ_BUSY_DRV0, ~0u, 0, 100)) {
			printf("adreno: %u: the GMU's RPMh channel does not wake\n", step);
		}
		get(&gmu, "rscc_control_ack", GMU_RSCC_CONTROL_ACK);
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
		get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		get(&rscc, "seq_busy_drv0", RSCC_SEQ_BUSY_DRV0);
	}
	rsc_awake = true;
	put(&gmu, "cx_falnext_intf", GMU_CX_FALNEXT_INTF, 1);
	put(&gmu, "cx_fal_intf", GMU_CX_FAL_INTF, 1);
	put(&gmu, "general_7", GMU_GENERAL_7, 1);
	put(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT, 0);
	put(&gmu, "cm3_boot_config", GMU_CM3_BOOT_CONFIG, 2);
	put(&gmu, "hfi_qtbl_addr", GMU_HFI_QTBL_ADDR, GMU_HFI_ADDRESS);
	put(&gmu, "hfi_qtbl_info", GMU_HFI_QTBL_INFO, 1);
	put(&gmu, "ahb_fence_range_0", GMU_AHB_FENCE_RANGE_0, 1u << 31 | (0xa << 2) << 18 | 0x8a0);
	put(&gmu, "cm3_cfg", GMU_CM3_CFG, 0x4052);
	put(&gbif, "halt", GBIF_HALT, 0);
	put(&gmu, "pwr_col_cp_resp", GMU_PWR_COL_CP_RESP, 0);
	put(&gmu, "hfi_sfr_addr", GMU_HFI_SFR_ADDR, GMU_CHIP);
	put(&gmu, "pwr_col_cp_msg", GMU_PWR_COL_CP_MSG, GMU_LOG_ADDRESS | (GMU_LOG_SIZE / 4096 - 1));
	put(&gmu, "sys_bus_config", GMU_SYS_BUS_CONFIG, 1);
	put(&gmu, "icache_config", GMU_ICACHE_CONFIG, 1);
	put(&gmu, "dcache_config", GMU_DCACHE_CONFIG, 1);
	put(&gmu, "pwr_col_inter_frame_ctrl", GMU_PWR_COL_INTER_FRAME_CTRL, 0x9c40400);
	set(&gmu, "rpmh_ctrl", GMU_RPMH_CTRL, GMU_RPMH_CTRL_ALL);
	put(&gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, 0xffffffff);

	gmu_runs = true;
	put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 0);
	for (int i = 0; i < 5000 && (result & GMU_STARTED_MASK) != GMU_STARTED && !(result & GMU_FAILED); i++) {
		sleep_us(100);
		result = rd(gmu.base + GMU_CM3_FW_INIT_RESULT);
	}
	get(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
	get(&gmu, "gmu2host_intr_info", GMU_GMU2HOST_INTR_INFO);
	get(&gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	get(&gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	if (space_faulted(&gmu_space) || (result & GMU_STARTED_MASK) != GMU_STARTED) {
		printf("adreno: %u: the GMU's firmware does not come up\n", step);
		gmu_post_mortem();
		return false;
	}
	printf("adreno: %u: THE GMU'S FIRMWARE RUNS\n", step);
	return true;
}

/* ---- step 16: the GMU's way to RPMh, and its message queues ------------------------------------------------ */

/*
 * The GMU raises and drops the 3D core's supply by itself, through command slots of its own
 * (step 7) and a sequencer in the always-on part of the SoC, "PDC". On this SoC the always-on
 * processor programs the PDC; left to us are its two enabling registers and the GMU side's
 * little program (vendor's a6xx_load_pdc_ucode with pdc_in_aop, a6xx_load_rsc_ucode: after the
 * firmware has started and before the message queues are).
 */
static struct block pdc = { "pdc", 0, 0x10000 };        /* soc: adreno { } pdc (dt: qcom,gmu "kgsl_gmu_pdc_cfg") */
#define PDC_GPU_ENABLE          (4 * 0x1140)
#define PDC_GPU_SEQ_START_ADDR  (4 * 0x1148)
#define RSCC_PDC_SEQ_START_ADDR (4 * 0x008)
#define RSCC_PDC_MATCH_VALUE_LO (4 * 0x009)
#define RSCC_PDC_MATCH_VALUE_HI (4 * 0x00a)
#define RSCC_HIDDEN_TCS_CMD0_ADDR (4 * 0x00d)
#define RSCC_HIDDEN_TCS_CMD0_DATA (4 * 0x00e)
#define RSCC_OVERRIDE_START_ADDR (4 * 0x100)

static bool
step_gmu_queues(void)
{
	static const uint32_t program[5] = { 0xeaaae5a0, 0xe1a1ebab, 0xa2e0a581, 0xecac82e2, 0x0020edad };

	if (!cx_ready() || !gmu_runs) {
		return false;
	}
	if (is_gen8()) {
		announce("start Gen8 GMU HFI message queues (no host PDC or A660 RSCC seq_mem writes)");
		g8_gmu_put("hfi_ctrl_init", G8_GMU_HFI_CTRL_INIT_W, 1);
		if (!g8_gmu_wait(G8_GMU_HFI_CTRL_STATUS_W, 1, 1, 500)) {
			g8_gmu_get("hfi_ctrl_status", G8_GMU_HFI_CTRL_STATUS_W);
			g8_gmu_get("cm3_fw_init_result", G8_GMU_CM3_FW_INIT_RESULT_W);
			space_faulted(&gmu_space);
			printf("adreno: %u: Gen8 GMU did not start HFI queues\n", step);
			return false;
		}
		g8_gmu_get("hfi_ctrl_status", G8_GMU_HFI_CTRL_STATUS_W);
		g8_gmu_get("hfi_version_info", G8_GMU_HFI_VERSION_INFO_W);
		gmu_talks = true;
		printf("adreno: %u: GEN8 GMU HFI QUEUES ARE UP\n", step);
		return !space_faulted(&gmu_space);
	}
	announce("enable the GPU's part of the always-on sequencer (pdc: a part of the SoC not "
	    "touched before)");
	get(&pdc, "gpu_enable", PDC_GPU_ENABLE);
	get(&pdc, "gpu_seq_start_addr", PDC_GPU_SEQ_START_ADDR);
	put(&pdc, "gpu_seq_start_addr", PDC_GPU_SEQ_START_ADDR, 0);
	put(&pdc, "gpu_enable", PDC_GPU_ENABLE, 0x80000001);
	get(&pdc, "gpu_enable", PDC_GPU_ENABLE);

	announce("give the GMU's RPMh channel its sleep and wake program (rscc), unless it has it");
	if (get(&rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0) == program[0] &&
	    get(&rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4) == 0x80000021) {
		goto programmed;
	}
	put(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0, 1u << 24);
	put(&rscc, "pdc_slave_id_drv0", RSCC_PDC_SLAVE_ID_DRV0, 1);
	put(&rscc, "hidden_tcs_cmd0_data", RSCC_HIDDEN_TCS_CMD0_DATA, 0);
	put(&rscc, "hidden_tcs_cmd0_addr", RSCC_HIDDEN_TCS_CMD0_ADDR, 0);
	put(&rscc, "hidden_tcs_cmd1_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 2, 0);
	put(&rscc, "hidden_tcs_cmd1_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 2, 0);
	put(&rscc, "hidden_tcs_cmd2_data", RSCC_HIDDEN_TCS_CMD0_DATA + 4 * 4, 0x80000021);    /* a650 and later */
	put(&rscc, "hidden_tcs_cmd2_addr", RSCC_HIDDEN_TCS_CMD0_ADDR + 4 * 4, 0);
	put(&rscc, "override_start_addr", RSCC_OVERRIDE_START_ADDR, 0);
	put(&rscc, "pdc_seq_start_addr", RSCC_PDC_SEQ_START_ADDR, 0x4520);
	put(&rscc, "pdc_match_value_lo", RSCC_PDC_MATCH_VALUE_LO, 0x4510);
	put(&rscc, "pdc_match_value_hi", RSCC_PDC_MATCH_VALUE_HI, 0x4514);
	for (unsigned i = 0; i < 5; i++) {
		put(&rscc, "seq_mem_drv0", RSCC_SEQ_MEM_0_DRV0 + 4 * i, program[i]);
	}
	get(&rscc, "seq_mem_0_drv0", RSCC_SEQ_MEM_0_DRV0);

programmed:
	announce("ask the GMU to start its message queues");
	put(&gmu, "hfi_ctrl_init", GMU_HFI_CTRL_INIT, 1);
	if (!wait_for(&gmu, GMU_HFI_CTRL_STATUS, 1, 1, 500)) {
		get(&gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
		get(&gmu, "cm3_fw_init_result", GMU_CM3_FW_INIT_RESULT);
		space_faulted(&gmu_space);
		printf("adreno: %u: the GMU does not start its message queues\n", step);
		return false;
	}
	get(&gmu, "hfi_ctrl_status", GMU_HFI_CTRL_STATUS);
	get(&gmu, "hfi_version_info", GMU_HFI_VERSION_INFO);
	gmu_talks = true;
	printf("adreno: %u: THE GMU'S MESSAGE QUEUES ARE UP\n", step);
	return !space_faulted(&gmu_space);
}

/* ---- step 17: talk to the GMU; the 3D core powered ---------------------------------------------------------- */

/*
 * A message is words: the first says which (bits 7:0), how many words (15:8), a request or an
 * answer (19:16), and a number (31:20) that the answer repeats in its second word; the third word
 * of an answer is the GMU's verdict, 0 for done. Vendor's adreno_a6xx_hfi.c, Linux a6xx_hfi.c.
 */
#define HFI_BW_TABLE            3
#define HFI_PERF_TABLE          4
#define HFI_START               10
#define HFI_FEATURE_CTRL        11
#define HFI_FEATURE_IFPC        9u
#define HFI_IFPC_HYST_DEFAULT   0x1680u
#define HFI_CORE_FW_START       14
#define HFI_PERF_TABLE_GEN8     15
#define HFI_GX_BW_PERF_VOTE     30
#define HFI_PREPARE_SLUMBER     33
#define HFI_ERROR               100
#define HFI_ANSWER              1               /* in bits 19:16 */
#define HFI_NO_INDEX            0xff

struct hfi_perf_table {
	uint32_t header, gpu_levels, gmu_levels;
	struct {
		uint32_t vote, acd, khz;
	} gpu[16];
	struct {
		uint32_t vote, khz;
	} gmu[4];
};
_Static_assert(HAKIOS_GPU_SPEEDS_A660 + 1 <= 16, "A660 HFI_PERF_TABLE holds 16 GPU entries (OFF + 15 speeds)");
struct hfi_bw_table {
	uint32_t header, levels, cnoc_commands, ddr_commands, cnoc_wait, ddr_wait;
	uint32_t cnoc_address[6], cnoc_data[2][6], ddr_address[8], ddr_data[16][8];
};
_Static_assert(sizeof(struct hfi_bw_table) == 640, "HFI_BW_TABLE must be 640 bytes");

static uint32_t hfi_number;
static bool post_mortem_done;

/* Everything waiting in a queue of the GMU's; matches either seqnum (A660) or header masking bit 19 (Gen8). */
static bool
hfi_receive_match_ex(unsigned which, uint32_t number, uint32_t sent_hdr, bool match_hdr, uint32_t *verdict,
    uint32_t *reply_out, uint32_t *reply_words_out)
{
	volatile struct hfi_queue *queue = &hfi->queue[which];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)hfi + HFI_QUEUE_AT(which));
	bool answered = false;

	/*
	 * (at most as many messages as the queue holds: the write index is the GMU's, in memory it writes, and one that is not
	 * where a message ends -- of firmware that does not round to four words, or of a GMU that has gone wrong -- would
	 * never be reached)
	 */
	for (unsigned taken = 0; queue->read != queue->write; taken++) {
		uint32_t message[8] = { 0 }, at = queue->read % HFI_QUEUE_WORDS, words = data[at] >> 8 & 0xff;
		bool matched;

		if (taken >= HFI_QUEUE_WORDS / 4) {
			printf("adreno: %u: the GMU's queue %u does not end where it says (read %u, written %u): no more read of it\n",
			    step, which, queue->read, queue->write);
			break;
		}

		for (uint32_t i = 0; i < words; i++) {
			if (i < 8) {
				message[i] = data[at];
			}
			at = (at + 1) % HFI_QUEUE_WORDS;
		}
		queue->read = (at + 3) / 4 * 4 % HFI_QUEUE_WORDS;
		matched = (message[0] >> 16 & 0xf) == HFI_ANSWER && (match_hdr ?
		    ((message[1] & 0xfff7ffffu) == (sent_hdr & 0xfff7ffffu)) :
		    ((message[1] >> 20) == number));
		if (matched) {
			/* (fewer than three words hold no verdict: the 0 in its place would be ours, not the GMU's yes) */
			*verdict = words >= 3 ? message[2] : ~0u;
			if (reply_out != NULL) {
				memcpy(reply_out, message, sizeof(message));
			}
			if (reply_words_out != NULL) {
				*reply_words_out = words;
			}
			answered = true;
		} else {
			if ((message[0] & 0xff) == HFI_ERROR) {         /* vendor's adreno_a6xx_receive_err_req */
				/* (the GMU's bytes, not text of ours: what is not printable goes into the log as '?') */
				const uint8_t *bytes = (const uint8_t *)&message[2];
				char text[21];
				unsigned n;

				for (n = 0; n < sizeof(text) - 1 && bytes[n] != 0; n++) {
					text[n] = bytes[n] >= 0x20 && bytes[n] <= 0x7e ? (char)bytes[n] : '?';
				}
				text[n] = 0;
				printf("adreno: %u: THE GMU REPORTS AN ERROR: %u, %u, \"%s\"\n", step, message[1] >> 16,
				    message[1] & 0xffff, text);
			} else {
				printf("adreno: %u: the GMU says (queue %u, %u words): %#x %#x %#x %#x %#x %#x\n", step, which, words,
				    message[0], message[1], message[2], message[3], message[4], message[5]);
			}
		}
		if (words == 0) {
			break;
		}
	}
	return answered;
}

static bool
hfi_receive_match(unsigned which, uint32_t number, uint32_t sent_hdr, bool match_hdr, uint32_t *verdict)
{
	return hfi_receive_match_ex(which, number, sent_hdr, match_hdr, verdict, NULL, NULL);
}

static bool
hfi_receive(unsigned which, uint32_t number, uint32_t *verdict)
{
	return hfi_receive_match(which, number, 0, false, verdict);
}

/* A word of the GMU's own data, by the GMU's address for it; only what lies in memory of ours. */
static uint32_t
gmu_data(uint32_t address)
{
	for (unsigned i = 0; i < gmu_block_count; i++) {
		if (address - (uint32_t)gmu_blocks[i].address < gmu_blocks[i].size - 3) {
			vm_offset_t at = gmu_blocks[i].memory + (address - (uint32_t)gmu_blocks[i].address);

			to_memory(at, 4);               /* what the GMU wrote, not what our cache remembers */
			return *(volatile uint32_t *)at;
		}
	}
	return 0xdeadbeef;
}

/*
 * What can be seen of a GMU that has stopped answering: the tail of its log (16 bytes an event:
 * which, the crystal's counter, two values; the firmware's function at 0x1a98; where it writes
 * next is in pwr_col_cp_resp), its record of what it was asked for and what it has (firmware
 * 1.8's data at 0x108454: +0x28 is what is in flight, +0x40.. what is in force), its RPMh
 * channel, and the 3D core's switch and PLLs, which only the GMU's firmware writes.
 */
#define GMU_STATE_ADDRESS       0x108454

static void
gmu_post_mortem(void)
{
	if (is_gen8()) {
		printf("adreno: %u: Gen8 GMU post-mortem: init %#x, pwr_clk %#x, gmu2host %#x, ao_intr %#x, cx_busy %#x, "
		    "fence %#x, rscc0 %#x, rscc_busy %#x\n", step, g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W),
		    g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W), g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W),
		    g8_gmu_rd(G8_GMU_AO_HOST_INTR_STATUS_W), g8_gmu_rd(G8_GMU_AO_CX_BUSY_STATUS_W),
		    g8_gmu_rd(G8_GMU_AHB_FENCE_STATUS_W), rd(rscc.base + G8_RSCC_STATUS0_DRV0),
		    rd(rscc.base + G8_RSCC_SEQ_BUSY_DRV0));
		return;
	}
	uint32_t next = rd(gmu.base + GMU_PWR_COL_CP_RESP) & 0xffff, entries = GMU_LOG_SIZE / 16;
	const volatile uint32_t *log = (const volatile uint32_t *)gmu_log.memory;

	to_memory(gmu_log.memory, GMU_LOG_SIZE);
	printf("adreno: %u: the GMU's log (event, time, two values), %u events in, the last 40:\n", step, next);
	for (uint32_t i = next > 40 ? next - 40 : 0; i < next && i + 4 <= entries; i += 4) {
		printf("adreno: %u:   %x %x %x %x | %x %x %x %x | %x %x %x %x | %x %x %x %x\n", step,
		    log[4 * i], log[4 * i + 1], log[4 * i + 2], log[4 * i + 3],
		    log[4 * i + 4], log[4 * i + 5], log[4 * i + 6], log[4 * i + 7],
		    log[4 * i + 8], log[4 * i + 9], log[4 * i + 10], log[4 * i + 11],
		    log[4 * i + 12], log[4 * i + 13], log[4 * i + 14], log[4 * i + 15]);
	}
	for (uint32_t i = 0; i < 24; i += 8) {
		printf("adreno: %u: the GMU's state +%#x: %x %x %x %x %x %x %x %x\n", step, 4 * i,
		    gmu_data(GMU_STATE_ADDRESS + 4 * i), gmu_data(GMU_STATE_ADDRESS + 4 * i + 4),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 8), gmu_data(GMU_STATE_ADDRESS + 4 * i + 12),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 16), gmu_data(GMU_STATE_ADDRESS + 4 * i + 20),
		    gmu_data(GMU_STATE_ADDRESS + 4 * i + 24), gmu_data(GMU_STATE_ADDRESS + 4 * i + 28));
	}
	rscc_show();
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&gpucc, "gx_sw_reset", GPUCC_GX_SW_RESET);
	get(&gpucc, "gx_domain_misc", GPUCC_GX_DOMAIN_MISC);
	get(&gpucc, "pll0 mode", GPUCC_PLL0_MODE);
	get(&gpucc, "pll0 multiplier", GPUCC_PLL0_MODE + 4);
	get(&gpucc, "pll1 mode", GPUCC_PLL1_MODE);
	get(&gpucc, "pll1 multiplier", GPUCC_PLL1_MODE + 4);
	get(&gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&gmu, "ao_host_interrupt_status", GMU_AO_HOST_INTERRUPT_STATUS);
	get(&gmu, "ahb_fence_status", GMU_AHB_FENCE_STATUS);
}

extern uint32_t hakios_thermal_step(uint32_t *of);
#if defined(HAKIOS_MMIO_TEST)
static inline uint32_t hakios_thermal_guard(void) { return 0; }
#else
extern uint32_t hakios_thermal_guard(void);
#endif
static LCK_GRP_DECLARE(adreno_hfi_lock_group, "hakios-adreno-hfi");
static LCK_MTX_DECLARE(adreno_hfi_lock, &adreno_hfi_lock_group);
/*
 * Boot-arg gpu_gov=1 (default on Gen8): dynamically scale the Gen8 3D core between its idle floor (default_speed,
 * e.g. 160 MHz) and its active ceiling (adreno_speed or 1000 MHz), capped by thermal=2. gpu_gov=0 keeps the fixed
 * boot speed from adreno_speed.
 */
static uint32_t gpu_gov = 1;
static uint32_t gpu_gov_max_idx;
static volatile uint32_t gpu_gov_stop, gpu_gov_running, gpu_gov_sleeping;
static uint32_t gpu_gov_kick;
static int gpu_gov_wake;
static uint64_t gpu_total_ticks;
static uint64_t gpu_last_submit_at;
static uint32_t gpu_submit_seq;
static uint64_t gpu_boost_at;

static inline void
gpu_gov_signal(void)
{
	os_atomic_inc(&gpu_gov_kick, seq_cst);
	if (os_atomic_load(&gpu_gov_sleeping, seq_cst) != 0) {
		thread_wakeup(&gpu_gov_wake);
	}
}

/* Quiet runtime HFI send (used by Gen8 GPU DVFS governor after boot, serialized with adreno_hfi_lock). */
static bool
hfi_send_quiet(uint32_t id, uint32_t *message, uint32_t words)
{
	volatile struct hfi_queue *queue = &hfi->queue[0];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)hfi + HFI_QUEUE_AT(0));
	uint32_t at = queue->write % HFI_QUEUE_WORDS, number = ++hfi_number & 0xfff, verdict = 0, waiting = 0;
	bool answered = false;

	message[0] = id | words << 8 | number << 20;
	for (uint32_t i = 0; i < (words + 3) / 4 * 4; i++) {
		data[at] = i < words ? message[i] : 0xfafafafa;
		at = (at + 1) % HFI_QUEUE_WORDS;
	}
	queue->write = at;
	hakios_barrier();
	g8_gmu_wr(G8_GMU_HOST2GMU_INTR_SET_W, 1);
	for (int i = 0; i < 2000 && !answered; i++) {
		sleep_us(50);
		waiting = g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W);
		if (waiting & 1) {
			g8_gmu_wr(G8_GMU_GMU2HOST_INTR_CLR_W, 1);
		}
		if ((waiting & 1) || hfi->queue[1].read != hfi->queue[1].write) {
			hakios_barrier();
			answered = hfi_receive_match(1, number, message[0], true, &verdict);
		}
		if (g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) & GMU_FAILED) {
			break;
		}
	}
	return answered && verdict == 0;
}

/* Send a message whose first word is yet to be made and wait for the GMU's verdict on it. */
static bool
hfi_send(const char *what, uint32_t id, uint32_t *message, uint32_t words)
{
	volatile struct hfi_queue *queue = &hfi->queue[0];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)hfi + HFI_QUEUE_AT(0));
	uint32_t at = queue->write % HFI_QUEUE_WORDS, number = ++hfi_number & 0xfff, verdict = 0, waiting = 0;
	bool answered = false;

	message[0] = id | words << 8 | number << 20;
	printf("adreno: %u: about to send the GMU %s: message %u, %u words, number %u\n", step, what, id, words, number);
	snprintf(last_write, sizeof(last_write), "step %u sent the GMU message %u (%s)", step, id, what);
	hold(true);
	for (uint32_t i = 0; i < (words + 3) / 4 * 4; i++) {
		data[at] = i < words ? message[i] : 0xfafafafa;
		at = (at + 1) % HFI_QUEUE_WORDS;
	}
	queue->write = at;
	hakios_barrier();
	if (is_gen8()) {
		g8_gmu_wr(G8_GMU_HOST2GMU_INTR_SET_W, 1);
	} else {
		wr(gmu.base + GMU_HOST2GMU_INTR_SET, 1);
	}
	for (int i = 0; i < 10000 && !answered; i++) {
		sleep_us(100);
		waiting = is_gen8() ? g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W) : rd(gmu.base + GMU_GMU2HOST_INTR_INFO);
		if (is_gen8()) {
			if (waiting & 1) {
				g8_gmu_wr(G8_GMU_GMU2HOST_INTR_CLR_W, 1);
			}
			/* Gen8 masks MSGQ bit 0 in GMU2HOST_INTR_MASK (0xffff7ff9), so poll Q1 read/write directly too. */
			if ((waiting & 1) || hfi->queue[1].read != hfi->queue[1].write) {
				hakios_barrier();
				answered = hfi_receive_match(1, number, message[0], true, &verdict);
			}
		} else if (waiting & 1) {
			wr(gmu.base + GMU_GMU2HOST_INTR_CLR, 1);
			answered = hfi_receive(1, number, &verdict);
		}
		if ((is_gen8() ? g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) : rd(gmu.base + GMU_CM3_FW_INIT_RESULT)) & GMU_FAILED) {
			break;
		}
	}
	hfi_receive(2, ~0u, &waiting);
	if (!answered || verdict != 0) {
		printf("adreno: %u: the GMU %s (%#x) to %s; fw_init_result %#x, gmu2host_intr_info %#x\n", step,
		    answered ? "says no" : "does not answer", verdict, what,
		    is_gen8() ? g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) : rd(gmu.base + GMU_CM3_FW_INIT_RESULT),
		    is_gen8() ? g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W) : rd(gmu.base + GMU_GMU2HOST_INTR_INFO));
		space_faulted(&gmu_space);
		if (!post_mortem_done) {
			post_mortem_done = true;
			gmu_post_mortem();
		}
		return false;
	}
	printf("adreno: %u: the GMU accepts %s\n", step, what);
	return true;
}

/*
 * A vote for a level of a supply: the level, its place in RPMh's list for the rail, and the place
 * of the level the memories' rail must have with it (vendor's setup_volt_dependency_tbl).
 */
static bool
rail_vote(uint32_t level, const uint16_t *rail, unsigned rail_levels, const uint16_t *mx, unsigned mx_levels, uint32_t *vote)
{
	unsigned at, with = 0;

	for (at = 0; at < rail_levels && rail[at] < level; at++) {
	}
	if (at == rail_levels || mx_levels == 0) {
		return false;
	}
	while (with + 1 < mx_levels && mx[with] < rail[at]) {
		with++;
	}
	*vote = (uint32_t)rail[at] << 16 | with << 8 | at;
	return true;
}

/* dt: kgsl_3d0_reg_memory: the 3D core's registers; a6xx.xml counts in words */
static struct block gpu = { "gpu", 0, 0x40000 };                        /* soc: adreno { } gpu */
#define GPU_WORD(n)             (4u * (n))
#define RBBM_INT_0_STATUS       GPU_WORD(0x0201)
#define RBBM_STATUS             GPU_WORD(0x0210)
#define RBBM_CLOCK_CNTL         GPU_WORD(0x00ae)
#define CP_RB_BASE              GPU_WORD(0x0800)
#define GMU_CORE_REQUEST        (1u << 30)      /* of host2gmu_intr_set: keep the 3D core up for us; bit 31: no more */
#define GMU_CORE_GRANTED        (1u << 31)      /* of gmu2host_intr_info */

static uint32_t core_khz;               /* the 3D core's speed, as asked of the GMU */

/*
 * What the vendor's driver sends at this point (a6xx_hfi_start; Linux the same with fewer
 * levels): the table of speeds of the 3D core with the supply level each needs -- the phone's
 * three lowest (dt: qcom,gpu-pwrlevels: 315, 450, 550 MHz at "levels" 64, 128, 192) -- and of the
 * GMU itself; the table of bus bandwidth votes, of which Linux gets by with the one for "off"
 * (a6xx_hfi.c: adreno_7c3_build_bw_table); "start"; and the speed wanted now. Then the request
 * to keep the 3D core powered while we use it (a6xx_gmu_oob_set), and its registers can be read.
 */
static bool
gen8_arc_index(uint32_t vlvl, const uint16_t *tbl, unsigned count, unsigned *idx_out)
{
	for (unsigned i = 0; i < count; i++) {
		if (tbl[i] >= vlvl) {
			*idx_out = i;
			return true;
		}
	}
	return false;
}

/* Build Gen8 HFI_H2F_MSG_PERF_TABLE (id 0x0f, v1) with GX 3-dword stride + CX 2-dword stride. */
static bool
gen8_build_perf_table(uint32_t *buf, unsigned max_words, unsigned *out_words)
{
	static const struct {
		uint32_t khz, vlvl;
	} cx_levels_tbl[5] = {
		{ 0, 0 }, { 475000, 0x38 }, { 575000, 0x40 }, { 700000, 0x80 }, { 750000, 0x100 },
	};
	uint16_t gfx[ARC_LEVELS_MAX], gmxc[ARC_LEVELS_MAX], cx[ARC_LEVELS_MAX], mx[ARC_LEVELS_MAX];
	unsigned gfx_n = 0, gmxc_n = 0, cx_n = 0, mx_n = 0, w = 0;

	if (gpu_profile == NULL || gpu_profile->speed_count < 2 || gpu_profile->speed_count > HAKIOS_GPU_SPEEDS + 1 ||
	    !rpmh_resource("gfx.lvl", gfx, &gfx_n) || !rpmh_resource("gmxc.lvl", gmxc, &gmxc_n) ||
	    !rpmh_resource("cx.lvl", cx, &cx_n) || !rpmh_resource("mx.lvl", mx, &mx_n)) {
		printf("adreno: %u: Gen8 perf table missing ARC rail(s) (gfx %u, gmxc %u, cx %u, mx %u)\n", step, gfx_n, gmxc_n,
		    cx_n, mx_n);
		return false;
	}
	if (5u + gpu_profile->speed_count * 3u + 2u + 5u * 2u > max_words) {
		return false;
	}
	buf[w++] = 0;                           /* header filled by hfi_send */
	buf[w++] = 0;                           /* reserved */
	buf[w++] = 1;                           /* version 1 */
	buf[w++] = gpu_profile->speed_count;    /* num_gx (including off entry 0) */
	buf[w++] = 3;                           /* gx entry stride in dwords */
	buf[w++] = 0;                           /* entry 0: off vote0 */
	buf[w++] = 0xffffffffu;                 /* entry 0: off vote1 */
	buf[w++] = 0;                           /* entry 0: off freq_khz */
	for (unsigned i = 1; i < gpu_profile->speed_count; i++) {
		uint32_t vlvl = gpu_profile->speeds[i].level;
		unsigned gfx_i = 0, gmxc_i = 0, mx_i = 0;

		if (gen8_cpr_rev == 0 && (vlvl == 0x32u || vlvl == 0x33u)) {
			vlvl = 0x34u;           /* gen8_setup_gx_arc_votes: promote SVS min when CPR rev 0 */
		}
		if (!gen8_arc_index(vlvl, gfx, gfx_n, &gfx_i) ||
		    !gen8_arc_index(vlvl, gmxc, gmxc_n, &gmxc_i) ||
		    !gen8_arc_index(vlvl, mx, mx_n, &mx_i)) {
			printf("adreno: %u: Gen8 ARC lookup failed for vlvl %#x (level %u)\n", step, vlvl, i);
			return false;
		}
		buf[w++] = (vlvl << 16) | (gmxc_i << 8) | gfx_i;
		buf[w++] = 0xffffc000u | (mx_i << 8) | 0xffu;
		buf[w++] = gpu_profile->speeds[i].khz;
	}
	buf[w++] = 5u;                          /* num_cx */
	buf[w++] = 2u;                          /* cx entry stride in dwords */
	buf[w++] = 0;
	buf[w++] = 0;
	for (unsigned i = 1; i < 5u; i++) {
		unsigned cx_i = 0, mx_i = 0;

		if (!gen8_arc_index(cx_levels_tbl[i].vlvl, cx, cx_n, &cx_i) ||
		    !gen8_arc_index(cx_levels_tbl[i].vlvl, mx, mx_n, &mx_i)) {
			printf("adreno: %u: Gen8 CX ARC lookup failed for vlvl %#x\n", step, cx_levels_tbl[i].vlvl);
			return false;
		}
		buf[w++] = (cx_levels_tbl[i].vlvl << 16) | (mx_i << 8) | cx_i;
		buf[w++] = cx_levels_tbl[i].khz;
	}
	*out_words = w;
	return true;
}

/* Build Gen8 640-byte HFI_H2F_MSG_BW_TABLE (id 0x03) from cmd-db BCM aux data and SM8850 bus tables. */
static bool
gen8_build_bw_table(struct hfi_bw_table *bw)
{
	static const struct {
		const char *name;
		uint32_t buswidth;
		bool fixed;
	} ddr_bcms[3] = {
		{ "SH0", 16, false }, { "MC0", 4, false }, { "ACV", 0, true },
	};
	static const uint32_t ddr_bw[12] = {
		0x0, 0x209a8e, 0x50a524, 0x5caf6a, 0x65ce03, 0x7cb163,
		0xa3140c, 0xbdf5c2, 0xdbb3e5, 0xfbc520, 0x11ce903, 0x13ddf1f,
	};
	static const uint32_t cnoc_bw[2] = { 0x0, 0x64 };
	uint32_t ddr_unit[3] = { 0 }, cn0_unit = 0;
	uint16_t ddr_width[3] = { 0 }, cn0_width = 0;
	uint8_t ddr_vcd[3] = { 0 }, cn0_vcd = 0;

	bzero(bw, sizeof(*bw));
	bw->levels = 12;
	bw->cnoc_commands = 1;
	bw->ddr_commands = 3;
	for (unsigned i = 0; i < 3; i++) {
		if (!rpmh_bcm(ddr_bcms[i].name, &bw->ddr_address[i], &ddr_unit[i], &ddr_width[i], &ddr_vcd[i])) {
			printf("adreno: %u: Gen8 BW table missing BCM \"%s\"\n", step, ddr_bcms[i].name);
			return false;
		}
		if (!ddr_bcms[i].fixed && ddr_unit[i] == 0) {
			printf("adreno: %u: Gen8 BCM \"%s\" has unit 0\n", step, ddr_bcms[i].name);
			return false;
		}
	}
	if (!rpmh_bcm("CN0", &bw->cnoc_address[0], &cn0_unit, &cn0_width, &cn0_vcd) || cn0_unit == 0) {
		printf("adreno: %u: Gen8 BW table missing or invalid BCM \"CN0\"\n", step);
		return false;
	}
	for (unsigned i = 0; i < 3; i++) {
		if (i == 2 || ddr_vcd[i] != ddr_vcd[i + 1]) {
			bw->ddr_wait |= 1u << i;
		}
	}
	bw->cnoc_wait = 1u;
	for (unsigned lvl = 0; lvl < 12; lvl++) {
		uint32_t ib = ddr_bw[lvl];

		for (unsigned i = 0; i < 3; i++) {
			uint32_t commit = (bw->ddr_wait & (1u << i)) ? 0x40000000u : 0u;

			if (ddr_bcms[i].fixed) {
				if (ib == 0) {
					bw->ddr_data[lvl][i] = commit;
				} else if (lvl < 6) {
					bw->ddr_data[lvl][i] = commit | 0x20000000u;
				} else {
					bw->ddr_data[lvl][i] = commit | 0x20000000u | 4u;
				}
			} else {
				uint64_t votes = (((uint64_t)ib * ddr_width[i]) / ddr_bcms[i].buswidth) * 1000ull / ddr_unit[i];

				if (votes > 0x3fffu) {
					votes = 0x3fffu;
				}
				if (ib != 0 && votes == 0) {
					votes = 1;
				}
				bw->ddr_data[lvl][i] = commit | (votes ? 0x20000000u : 0u) | (uint32_t)votes;
			}
		}
	}
	for (unsigned lvl = 0; lvl < 2; lvl++) {
		uint32_t ib = cnoc_bw[lvl];
		uint64_t votes = (((uint64_t)ib * cn0_width) / 4u) * 1000ull / cn0_unit;

		if (votes > 0x3fffu) {
			votes = 0x3fffu;
		}
		if (ib != 0 && votes == 0) {
			votes = 1;
		}
		bw->cnoc_data[lvl][0] = 0x40000000u | (votes ? 0x20000000u : 0u) | (uint32_t)votes;
	}
	return true;
}

/* Map selected Gen8 core OPP frequency (kHz) to SM8850 DDR bus table index (1..11, matching phone.dts qcom,bus-freq). */
static uint32_t
gen8_bw_idx_for_khz(uint32_t khz)
{
	if (khz <= 222000u) {
		return 1u;
	}
	if (khz <= 382000u) {
		return 2u;
	}
	if (khz <= 578000u) {
		return 3u;
	}
	if (khz <= 726000u) {
		return 5u;
	}
	if (khz <= 902000u) {
		return 7u;
	}
	if (khz <= 1050000u) {
		return 9u;
	}
	return 11u;
}

/* Send Gen8 HFI_FEATURE_CTRL (id 11, 4 dwords) for IFPC and validate v5 4-dword ACK (words[2]==0 && words[3]==0). */
static bool
gen8_hfi_send_ifpc_ctrl(bool enable, uint32_t data_word)
{
	volatile struct hfi_queue *queue = &hfi->queue[0];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)hfi + HFI_QUEUE_AT(0));
	uint32_t msg[4] = { 0, HFI_FEATURE_IFPC, enable ? 1u : 0u, data_word };
	uint32_t reply[8] = { 0 }, reply_words = 0, verdict = ~0u, waiting = 0;
	uint32_t at = queue->write % HFI_QUEUE_WORDS, number = ++hfi_number & 0xfff;
	bool answered = false;

	msg[0] = HFI_FEATURE_CTRL | (4u << 8) | (number << 20);
	printf("adreno: %u: sending Gen8 HFI_FEATURE_CTRL (IFPC enable=%u, data=%#x, number=%u)\n", step,
	    msg[2], msg[3], number);
	for (uint32_t i = 0; i < 4u; i++) {
		data[at] = msg[i];
		at = (at + 1) % HFI_QUEUE_WORDS;
	}
	queue->write = at;
	hakios_barrier();
	g8_gmu_wr(G8_GMU_HOST2GMU_INTR_SET_W, 1u);
	for (int i = 0; i < 10000 && !answered; i++) {
		sleep_us(100);
		waiting = g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W);
		if (waiting & 1u) {
			g8_gmu_wr(G8_GMU_GMU2HOST_INTR_CLR_W, 1u);
		}
		if ((waiting & 1u) || hfi->queue[1].read != hfi->queue[1].write) {
			hakios_barrier();
			answered = hfi_receive_match_ex(1, number, msg[0], true, &verdict, reply, &reply_words);
		}
		if (g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) & GMU_FAILED) {
			break;
		}
	}
	if (!answered || reply_words < 4u || reply[2] != 0u || reply[3] != 0u) {
		printf("adreno: %u: Gen8 HFI_FEATURE_CTRL(IFPC) rejected (answered=%u words=%u w2=%#x w3=%#x)\n",
		    step, answered ? 1u : 0u, reply_words, reply[2], reply[3]);
		return false;
	}
	printf("adreno: %u: Gen8 HFI_FEATURE_CTRL(IFPC) accepted\n", step);
	return true;
}

static bool
step_core_power(void)
{
	const struct adreno_speed *speeds;
	static struct hfi_perf_table perf;
	static struct hfi_bw_table bw;
	uint32_t core_start[2] = { 0, 0 }, start[1] = { 0 }, vote[4] = { 0, 1, 3, HFI_NO_INDEX }, granted = 0, speed = 0;
	uint16_t gfx[ARC_LEVELS_MAX], cx[ARC_LEVELS_MAX], mx[ARC_LEVELS_MAX];
	unsigned gfx_levels, cx_levels, mx_levels;

	if (gpu_profile == NULL) {
		return false;           /* (the driver does not start without one: hakios_adreno_init) */
	}
	speeds = gpu_profile->speeds;

	if (!cx_ready() || !gmu_talks) {
		return false;
	}
	if (is_gen8()) {
		static uint32_t perf_v1[128];
		unsigned perf_words = 0;

		if (!gen8_build_perf_table(perf_v1, (unsigned)(sizeof(perf_v1) / sizeof(perf_v1[0])), &perf_words) ||
		    !gen8_build_bw_table(&bw)) {
			return false;
		}
		uint32_t gov_arg = 1, ifpc_arg = 0;
		bool explicit_speed = false;

		PE_parse_boot_argn("gpu_gov", &gov_arg, sizeof(gov_arg));
		gpu_gov = gov_arg;
		PE_parse_boot_argn("gpu_ifpc", &ifpc_arg, sizeof(ifpc_arg));
		gpu_ifpc = ifpc_arg;
		vote[2] = gpu_profile->default_speed;
		if (PE_parse_boot_argn("adreno_speed", &speed, sizeof(speed)) && speed >= 1 && speed < gpu_profile->speed_count) {
			vote[2] = speed;
			explicit_speed = true;
		}
		if (gpu_gov != 0) {
			gpu_gov_max_idx = explicit_speed ? vote[2] :
			    MIN(15u, (uint32_t)(gpu_profile->speed_count - 1));
			if (gpu_gov_max_idx < gpu_profile->default_speed) {
				gpu_gov_max_idx = gpu_profile->default_speed;
			}
		} else {
			gpu_gov_max_idx = vote[2];
		}
		core_khz = speeds[vote[2]].khz;
		vote[3] = 0xffff0000u | gen8_bw_idx_for_khz(core_khz);  /* AB disabled (0xffff << 16) | OPP DDR bus idx */
		gen8_active_perf_idx = vote[2];
		gen8_active_bw_vote = vote[3];
		printf("adreno: %u: Gen8 speed wanted: %u MHz (perf_idx %u, bw_vote %#x%s%s)\n", step, core_khz / 1000, vote[2],
		    vote[3], gpu_gov ? ", gpu_gov=1" : "", gpu_ifpc ? ", gpu_ifpc=1" : "");
		announce("send Gen8 HFI PERF_TABLE v1, 640-byte BW_TABLE, optional IFPC FEATURE_CTRL, CORE_FW_START, and GX_BW_PERF_VOTE");
		if (!hfi_send("Gen8 perf table v1", HFI_PERF_TABLE_GEN8, perf_v1, perf_words) ||
		    !hfi_send("Gen8 bw table", HFI_BW_TABLE, &bw.header, sizeof(bw) / 4)) {
			return false;
		}
		/*
		 * msm_kgsl.ko:gen8_hfi_start (0x5cbb4 -> 0x5cbf8): HFI_FEATURE_CTRL(IFPC) MUST be sent
		 * strictly BEFORE HFI_CORE_FW_START so the GMU firmware latches IFPC during core FW init.
		 */
		if (gpu_ifpc != 0 && !gen8_hfi_send_ifpc_ctrl(true, HFI_IFPC_HYST_DEFAULT)) {
			return false;
		}
		if (!hfi_send("Gen8 core fw start", HFI_CORE_FW_START, core_start, 2) ||
		    !hfi_send("Gen8 gx bw/perf vote", HFI_GX_BW_PERF_VOTE, vote, 4)) {
			return false;
		}
		announce("request GX power via Gen8 OOB_BOOT_SLUMBER and send HFI_START");
		g8_gmu_get("pwr_clk_status", G8_GMU_PWR_CLK_STATUS_W);
		if (!g8_oob_set(G8_OOB_BOOT_SLUMBER)) {
			printf("adreno: %u: Gen8 OOB_BOOT_SLUMBER timed out (intr %#x)\n", step,
			    g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W));
			return false;
		}
		core_is_on = true;
		gen8_boot_slumber_held = true;
		if (gpu_ifpc != 0) {
			g8_gmu_put("cx_pwr_ctr_select_xoclk_1", G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_1,
			    G8_GMU_XOCLK_POWER_OFF_CYCLES);
			g8_gmu_put("cx_pwr_ctr_en", G8_GMU_CX_GMU_POWER_COUNTER_ENABLE, 1u);
		}
		if (!hfi_send("Gen8 start", HFI_START, start, 1)) {
			return false;
		}
		for (int i = 0; i < 500 && !g8_gx_is_on(); i++) {
			sleep_us(100);
		}
		g8_gmu_get("pwr_clk_status", G8_GMU_PWR_CLK_STATUS_W);
		if (!g8_gx_is_on()) {
			printf("adreno: %u: Gen8 GX did not come on (pwr_clk_status %#x)\n", step,
			    g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W));
			space_faulted(&gmu_space);
			return false;
		}
		announce("read Gen8 3D core registers now that GX has power");
		gen8_update_slices();
		get(&gpu, "rbbm_status", GPU_WORD(G8_RBBM_STATUS));
		get(&gpu, "rbbm_int_0_status", GPU_WORD(G8_RBBM_INT_0_STATUS));
		get(&gpu, "cp_rb_base", GPU_WORD(G8_CP_RB_BASE));
		printf("adreno: %u: GEN8 3D CORE HAS POWER AND ANSWERS\n", step);
		return !space_faulted(&gmu_space);
	}
	if (gpu_profile->speed_count > sizeof(perf.gpu) / sizeof(perf.gpu[0])) {
		printf("adreno: %u: A660 speed_count %u exceeds HFI_PERF_TABLE capacity (%zu)\n", step,
		    gpu_profile->speed_count, sizeof(perf.gpu) / sizeof(perf.gpu[0]));
		return false;
	}
	if (!rpmh_resource("gfx.lvl", gfx, &gfx_levels) || !rpmh_resource("cx.lvl", cx, &cx_levels) ||
	    !rpmh_resource("mx.lvl", mx, &mx_levels)) {
		printf("adreno: %u: RPMh's list lacks one of the rails\n", step);
		return false;
	}
	perf.gpu_levels = gpu_profile->speed_count;
	vote[2] = gpu_profile->default_speed;
	for (unsigned i = 0; i < perf.gpu_levels; i++) {
		perf.gpu[i].khz = speeds[i].khz;
		perf.gpu[i].acd = 0xffffffff;           /* no adaptive clocking */
		if (!rail_vote(speeds[i].level, gfx, gfx_levels, mx, mx_levels, &perf.gpu[i].vote)) {
			printf("adreno: %u: RPMh has no level %u for the 3D core's rail\n", step, speeds[i].level);
			return false;
		}
	}
	perf.gmu_levels = 2;
	perf.gmu[1].khz = 200000;
	if (!rail_vote(0, cx, cx_levels, mx, mx_levels, &perf.gmu[0].vote) ||
	    !rail_vote(48, cx, cx_levels, mx, mx_levels, &perf.gmu[1].vote)) {  /* "minimum SVS", the vendor's choice */
		return false;
	}
	printf("adreno: %u: votes: 3D core %#x %#x %#x %#x, GMU %#x %#x\n", step, perf.gpu[0].vote, perf.gpu[1].vote,
	    perf.gpu[2].vote, perf.gpu[3].vote, perf.gmu[0].vote, perf.gmu[1].vote);

	bw.levels = 1;
	bw.ddr_commands = 3;
	bw.ddr_wait = 7;
	bw.ddr_address[0] = rpmh_resource("SH0", NULL, NULL);
	bw.ddr_address[1] = rpmh_resource("MC0", NULL, NULL);
	bw.ddr_address[2] = rpmh_resource("ACV", NULL, NULL);
	bw.ddr_data[0][0] = bw.ddr_data[0][1] = bw.ddr_data[0][2] = 0x40000000;
	bw.cnoc_commands = 1;
	bw.cnoc_wait = 1;
	bw.cnoc_address[0] = rpmh_resource("CN0", NULL, NULL);
	bw.cnoc_data[0][0] = 0x40000000;
	bw.cnoc_data[1][0] = 0x60000001;
	printf("adreno: %u: RPMh's bus resources: SH0 %#x, MC0 %#x, ACV %#x, CN0 %#x (Linux has 0x50004, 0x50000, 0x50088, "
	    "0x5006c)\n", step, bw.ddr_address[0], bw.ddr_address[1], bw.ddr_address[2], bw.cnoc_address[0]);
	if (bw.ddr_address[0] == 0 || bw.ddr_address[1] == 0 || bw.ddr_address[2] == 0 || bw.cnoc_address[0] == 0) {
		return false;
	}

	if (PE_parse_boot_argn("adreno_speed", &speed, sizeof(speed)) && speed >= 1 && speed < perf.gpu_levels) {
		vote[2] = speed;
	}
	core_khz = speeds[vote[2]].khz;
	printf("adreno: %u: the speed wanted: %u MHz\n", step, core_khz / 1000);
	announce("send the GMU its tables (speeds and supply levels, bus votes), \"start\", and the speed wanted; "
	    "from here on it casts votes in RPMh by itself");
	if (!hfi_send("the table of speeds", HFI_PERF_TABLE, &perf.header, sizeof(perf) / 4) ||
	    !hfi_send("the table of bus votes", HFI_BW_TABLE, &bw.header, sizeof(bw) / 4) ||
	    !hfi_send("\"start the core firmware\"", HFI_CORE_FW_START, core_start, 2) ||
	    !hfi_send("the speed wanted", HFI_GX_BW_PERF_VOTE, vote, 4)) {
		return false;
	}

	announce("ask the GMU to power the 3D core and keep it powered");
	get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	put(&gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, GMU_CORE_REQUEST);
	for (int i = 0; i < 5000 && !(granted & GMU_CORE_GRANTED); i++) {
		sleep_us(100);
		granted = rd(gmu.base + GMU_GMU2HOST_INTR_INFO);
	}
	core_is_on = true;                      /* asked for, at least: to be given back */
	put(&gmu, "gmu2host_intr_clr", GMU_GMU2HOST_INTR_CLR, GMU_CORE_GRANTED);
	get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
	get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	get(&gmu, "rpmh_power_state", GMU_RPMH_POWER_STATE);
	if (!(granted & GMU_CORE_GRANTED) || (rd(gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS) & 0xc0) != 0) {
		printf("adreno: %u: the GMU does not power the 3D core (gmu2host_intr_info %#x, fw_init_result %#x)\n", step,
		    granted, rd(gmu.base + GMU_CM3_FW_INIT_RESULT));
		space_faulted(&gmu_space);
		return false;
	}
	if (!hfi_send("\"start\"", HFI_START, start, 1)) {
		return false;
	}
	printf("adreno: %u: measured: the 3D core's clock runs at %u Hz (%u MHz was asked for), the GMU's in it at %u Hz\n", step,
	    measure_quietly(GPUCC_DEBUG_GX_GFX3D), core_khz / 1000, measure_quietly(GPUCC_DEBUG_GX_GMU));

	announce("read registers of the 3D core itself: the first time it has power");
	get(&gpu, "rbbm_status", RBBM_STATUS);
	get(&gpu, "rbbm_int_0_status", RBBM_INT_0_STATUS);
	get(&gpu, "rbbm_clock_cntl", RBBM_CLOCK_CNTL);
	get(&gpu, "cp_rb_base", CP_RB_BASE);
	printf("adreno: %u: THE 3D CORE HAS POWER AND ANSWERS\n", step);
	return !space_faulted(&gmu_space);
}

/* ---- step 18: the 3D core's memory and its microcode -------------------------------------------------------- */

/*
 * The 3D core takes its orders as words in a ring of memory, which a small processor inside it
 * ("SQE", with microcode of its own: a660_sqe.fw) reads up to where a register says we have
 * written. Like the GMU it reaches memory through the SMMU: stream 0, to which this gives
 * context 0, with tables of ours that hold the ring, the microcode and later what is drawn into.
 * What is written to the core's registers before its processor is started, and in what order,
 * is Linux's a6xx_gpu.c hw_init for this GPU, less what only matters once it draws (clock gating,
 * the protection of registers against user programs' commands, counters).
 */
#define CORE_STREAM             0
#define CORE_MATCH              0
#define PTE_CORE                (PTE_GMU | PTE_UNPRIVILEGED)
#define PTE_READ_ONLY           (1ull << 7)     /* Linux gives the core its microcode so (MSM_BO_GPU_READONLY) */
#define CORE_RING_ADDRESS       0x01000000u
#define CORE_RING_SIZE          0x8000u         /* Linux's; 8192 words */
#define CORE_SQE_ADDRESS        0x01100000u
#define CORE_SCRATCH_ADDRESS    0x01200000u
#define CORE_PWRUP_ADDRESS      0x01300000u
#define CORE_TARGET_ADDRESS     0x10000000u
#define CORE_NOWHERE            0x7f000000u     /* never given anything */

#define GBIF_QSB_SIDE0          (4 * 0x03)      /* of the bus interface (step 6) */
#define RBBM_GBIF_CLIENT_QOS_CNTL GPU_WORD(0x0011)
#define RBBM_GBIF_HALT          GPU_WORD(0x0016)
#define RBBM_GBIF_HALT_ACK      GPU_WORD(0x0017)
#define RBBM_INTERFACE_HANG_INT_CNTL GPU_WORD(0x001f)
#define RBBM_PERFCTR_CNTL       GPU_WORD(0x0500)
#define RBBM_PERFCTR_GPU_BUSY_MASKED GPU_WORD(0x050b)
#define CP_RB_CNTL              GPU_WORD(0x0802)
#define CP_RB_RPTR              GPU_WORD(0x0806)
#define CP_RB_WPTR              GPU_WORD(0x0807)
#define CP_SQE_CNTL             GPU_WORD(0x0808)
#define CP_HW_FAULT             GPU_WORD(0x0821)
#define CP_INTERRUPT_STATUS     GPU_WORD(0x0823)
#define CP_PROTECT_STATUS       GPU_WORD(0x0824)
#define CP_SQE_INSTR_BASE       GPU_WORD(0x0830)
#define CP_CHICKEN_DBG          GPU_WORD(0x0841)
#define CP_ADDR_MODE_CNTL       GPU_WORD(0x0842)
#define CP_APRIV_CNTL           GPU_WORD(0x0844)
#define CP_ROQ_THRESHOLDS_1     GPU_WORD(0x08c1)
#define CP_ROQ_THRESHOLDS_2     GPU_WORD(0x08c2)
#define CP_MEM_POOL_SIZE        GPU_WORD(0x08c3)
#define CP_AHB_CNTL             GPU_WORD(0x098d)
#define CP_LPAC_PROG_FIFO_SIZE  GPU_WORD(0x0b34)
#define UCHE_WRITE_RANGE_MAX    GPU_WORD(0x0e05)
#define UCHE_WRITE_THRU_BASE    GPU_WORD(0x0e07)
#define UCHE_TRAP_BASE          GPU_WORD(0x0e09)
#define UCHE_CACHE_WAYS         GPU_WORD(0x0e17)
#define UCHE_FILTER_CNTL        GPU_WORD(0x0e18)
#define UCHE_CLIENT_PF          GPU_WORD(0x0e19)
#define RB_DBG_ECO_CNTL         GPU_WORD(0x8e04)
#define PC_DBG_ECO_CNTL         GPU_WORD(0x9e00)
#define RBBM_SECVID_TSB_TRUSTED_BASE GPU_WORD(0xf800)
#define RBBM_SECVID_TSB_TRUSTED_SIZE GPU_WORD(0xf802)
#define RBBM_SECVID_TSB_CNTL    GPU_WORD(0xf803)
#define RBBM_SECVID_TSB_ADDR_MODE_CNTL GPU_WORD(0xf810)
#define CP_RB_CNTL_VALUE        (12u | 2u << 8 | 1u << 27)      /* 2^12 pairs of words; do not copy the read position to memory */

/* commands (Mesa's adreno_pm4.xml); a packet is a header word and so many more */
#define CP_NOP                  0x10
#define CP_WAIT_FOR_IDLE        0x26
#define CP_BLIT                 0x2c
#define CP_MEM_WRITE            0x3d
#define CP_EVENT_WRITE          0x46
#define CP_ME_INIT              0x48
#define CP_SET_MARKER           0x65
#define CP_SET_SECURE_MODE      0x66

/*
 * Linux (qcom_adreno_smmu_write_sctlr): after a fault the core's other requests are served, or it
 * hangs. And the core has a second stream, 1 (dt: gfx3d_lpac; Linux's sc7280.dtsi gives the GPU
 * both): once started, the microcode starts a second command processor ("LPAC"), which fetches
 * its own part of the microcode as that stream at once -- seen on the phone as a request for
 * 0x7e60 into the microcode, refused by an empty context given to stream 1 (adreno_stream1=2).
 * With nothing at all set up for stream 1 the phone resets without a word the moment the
 * command processor is started (adreno_stream1=0); a start with the microcode nowhere
 * (adreno_blind=1) does not get that far.
 */
#define SMMU_SCTLR_SERVE_AFTER_FAULT (1u << 8)
static struct gpu_space core_space = {
	.name = "the 3D core", .context = 0, .control = SMMU_SCTLR_SERVE_AFTER_FAULT,
	.free_head = -1, .retire_head = -1, .lists_inited = true,
};
/* adreno_stream1=2: the second stream gets a context of its own with nothing in it, to see what it asks for */
static struct gpu_space second_space = {
	.name = "the 3D core's second stream", .context = 2, .control = SMMU_SCTLR_SERVE_AFTER_FAULT,
	.free_head = -1, .retire_head = -1, .lists_inited = true,
};
#define SECOND_MATCH            2
static bool second_space_is_on, second_stream_is_on;
static struct gpu_block core_ring, core_ring1, core_sqe, core_scratch, core_pwrup, core_target;
static bool core_space_is_on, core_runs, zap_is_loaded;
#define RING_WORDS              (CORE_RING_SIZE / 4)
static uint32_t ring_at;                /* where the next word goes: the ring goes round */
static uint32_t ring1_at;               /* ring 1 write pointer (when Gen8 2-ring preemption is active) */
static uint32_t ring_sent;              /* up to where the core has been told to read */
static struct gpu_block *ring_cur_block = &core_ring;
static uint32_t *ring_cur_pos = &ring_at;

static uint32_t
odd_parity(uint32_t v)
{
	return 0x9669 >> (0xf & (v ^ v >> 4 ^ v >> 8 ^ v >> 12 ^ v >> 16 ^ v >> 20 ^ v >> 24 ^ v >> 28)) & 1;
}

static void
ring(uint32_t word)
{
	((uint32_t *)ring_cur_block->memory)[*ring_cur_pos] = word;
	*ring_cur_pos = (*ring_cur_pos + 1) % RING_WORDS;
}

/* The header of a command with so many words after it. */
static void
ring_command(uint32_t command, uint32_t words)
{
	ring(7u << 28 | words | odd_parity(words) << 15 | command << 16 | odd_parity(command) << 23);
}

/* A register of the 3D core (by its word number) written by command, in the order of the other commands. */
static void
ring_register(uint32_t number, uint32_t value)
{
	ring(4u << 28 | 1 | odd_parity(1) << 7 | number << 8 | odd_parity(number) << 27);
	ring(value);
}

/* What has been written to the ring since the last time: out to memory, and the core told how far to read. */
static bool
ring_send(void)
{
	if (ring_at >= ring_sent) {
		to_memory(core_ring.memory + 4 * ring_sent, 4 * (ring_at - ring_sent));
	} else {
		to_memory(core_ring.memory + 4 * ring_sent, 4 * (RING_WORDS - ring_sent));
		to_memory(core_ring.memory, 4 * ring_at);
	}
	if (is_gen8()) {
		if (!g8_fenced_write(G8_CP_RB_WPTR, ring_at, G8_AHB_FENCE_WRITEDROPPED0)) {
			return false;
		}
	} else {
		wr(gpu.base + CP_RB_WPTR, ring_at);
	}
	ring_sent = ring_at;
	return true;
}

/* Let the 3D core have what is in the ring, and wait until it has taken all of it and rests. */
static bool
ring_run(const char *what)
{
	uint32_t taken = ~0u, status = ~0u;
	const uint32_t rptr_reg = is_gen8() ? GPU_WORD(G8_CP_RB_RPTR) : CP_RB_RPTR;
	const uint32_t rbbm_reg = is_gen8() ? GPU_WORD(G8_RBBM_STATUS) : RBBM_STATUS;

	printf("adreno: %u: about to have the 3D core %s: the ring up to word %u\n", step, what, ring_at);
	snprintf(last_write, sizeof(last_write), "step %u had the 3D core %s", step, what);
	hold(true);
	if (!ring_send()) {
		printf("adreno: %u: Gen8 WPTR fenced write failed while starting %s (ring %u -> %u)\n", step, what, ring_sent,
		    ring_at);
		ring_at = ring_sent;
		return false;
	}
	for (int i = 0; i < 20000 && (taken != ring_at || (status & ~1u)); i++) {
		sleep_us(100);
		taken = rd(gpu.base + rptr_reg);
		status = rd(gpu.base + rbbm_reg);
	}
	if (is_gen8()) {
		uint32_t fault, protect;

		g8_aperture(0, 1);
		fault = rd(gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE));
		protect = rd(gpu.base + GPU_WORD(G8_CP_PROTECT_STATUS_PIPE));
		g8_aperture_default();
		if (taken == ring_at && !(status & ~1u) && fault == 0 && !space_faulted(&core_space)) {
			printf("adreno: %u: Gen8 3D core done (rptr %u, status %#x)\n", step, taken, status);
			return true;
		}
		printf("adreno: %u: Gen8 3D core stalled: rptr %u/%u, status %#x, rbbm_int %#x, cp_fault %#x, cp_protect %#x\n",
		    step, taken, ring_at, status, rd(gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS)), fault, protect);
		space_faulted(&core_space);
		return false;
	}
	if (taken == ring_at && !(status & ~1u) && rd(gpu.base + CP_HW_FAULT) == 0 && !space_faulted(&core_space)) {
		printf("adreno: %u: the 3D core has done it (ring read up to %u, status %#x)\n", step, taken, status);
		return true;
	}
	printf("adreno: %u: the 3D core does not get through: ring read up to %u of %u, status %#x, interrupts %#x, "
	    "command processor: fault %#x, interrupts %#x, protection %#x\n", step, taken, ring_at, status,
	    rd(gpu.base + RBBM_INT_0_STATUS), rd(gpu.base + CP_HW_FAULT), rd(gpu.base + CP_INTERRUPT_STATUS),
	    rd(gpu.base + CP_PROTECT_STATUS));
	space_faulted(&core_space);
	return false;
}

static void
put64(struct block *b, const char *name, uint32_t offset, uint64_t value)
{
	put(b, name, offset, (uint32_t)value);
	put(b, name, offset + 4, (uint32_t)(value >> 32));
}

static bool
step_core_space(void)
{
	const uint8_t *microcode;
	uint64_t size = 0;
	uint32_t stream1 = 1, private = 0;
	uint64_t kernels;

	if (!cx_ready() || !core_is_on) {
		return false;
	}
	PE_parse_boot_argn("adreno_stream1", &stream1, sizeof(stream1));
	/*
	 * gpu_private=1: the ring and the page of fences for the core's privileged accesses alone, as Linux maps them
	 * (MSM_BO_MAP_PRIV): CP_APRIV_CNTL makes the ring's own fetches and writes privileged, and a program's command buffer,
	 * run unprivileged, then cannot write into the ring or forge a fence. Off by default until a phone has run with it.
	 */
	PE_parse_boot_argn("gpu_private", &private, sizeof(private));
	kernels = private ? pte_gmu() : pte_core();
	if (private) {
		printf("adreno: gpu_private=1: the ring and the fences are the core's privileged accesses' alone\n");
	}
	if (is_gen8()) {
		uint64_t answer = 0;

		announce("allocate Gen8 3D core ring, SQE microcode (gen80200_sqe.fw), scratch and pwrup_reglist, and enable CB0");
		microcode = image_file(gpu_profile ? gpu_profile->firmware_directory : "fw", "gen80200_sqe.fw", &size);
		if (microcode == NULL || size < 8 || size > 0x40000 ||
		    !block_new(&core_space, &core_ring, CORE_RING_ADDRESS, CORE_RING_SIZE, kernels) ||
		    !block_new(&core_space, &core_sqe, CORE_SQE_ADDRESS, (uint32_t)size - 4, pte_core() | PTE_READ_ONLY) ||
		    !block_new(&core_space, &core_scratch, CORE_SCRATCH_ADDRESS, 4096, kernels) ||
		    !block_new(&core_space, &core_pwrup, CORE_PWRUP_ADDRESS, 4096, kernels)) {
			return false;
		}
		memcpy((void *)core_sqe.memory, microcode + 4, size - 4);
		to_memory(core_sqe.memory, core_sqe.size);

		/* Best-effort QSMMU-v500 WAIT_FOR_SAFE toggle + required SMMU aperture assignment for CB0. */
		if (scm("qsmmu500_wait_safe_toggle(0)", SCM_FAST | SCM_64 | SCM_SIP | SCM_QSMMU500_WAIT_SAFE, SCM_TWO_VALUES, 2,
		    0, 0, &answer) != 0) {
			printf("adreno: %u: qsmmu500_wait_safe_toggle returned non-zero (continuing)\n", step);
		}
		answer = ~0ull;
		if (scm4("set_smmu_aperture(CB0)", SCM_64 | SCM_SIP | SCM_SET_SMMU_APERTURE, SCM_FOUR_VALUES,
		    0xffff0000u | (core_space.context & 0xffu), 0xffffffffu, 0xffffffffu, 0xffffffffu, &answer) != 0) {
			printf("adreno: %u: TrustZone refused set_smmu_aperture for CB%u\n", step, core_space.context);
			return false;
		}
		if (!smmu_layout()) {
			return false;
		}
		core_space_is_on = true;
		if (!space_on(&core_space, CORE_MATCH, CORE_STREAM)) {
			return false;
		}
		if (stream1 == 2) {
			if ((second_space.root = space_new_table(&second_space)) == NULL) {
				return false;
			}
			second_space_is_on = true;
			if (!space_on(&second_space, SECOND_MATCH, 1)) {
				return false;
			}
		} else if (stream1 == 1) {
			second_stream_is_on = true;
			if (!space_stream(&core_space, SECOND_MATCH, 1)) {
				return false;
			}
		}
		get(&gpu, "rbbm_status", GPU_WORD(G8_RBBM_STATUS));
		return !space_faulted(&core_space);
	}
	announce("make the 3D core's memory: its ring, its microcode (fw/a660_sqe.fw), a page to try writing to");
	microcode = image_file(gpu_profile ? gpu_profile->firmware_directory : "fw", "a660_sqe.fw", &size);
	if (microcode == NULL || size < 8 || size > 0x40000 ||
	    !block_new(&core_space, &core_ring, CORE_RING_ADDRESS, CORE_RING_SIZE, kernels) ||
	    !block_new(&core_space, &core_sqe, CORE_SQE_ADDRESS, (uint32_t)size - 4, PTE_CORE | PTE_READ_ONLY) ||
	    !block_new(&core_space, &core_scratch, CORE_SCRATCH_ADDRESS, 4096, kernels)) {
		return false;
	}
	memcpy((void *)core_sqe.memory, microcode + 4, size - 4);       /* the file's first word is not microcode */
	to_memory(core_sqe.memory, core_sqe.size);

	announce("give the SMMU's context 0 these tables and send the 3D core's requests (stream 0) through it");
	core_space_is_on = true;
	if (!space_on(&core_space, CORE_MATCH, CORE_STREAM)) {
		return false;
	}
	if (stream1 == 2) {
		if ((second_space.root = space_new_table(&second_space)) == NULL) {
			return false;
		}
		second_space_is_on = true;
		if (!space_on(&second_space, SECOND_MATCH, 1)) {
			return false;
		}
	} else if (stream1 == 1) {
		second_stream_is_on = true;
		if (!space_stream(&core_space, SECOND_MATCH, 1)) {
			return false;
		}
	}
	get(&gpu, "rbbm_status", RBBM_STATUS);
	return !space_faulted(&core_space);
}

/* ---- step 19: the zap shader, loaded -------------------------------------------------------------------- */

/*
 * The rest of what Linux does with the zap shader (mdt_loader.c: qcom_mdt_pas_init,
 * qcom_mdt_load; adreno_gpu.c: zap_shader_load_mdt): after the header (step 12), TrustZone is
 * told where the image will be -- the two pages the device tree reserves for it
 * (reserved-memory gpu_micro_code@8b71a000, the zap-shader node's memory-region) --, the image's
 * one segment (the file a660_zap.b02, relocatable: at the start of that memory) is put there,
 * and TrustZone is asked to authenticate it and run it. The vendor's driver does this before it
 * starts the 3D core's command processor (a6xx_rb_start: a6xx_microcode_load), Linux after;
 * this phone's own order is kept. Once that is done the memory is TrustZone's, and nothing
 * here can see whether it is so; to write there again would be the end of the run. Our kernels
 * come and go without the phone restarting, so a kernel leaves no zap shader behind: when it
 * gives the GPU back it has TrustZone take the shader away again (gpu_block_stop(); the
 * vendor's driver does the same when it is unloaded: kgsl_zap_shader_unload), and the next one
 * loads it as if the phone had just started. A kernel that did not end in order cannot have
 * done that. So the same request is made here first: TrustZone answers it with success whether
 * it had a shader or not, and hands the memory back cleared (it then reads as zeroes). Should
 * it ever refuse, and then refuse the header or the place too, that is taken to mean that it
 * has a zap shader from before and keeps it: it is used as it is, and nothing is written.
 * (Step 21 is what tells whether the 3D core gets out of secure mode with it.) There was a
 * boot-arg adreno_zap=0 for the second and later runs of a started phone; nothing reads it now.
 */
#define ZAP_MEMORY              0x8b71a000ull
#define ZAP_MEMORY_SIZE         0x2000u

/* SM8850 QTEE PIL error when PAS_SHUTDOWN(13) is called on a cold boot before any PAS_INIT_IMAGE(13). */
#define G8_TZ_PIL_NOT_INITIALIZED       (-0x300048)

/* TrustZone is to give the zap shader up, and its memory with it. */
static bool
zap_unload_raw(int32_t *rc_out, uint64_t *answer_out)
{
	uint64_t answer = ~0ull;
	int32_t rc;

	rc = scm("to give up the zap shader", SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_GPU, 0, 0, &answer);
	if (rc_out != NULL) {
		*rc_out = rc;
	}
	if (answer_out != NULL) {
		*answer_out = answer;
	}
	return rc == 0 && answer == 0;
}

static bool
zap_unload(void)
{
	return zap_unload_raw(NULL, NULL);
}

/*
 * Authenticate and start the Gen8 unified MBN zap shader (PAS 13).
 * In msm_kgsl.ko (`gen8_start` -> `gen8_rb_start`), RBBM_SECVID_TSB_* (`0xf800..0xf803`) are
 * written and CP_ME_INIT completes strictly BEFORE `adreno_zap_shader_load()` runs, and
 * CP_SET_SECURE_MODE(0) runs immediately after. Calling PAS_AUTH_AND_RESET(13) before writing
 * RBBM_SECVID_TSB_* locks those secure registers behind XPU and causes a 900E bus reset.
 */
static bool
gen8_zap_load_now(void)
{
	const uint8_t *segment;
	volatile uint8_t *memory;
	uint64_t size = 0, header = 0, answer = ~0ull;
	uint32_t min_paddr = 0, setup_size = 0, phoff = 0;
	uint16_t phnum = 0;

	if (gpu_profile == NULL || gpu_profile->zap_memory == 0 || gpu_profile->zap_size == 0) {
		printf("adreno: %u: Gen8 board has no zap_memory/zap_size configured\n", step);
		return false;
	}
	announce("unload any previous zap shader, authenticate gen80200_zap.mbn metadata, setup carveout, copy PT_LOAD, and start PAS 13");
	printf("adreno: %u: %s\n", step, zap_unload() ? "TrustZone gave up previous zap shader" :
	    "TrustZone did not give up previous zap shader");
	segment = image_file(gpu_profile->firmware_directory, "gen80200_zap.mbn", &size);
	if (segment == NULL || !gen8_zap_parse(segment, size, &header, &min_paddr, &setup_size)) {
		return false;
	}
	if (setup_size == 0 || setup_size > gpu_profile->zap_size) {
		printf("adreno: %u: Gen8 zap setup_size %#x exceeds carveout %#x\n", step, setup_size,
		    gpu_profile->zap_size);
		return false;
	}
	if (scm("to take Gen8 zap signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_GPU,
	    header, 0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone refused Gen8 zap signature (%#llx)\n", step, answer);
		if (gpu_profile->zap_must_authenticate) {
			return false;
		}
		zap_is_loaded = true;
		return true;
	}
	/* XPU ordering: PAS_MEM_SETUP must succeed BEFORE mapping or touching the carveout. */
	if (scm("Gen8 zap PAS_MEM_SETUP", SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_GPU,
	    gpu_profile->zap_memory, setup_size, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone refused Gen8 PAS_MEM_SETUP (%#llx)\n", step, answer);
		if (gpu_profile->zap_must_authenticate) {
			return false;
		}
		zap_is_loaded = true;
		return true;
	}
	memory = (volatile uint8_t *)ml_io_map_wcomb(gpu_profile->zap_memory, setup_size);
	if (memory == NULL) {
		return false;
	}
	for (uint32_t i = 0; i < setup_size; i++) {
		memory[i] = 0;
	}
	memcpy(&phoff, segment + 28, sizeof(phoff));
	memcpy(&phnum, segment + 44, sizeof(phnum));
	for (uint16_t i = 0; i < phnum; i++) {
		struct elf32_phdr_qcom ph;

		memcpy(&ph, segment + phoff + (uint64_t)i * 32u, sizeof(ph));
		if (gen8_zap_is_load_segment(&ph) && ph.filesz > 0) {
			uint64_t dst;

			if (ph.paddr < min_paddr || (uint64_t)ph.offset + ph.filesz > size) {
				printf("adreno: %u: Gen8 zap segment %u out of load/file bounds\n", step, i);
				return false;
			}
			dst = (uint64_t)ph.paddr - min_paddr;
			if (dst > setup_size || ph.filesz > setup_size - dst) {
				printf("adreno: %u: Gen8 zap segment %u exceeds carveout (%#llx + %#x > %#x)\n", step, i,
				    dst, ph.filesz, setup_size);
				return false;
			}
			for (uint32_t j = 0; j < ph.filesz; j++) {
				memory[dst + j] = segment[ph.offset + j];
			}
		}
	}
	hakios_barrier();
	if (scm("Gen8 zap PAS_AUTH_AND_RESET", SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0,
	    0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone refused Gen8 PAS_AUTH_AND_RESET (%#llx)\n", step, answer);
		return false;
	}
	printf("adreno: %u: GEN8 ZAP SHADER AUTHENTICATED AND STARTED\n", step);
	zap_is_loaded = true;
	return true;
}

static bool
step_zap_load(void)
{
	const uint8_t *segment;
	volatile uint8_t *memory;
	uint64_t size = 0, header = 0, answer = ~0ull;

	if (!cx_ready() || !core_is_on) {
		return false;
	}
	if (is_gen8()) {
		uint32_t min_paddr = 0, setup_size = 0;
		int32_t unload_rc = 0;
		uint64_t unload_ans = ~0ull;

		if (gpu_profile == NULL || gpu_profile->zap_memory == 0 || gpu_profile->zap_size == 0) {
			printf("adreno: %u: Gen8 board has no zap_memory/zap_size configured\n", step);
			return false;
		}
		announce("unload any previous Gen8 zap shader and verify gen80200_zap.mbn (authentication deferred until after CP_ME_INIT)");
		if (zap_unload_raw(&unload_rc, &unload_ans)) {
			printf("adreno: %u: TrustZone gave up previous zap shader\n", step);
			zap_is_loaded = false;
			segment = image_file(gpu_profile->firmware_directory, "gen80200_zap.mbn", &size);
			if (segment == NULL || !gen8_zap_parse(segment, size, NULL, &min_paddr, &setup_size)) {
				return false;
			}
			if (setup_size == 0 || setup_size > gpu_profile->zap_size) {
				printf("adreno: %u: Gen8 zap setup_size %#x exceeds carveout %#x\n", step, setup_size,
				    gpu_profile->zap_size);
				return false;
			}
		} else if (unload_rc == G8_TZ_PIL_NOT_INITIALIZED && unload_ans == 0) {
			/*
			 * On a fresh cold boot where PAS 13 has never had PAS_INIT_IMAGE called since SoC reset
			 * (e.g. `gpu=1` skips step 12), SM8850 QTEE rejects PAS_SHUTDOWN(13) with -0x300048
			 * (-3145800). Verify PAS 13 is uninitialized rather than stuck active by validating only
			 * the signed metadata header via PAS_INIT_IMAGE(13) and immediately requiring
			 * PAS_SHUTDOWN(13) to return 0 before allowing step 20 RBBM_SECVID_TSB_* writes.
			 */
			segment = image_file(gpu_profile->firmware_directory, "gen80200_zap.mbn", &size);
			if (segment == NULL || !gen8_zap_parse(segment, size, &header, &min_paddr, &setup_size)) {
				return false;
			}
			if (setup_size == 0 || setup_size > gpu_profile->zap_size) {
				printf("adreno: %u: Gen8 zap setup_size %#x exceeds carveout %#x\n", step, setup_size,
				    gpu_profile->zap_size);
				return false;
			}
			answer = ~0ull;
			if (scm("to probe Gen8 zap signature on cold boot", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE,
			    SCM_VALUE_AND_BUFFER, PAS_GPU, header, 0, &answer) != 0 || answer != 0 || !zap_unload()) {
				printf("adreno: %u: TrustZone cold-boot zap probe/shutdown failed: refusing to proceed to TSB setup\n",
				    step);
				zap_is_loaded = true;
				return false;
			}
			printf("adreno: %u: TrustZone accepted cold-boot zap header and confirmed PAS 13 shutdown\n", step);
			zap_is_loaded = false;
		} else {
			printf("adreno: %u: TrustZone did not give up previous Gen8 zap shader: refusing to proceed to TSB setup\n",
			    step);
			zap_is_loaded = true;
			return false;
		}
		printf("adreno: %u: Gen8 zap shader verified (%#x bytes) and deferred until step 21 (after CP_ME_INIT)\n",
		    step, setup_size);
		return true;
	}
	announce("ask TrustZone to give up a zap shader that a kernel before this one may have left");
	printf("adreno: %u: %s\n", step, zap_unload() ? "TrustZone has given up what it had (it says so with none, too)" :
	    "TRUSTZONE DOES NOT GIVE IT UP: the next answers tell whether it keeps one");
	segment = image_file(gpu_profile ? gpu_profile->firmware_directory : "fw", "a660_zap.b02", &size);
	if (segment == NULL || size == 0 || size > 0x1000) {
		return false;
	}
	announce("hand the zap shader's header to TrustZone, tell it where the image goes, put the image there, and ask "
	    "TrustZone to authenticate and run it");
	if (!zap_header(&header)) {
		return false;
	}
	if (scm("to take the zap shader's signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_GPU,
	    header, 0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not take the signature (%#llx)\n", step, answer);
		if (gpu_profile != NULL && gpu_profile->zap_must_authenticate) {
			printf("adreno: %s: authentication not confirmed; GPU startup stops\n", gpu_profile->board);
			return false;
		}
		printf("adreno: using the zap shader presumed to remain from before\n");
		zap_is_loaded = true;
		return true;
	}
	if (scm("where the image will be", SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_GPU, ZAP_MEMORY, 0x1000,
	    &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not take the place (%#llx)\n", step, answer);
		if (gpu_profile != NULL && gpu_profile->zap_must_authenticate) {
			printf("adreno: %s: zap memory setup not confirmed; GPU startup stops\n", gpu_profile->board);
			return false;
		}
		printf("adreno: using the zap shader presumed to remain from before\n");
		zap_is_loaded = true;
		return true;
	}
	/* (the memory is looked at only now: TrustZone has just said that it is not its own) */
	memory = (volatile uint8_t *)ml_io_map_wcomb(ZAP_MEMORY, ZAP_MEMORY_SIZE);
	printf("adreno: %u: the reserved memory begins %02x %02x %02x %02x, the zap shader %02x %02x %02x %02x\n", step,
	    memory[0], memory[1], memory[2], memory[3], size > 0 ? segment[0] : 0, size > 1 ? segment[1] : 0,
	    size > 2 ? segment[2] : 0, size > 3 ? segment[3] : 0);     /* (a file of fewer than four bytes: not read past) */
	printf("adreno: %u: about to write %llu bytes at %#llx\n", step, size, ZAP_MEMORY);
	snprintf(last_write, sizeof(last_write), "step %u wrote the zap shader into memory at %#llx", step, ZAP_MEMORY);
	hold(true);
	for (uint64_t i = 0; i < 0x1000; i++) {
		memory[i] = i < size ? segment[i] : 0;
	}
	hakios_barrier();
	if (scm("to authenticate the zap shader and run it", SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0,
	    0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone does not authenticate the zap shader (%#llx)\n", step, answer);
		return false;
	}
	printf("adreno: %u: TRUSTZONE HAS AUTHENTICATED AND STARTED THE ZAP SHADER\n", step);
	zap_is_loaded = true;
	return true;
}

/* ---- step 20: the 3D core's registers, its command processor started, its first command ------------------- */

/*
 * Which of the GPU's registers the command buffers of programs may write (and read): Linux's a660_protect_regs
 * (a6xx_catalog.c; the 7c+ Gen 3, this GPU's chip ID, has the A660's), written as a6xx_set_cp_protect() writes them:
 * 48 slots, the last range open to the end. The command processor reaches every register of the GPU block with its
 * register writes, the GMU's, the GPU's clock controller and its SMMU among them; unprotected, one stray write --
 * a command buffer read before it was all in memory, a program's mistake -- can switch off a clock or a power switch
 * under the core's bus, which stops the bus and every core of the SoC behind it. Protected, it is a fault of the
 * command processor (cp_protect_status, in the report of a submission that does not come back). Boot-arg
 * adreno_protect=0 leaves the protection off, as before.
 */
#define CP_PROTECT_CNTL         GPU_WORD(0x084f)
#define CP_PROTECT(n)           GPU_WORD(0x0850 + (n))
#define CP_PROTECT_SLOTS        48
#define PROTECT_RDONLY(reg, len) ((((uint32_t)(len) & 0x3fff) << 18) | ((reg) & 0x3ffff))
#define PROTECT_NORDWR(reg, len) (1u << 31 | PROTECT_RDONLY(reg, len))
static const uint32_t cp_protect[] = {
	PROTECT_RDONLY(0x00000, 0x04ff), PROTECT_RDONLY(0x00501, 0x0005), PROTECT_RDONLY(0x0050b, 0x02f4),
	PROTECT_NORDWR(0x0050e, 0x0000), PROTECT_NORDWR(0x00510, 0x0000), PROTECT_NORDWR(0x00534, 0x0000),
	PROTECT_NORDWR(0x00800, 0x0082), PROTECT_NORDWR(0x008a0, 0x0008), PROTECT_NORDWR(0x008ab, 0x0024),
	PROTECT_RDONLY(0x008de, 0x00ae), PROTECT_NORDWR(0x00900, 0x004d), PROTECT_NORDWR(0x0098d, 0x0272),
	PROTECT_NORDWR(0x00e00, 0x0001), PROTECT_NORDWR(0x00e03, 0x000c), PROTECT_NORDWR(0x03c00, 0x00c3),
	PROTECT_RDONLY(0x03cc4, 0x1fff), PROTECT_NORDWR(0x08630, 0x01cf), PROTECT_NORDWR(0x08e00, 0x0000),
	PROTECT_NORDWR(0x08e08, 0x0000), PROTECT_NORDWR(0x08e50, 0x001f), PROTECT_NORDWR(0x08e80, 0x027f),
	PROTECT_NORDWR(0x09624, 0x01db), PROTECT_NORDWR(0x09e60, 0x0011), PROTECT_NORDWR(0x09e78, 0x0187),
	PROTECT_NORDWR(0x0a630, 0x01cf), PROTECT_NORDWR(0x0ae02, 0x0000), PROTECT_NORDWR(0x0ae50, 0x012f),
	PROTECT_NORDWR(0x0b604, 0x0000), PROTECT_NORDWR(0x0b608, 0x0006), PROTECT_NORDWR(0x0be02, 0x0001),
	PROTECT_NORDWR(0x0be20, 0x015f), PROTECT_NORDWR(0x0d000, 0x05ff), PROTECT_NORDWR(0x0f000, 0x0bff),
	PROTECT_RDONLY(0x0fc00, 0x1fff), PROTECT_NORDWR(0x18400, 0x1fff), PROTECT_NORDWR(0x1a400, 0x1fff),
	PROTECT_NORDWR(0x1f400, 0x0443), PROTECT_RDONLY(0x1f844, 0x007b), PROTECT_NORDWR(0x1f860, 0x0000),
	PROTECT_NORDWR(0x1f887, 0x001b),
	PROTECT_NORDWR(0x1f8c0, 0x0000),        /* (the last: to the end, LAST_SPAN_INF_RANGE) */
};

static void
core_protect(void)
{
	const unsigned count = sizeof(cp_protect) / sizeof(cp_protect[0]);
	uint32_t protect = 1;

	PE_parse_boot_argn("adreno_protect", &protect, sizeof(protect));
	if (!protect) {
		return;
	}
	put(&gpu, "cp_protect_cntl", CP_PROTECT_CNTL, 1u << 3 | 1u << 1 | 1u << 0);     /* infinite last span, fault, on */
	for (unsigned i = 0; i + 1 < count; i++) {
		put(&gpu, "cp_protect", CP_PROTECT(i), cp_protect[i]);
	}
	put(&gpu, "cp_protect", CP_PROTECT(CP_PROTECT_SLOTS - 1), cp_protect[count - 1]);
}

/* ---- Gen8 3D core tables (`gen8_start`, `gen8_patch_pwrup_reglist`, `gen8_hwcg_set`) ------------------- */

static const uint32_t gen8_bicubic_weights[19] = {
	0x3fe05ff4, 0x3fa0ebee, 0x3f5193ed, 0x3f0243f0, 0x00000000,
	0x3fd093e8, 0x3f4133dc, 0x3ea1dfdb, 0x3e0283e0, 0x0000ac2b,
	0x0000f01d, 0x00114412, 0x0021980a, 0x0051ec05, 0x0000380e,
	0x3ff09001, 0x3fc10bfa, 0x3f9193f7, 0x3f7227f7,
};

static const struct {
	uint32_t reg, val, pipe_mask;
} gen8_nonctxt_regs[] = {
	{ 0x0814, 0x00000101, 0x1 }, { 0x8702, 0x00000800, 0x6 }, { 0x8600, 0x00200000, 0x6 },
	{ 0x9e0a, 0x00000001, 0x6 }, { 0x9e0d, 0x10010000, 0x6 }, { 0x9e64, 0x00000002, 0x6 },
	{ 0x9e50, 0x00000003, 0x6 }, { 0x9f20, 0x00000200, 0x6 }, { 0x9e22, 0x00500000, 0x6 },
	{ 0x9e23, 0x00500050, 0x6 }, { 0x8e01, 0x00000060, 0x6 }, { 0x8e07, 0x00000068, 0x2 },
	{ 0x8e06, 0x00002200, 0x2 }, { 0x8e04, 0x00020000, 0x6 }, { 0x8e09, 0x12000000, 0x2 },
	{ 0x8f01, 0x00000007, 0x2 }, { 0x8f02, 0x00004000, 0x2 }, { 0x0440, 0x00000001, 0x1 },
	{ 0x0500, 0x00000001, 0x1 }, { 0x05ec, 0x00000001, 0x1 }, { 0x007d, 0x70809060, 0x1 },
	{ 0x007e, 0x30000000, 0x1 }, { 0x0010, 0x00000030, 0x1 }, { 0x0011, 0x00000030, 0x1 },
	{ 0x002f, 0x0fffffff, 0x1 }, { 0x0008, 0x22122212, 0x1 }, { 0x009d, 0x00000040, 0x1 },
	{ 0xae03, 0x04000000, 0x1 }, { 0xae05, 0x00000008, 0x1 }, { 0xae08, 0x00000008, 0x1 },
	{ 0xae09, 0x00c20800, 0x1 }, { 0xae0a, 0x00300000, 0x1 }, { 0xae0b, 0x00000020, 0x1 },
	{ 0xae0f, 0x0000003f, 0x1 }, { 0xae6c, 0x00004000, 0x1 }, { 0xae73, 0x00020000, 0x1 },
	{ 0xae74, 0x01000000, 0x1 }, { 0xae76, 0x00000080, 0x1 }, { 0xae6b, 0x00000080, 0x1 },
	{ 0xae6d, 0x0001ff00, 0x1 }, { 0xb600, 0x10100000, 0x1 }, { 0xb602, 0x04000720, 0x1 },
	{ 0x0e01, 0x80080000, 0x1 }, { 0x0f01, 0x00001000, 0x1 }, { 0x0f02, 0x00000800, 0x1 },
	{ 0x0e12, 0x010240e0, 0x1 }, { 0x0e10, 0x00000020, 0x1 }, { 0xa600, 0x00008000, 0x6 },
	{ 0xa639, 0x00500050, 0x6 }, { 0xa63a, 0x00600060, 0x6 }, { 0xa63b, 0x00200020, 0x6 },
	{ 0xa63c, 0x00000020, 0x6 }, { 0x9741, 0x00000001, 0x6 },
};
_Static_assert(sizeof(gen8_nonctxt_regs) / sizeof(gen8_nonctxt_regs[0]) == 53, "gen8 nonctxt_regs count");

static const struct {
	uint32_t protect_reg, start, end, no_read;
} gen8_protected_regs[] = {
	{ 0x850, 0x00008, 0x003a3, 0 }, { 0x851, 0x003b4, 0x0043f, 0 }, { 0x852, 0x00440, 0x0045f, 1 },
	{ 0x853, 0x00580, 0x005df, 0 }, { 0x854, 0x005e0, 0x006ff, 1 }, { 0x855, 0x0074a, 0x0074f, 0 },
	{ 0x856, 0x00759, 0x00774, 0 }, { 0x857, 0x00775, 0x0077f, 1 }, { 0x858, 0x00789, 0x00789, 0 },
	{ 0x859, 0x0078c, 0x0079f, 0 }, { 0x85a, 0x00800, 0x00829, 1 }, { 0x85b, 0x00837, 0x008e6, 1 },
	{ 0x85c, 0x008e7, 0x009b0, 0 }, { 0x85d, 0x008ec, 0x009af, 1 }, { 0x85e, 0x009b1, 0x00c01, 1 },
	{ 0x85f, 0x00c07, 0x00c0f, 1 }, { 0x860, 0x00ce0, 0x00ce1, 0 }, { 0x861, 0x00df0, 0x00df0, 0 },
	{ 0x862, 0x00df1, 0x00df1, 1 }, { 0x863, 0x00e01, 0x00e01, 1 }, { 0x864, 0x00e03, 0x02e02, 1 },
	{ 0x865, 0x03c00, 0x03cc5, 1 }, { 0x866, 0x03cc6, 0x03cff, 0 }, { 0x867, 0x03d00, 0x05cff, 1 },
	{ 0x868, 0x08600, 0x087ff, 1 }, { 0x869, 0x08e00, 0x08eff, 1 }, { 0x86a, 0x08f00, 0x08f00, 0 },
	{ 0x86b, 0x08f01, 0x090bf, 1 }, { 0x86c, 0x09600, 0x097ff, 1 }, { 0x86d, 0x0981a, 0x09aff, 0 },
	{ 0x86e, 0x09e00, 0x09fff, 1 }, { 0x86f, 0x0a600, 0x0a7ff, 1 }, { 0x870, 0x0a82e, 0x0a82e, 1 },
	{ 0x871, 0x0ae00, 0x0ae00, 1 }, { 0x872, 0x0ae02, 0x0ae06, 1 }, { 0x873, 0x0ae08, 0x0ae0e, 1 },
	{ 0x874, 0x0ae10, 0x0aecf, 1 }, { 0x875, 0x0aed0, 0x0aeff, 0 }, { 0x876, 0x0af00, 0x0b17f, 1 },
	{ 0x877, 0x0b600, 0x0d5ff, 1 }, { 0x878, 0x0dc00, 0x0fbff, 1 }, { 0x879, 0x0fc00, 0x11bff, 0 },
	{ 0x87a, 0x18400, 0x1843f, 1 }, { 0x87b, 0x18440, 0x1857f, 0 }, { 0x87c, 0x18580, 0x1a57f, 1 },
	{ 0x87d, 0x1b400, 0x1d3ff, 1 }, { 0x87e, 0x1f400, 0x1f877, 1 }, { 0x87f, 0x1f878, 0x1fd7f, 0 },
	{ 0x880, 0x1f930, 0x1fc59, 1 }, { 0x881, 0x1fd80, 0x21d7f, 1 }, { 0x882, 0x27800, 0x2787f, 1 },
	{ 0x883, 0x27880, 0x27c05, 0 }, { 0x884, 0x27882, 0x2788b, 1 }, { 0x88f, 0x27c06, 0x27c06, 1 },
};
_Static_assert(sizeof(gen8_protected_regs) / sizeof(gen8_protected_regs[0]) == 54, "gen8 protected_regs count");

static const uint32_t gen8_ifpc_pwrup_regs[] = {
	0x440, 0x5ec, 0xae02, 0xae03, 0xae05, 0xae08, 0xae09, 0xae0a, 0xae0b, 0xae0f,
	0x500, 0x58f, 0xae6c, 0xae73, 0xae74, 0xae76, 0xae12, 0xae13, 0x8b6,
	0x850, 0x851, 0x852, 0x853, 0x854, 0x855, 0x856, 0x857, 0x858, 0x859,
	0x85a, 0x85b, 0x85c, 0x85d, 0x85e, 0x85f, 0x860, 0x861, 0x862, 0x863,
	0x864, 0x865, 0x866, 0x867, 0x868, 0x869, 0x86a, 0x86b, 0x86c, 0x86d,
	0x86e, 0x86f, 0x870, 0x871, 0x872, 0x873, 0x874, 0x875, 0x876, 0x877,
	0x878, 0x879, 0x87a, 0x87b, 0x87c, 0x87d, 0x87e, 0x87f, 0x880, 0x881,
	0x882, 0x883, 0x884, 0x88f,
};
_Static_assert(sizeof(gen8_ifpc_pwrup_regs) / sizeof(gen8_ifpc_pwrup_regs[0]) == 73, "gen8 ifpc_pwrup_regs count");

static const uint32_t gen8_dyn_pwrup_regs[] = {
	0xae6b, 0xae6d, 0xe01, 0xe10, 0xe12, 0xf01, 0xf02, 0xe04, 0xf08, 0xf09,
	0xf0a, 0xf0b, 0xf06, 0xf07, 0xf04, 0xf05, 0xe16, 0xe06, 0xe07, 0xe08,
	0xe09, 0xe11, 0x8f00, 0xae10, 0xae11, 0xb604, 0xb600, 0xb602,
	0xb606, 0xb607, 0xb608, 0xb609, 0xb60a, 0xb60b, 0xb60c, 0xb60d, 0xb60e, 0xb60f,
	0xb610, 0xb611, 0xb612, 0xb613, 0xb614, 0xb615, 0xb616, 0xb617, 0xb618, 0xb619,
};
_Static_assert(sizeof(gen8_dyn_pwrup_regs) / sizeof(gen8_dyn_pwrup_regs[0]) == 48, "gen8 dyn_pwrup_regs count");

static const struct {
	uint32_t reg, pipe_mask;
} gen8_ext_pwrup_regs[] = {
	{ 0x8600, 0x06 }, { 0x8700, 0x06 }, { 0x8702, 0x06 }, { 0x9e0a, 0x06 }, { 0x9e50, 0x06 },
	{ 0x9f20, 0x06 }, { 0x9e22, 0x06 }, { 0x9e23, 0x06 }, { 0x9e64, 0x06 }, { 0x9e0d, 0x06 },
	{ 0x8e07, 0x02 }, { 0x8e06, 0x02 }, { 0x8e08, 0x02 }, { 0x8f00, 0x02 }, { 0x8e01, 0x06 },
	{ 0x8f01, 0x02 }, { 0x8e04, 0x06 }, { 0x8f02, 0x02 }, { 0xa600, 0x06 }, { 0xa639, 0x06 },
	{ 0xa63a, 0x06 }, { 0xa63b, 0x06 }, { 0xa63c, 0x06 }, { 0x9741, 0x06 }, { 0x08b4, 0xfe },
	{ 0x08b8, 0xfe }, { 0x084e, 0x0e }, { 0x08af, 0x0e }, { 0x8e09, 0x02 }, { 0x8e0a, 0x02 },
	{ 0x8e50, 0x02 },
};
_Static_assert(sizeof(gen8_ext_pwrup_regs) / sizeof(gen8_ext_pwrup_regs[0]) == 31, "gen8 ext_pwrup_regs count");

static bool
gen8_patch_pwrup_reglist(void)
{
	uint8_t *buf;
	uint32_t *words;
	unsigned w = 4u, ext_count = 0;

	if (core_pwrup.memory == 0 || core_pwrup.size < 4096u) {
		return false;
	}
	need(&gpu);
	buf = (uint8_t *)core_pwrup.memory;
	words = (uint32_t *)core_pwrup.memory;
	bzero(buf, 4096u);
	g8_aperture_default();
	for (unsigned i = 0; i < 73u; i++) {
		words[w++] = gen8_ifpc_pwrup_regs[i];
		words[w++] = rd(gpu.base + GPU_WORD(gen8_ifpc_pwrup_regs[i]));
	}
	for (unsigned i = 0; i < 48u; i++) {
		words[w++] = gen8_dyn_pwrup_regs[i];
		words[w++] = rd(gpu.base + GPU_WORD(gen8_dyn_pwrup_regs[i]));
	}
	for (unsigned pipe = 1u; pipe <= 7u; pipe++) {
		if (pipe == 3u || pipe == 4u || pipe == 5u) {
			continue;       /* skip disabled LPAC and AQE pipes */
		}
		g8_aperture(0, pipe);
		for (unsigned i = 0; i < 31u; i++) {
			if (gen8_ext_pwrup_regs[i].pipe_mask & (1u << pipe)) {
				words[w++] = pipe << 12;
				words[w++] = gen8_ext_pwrup_regs[i].reg;
				words[w++] = rd(gpu.base + GPU_WORD(gen8_ext_pwrup_regs[i].reg));
				ext_count++;
			}
		}
	}
	g8_aperture_default();
	buf[0x0c] = 73u;
	buf[0x0d] = 48u;
	buf[0x0e] = (uint8_t)(ext_count & 0xffu);
	buf[0x0f] = (uint8_t)((ext_count >> 8) & 0xffu);
	to_memory(core_pwrup.memory, core_pwrup.size);
	printf("adreno: %u: Gen8 pwrup_reglist patched (73 ifpc, 48 dyn, %u ext, %u bytes)\n", step, ext_count, w * 4u);
	return true;
}

static void
gen8_hwcg_set(bool on)
{
	if (!on) {
		put(&gpu, "rbbm_clock_cntl", GPU_WORD(0x009a), 0);
		return;
	}
	g8_gmu_put("ao_cgc_mode", G8_GMU_AO_CGC_MODE_W, 0x02220000u);
	g8_gmu_put("ao_cgc_delay", G8_GMU_AO_CGC_DELAY_W, 0x00110111u);
	g8_gmu_put("ao_cgc_hyst", G8_GMU_AO_CGC_HYST_W, 0x00055555u);
	put(&gpu, "hwcg_p2s_0", GPU_WORD(0x009a), 1);
	put(&gpu, "hwcg_p2s_1", GPU_WORD(0x009b), 1);
	put(&gpu, "hwcg_p2s_2", GPU_WORD(0x009c), 1);
	wait_for(&gpu, GPU_WORD(0x009f), 1, 1, 100);
	put(&gpu, "hwcg_p2s_0", GPU_WORD(0x009a), 0);
}

static bool
step_core_start(void)
{
	static const uint32_t address_modes[] = { 0x0842, 0x0c01, 0x8601, 0x8e05, 0x9e01, 0xbe05, 0xa601, 0x9601, 0x0e00, 0xae01,
		                                  0xb601, 0xf810 };
	uint32_t blind = 0;

	if (!cx_ready() || !core_is_on || !core_space_is_on) {
		return false;
	}
	if (is_gen8()) {
		uint32_t protect = 1, thr;

		if (zap_is_loaded) {
			printf("adreno: %u: refusing to write Gen8 RBBM_SECVID_TSB_* while zap shader is authenticated\n", step);
			return false;
		}
		announce("initialize Gen8 3D core, UBWC v6, nonctxt/protect regs, RB0 and SQE");
		g8_aperture_default();
		put64(&gpu, "uche_gmem_base", GPU_WORD(0x0f08), 0x04000000ull);
		put64(&gpu, "sp_gmem_base", GPU_WORD(0xae10), 0x04000000ull);
		put64(&gpu, "uche_write_thru_base", GPU_WORD(0x0e06), 0x0001fffffffff000ull);
		put64(&gpu, "uche_trap_base", GPU_WORD(0x0e08), 0x0001fffffffff000ull);
		put64(&gpu, "uche_trap_base_1", GPU_WORD(0x0f04), 0x0001fffffffff000ull);
		put64(&gpu, "uche_trap_base_2", GPU_WORD(0x0f06), 0x0001fffffffff000ull);

		put(&gpu, "rbbm_perfctr_busy", GPU_WORD(0x019e), 0xffffffffu);
		put(&gpu, "rbbm_perf_0", GPU_WORD(0x0460), 1);
		put(&gpu, "rbbm_perfctr_cntl", GPU_WORD(0x0500), 1);
		/* Preserve POWER_OFF_CYCLES (0x03) on XOCLK_4 when gpu_ifpc != 0 so IFPC dwell ms is counted. */
		g8_gmu_put("cx_pwr_ctr_select_xoclk_1", G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_1,
		    gpu_ifpc != 0 ? G8_GMU_XOCLK_POWER_OFF_CYCLES : G8_GMU_XOCLK_POWER_ON_SWITCHING_CYCLES);

		g8_aperture(0, 2);
		put(&gpu, "gras_nc_mode_cntl (BV)", GPU_WORD(0x8700), 0x00000060u);
		g8_aperture(0, 1);
		put(&gpu, "gras_nc_mode_cntl (BR)", GPU_WORD(0x8700), 0x00000060u);
		put(&gpu, "rb_ccu_nc_mode_cntl (BR)", GPU_WORD(0x8e08), 0x00000046u);
		put(&gpu, "rb_cmp_nc_mode_cntl (BR)", GPU_WORD(0x8f00), 0x00028040u);
		g8_aperture_default();
		put(&gpu, "sp_nc_mode_cntl", GPU_WORD(0xae02), 0x00000026u);
		put(&gpu, "tpl1_nc_mode_cntl", GPU_WORD(0xb604), 0x00000006u);
		for (unsigned i = 0; i < 19u; i++) {
			put(&gpu, "tpl1_bicubic", GPU_WORD(0xb607u + i), gen8_bicubic_weights[i]);
		}
		put(&gpu, "uche_mode_cntl_hbb", GPU_WORD(0x0e11), 0x00000080u);

		for (unsigned i = 0; i < 53u; i++) {
			for (unsigned p = 0; p < 8u; p++) {
				if (!(gen8_nonctxt_regs[i].pipe_mask & (1u << p))) {
					continue;
				}
				if (p == 0) {
					g8_aperture_default();
				} else {
					g8_aperture(0, p);
				}
				wr(gpu.base + GPU_WORD(gen8_nonctxt_regs[i].reg), gen8_nonctxt_regs[i].val);
			}
		}
		g8_aperture_default();
		put(&gpu, "rbbm_interface_hang_int_cntl", GPU_WORD(0x002f), 0x40000000u |
		    (gpu_profile && gpu_profile->hang_cycles ? gpu_profile->hang_cycles : 0x00cfffffu));
		put(&gpu, "slice_hang_detect", GPU_WORD(0x058f), 0x40000000u);
		g8_gmu_put("ao_gpu_cx_busy_mask", G8_GMU_AO_CX_BUSY_MASK_W, 0xff000000u);
		thr = g8_gmu_rd(G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_0);
		g8_gmu_put("cx_pwr_ctr_select_xoclk_0", G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_0,
		    (thr & ~0xffu) | 0x20u);
		g8_gmu_put("cx_pwr_ctr_en", G8_GMU_CX_PWR_CTR_EN_W, 1);

		PE_parse_boot_argn("adreno_protect", &protect, sizeof(protect));
		if (protect) {
			uint32_t last_val;

			for (unsigned p = 1u; p <= 2u; p++) {
				g8_aperture(0, p);
				wr(gpu.base + GPU_WORD(G8_CP_PROTECT_CNTL_PIPE), 0xffff000bu);
			}
			g8_aperture_default();
			for (unsigned i = 0; i < 54u; i++) {
				uint32_t enc = (gen8_protected_regs[i].start & 0x3ffffu) |
				    (((gen8_protected_regs[i].end - gen8_protected_regs[i].start) & 0x1fffu) << 18) |
				    ((gen8_protected_regs[i].no_read & 1u) << 31);

				wr(gpu.base + GPU_WORD(gen8_protected_regs[i].protect_reg), enc);
			}
			last_val = (gen8_protected_regs[53].start & 0x3ffffu) |
			    (((gen8_protected_regs[53].end - gen8_protected_regs[53].start) & 0x1fffu) << 18) |
			    ((gen8_protected_regs[53].no_read & 1u) << 31);
			for (unsigned p = 1u; p <= 2u; p++) {
				g8_aperture(0, p);
				wr(gpu.base + GPU_WORD(0x08af), last_val);
			}
		}
		g8_aperture(0, 1);
		wr(gpu.base + GPU_WORD(G8_CP_APRIV_CNTL_PIPE), 0x6fu);
		for (unsigned p = 2u; p <= 7u; p++) {
			g8_aperture(0, p);
			wr(gpu.base + GPU_WORD(G8_CP_APRIV_CNTL_PIPE), 0x0fu);
		}
		for (unsigned p = 1u; p <= 7u; p++) {
			g8_aperture(0, p);
			wr(gpu.base + GPU_WORD(0x08b8), 0x07e83f7fu);
			wr(gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_MASK_PIPE), 0x0000077fu);
		}
		g8_aperture_default();
		put(&gpu, "cp_int_mask_global", GPU_WORD(0x08b6), 0x007f007fu);

		/* Secure TSB [0xf0000000, +0x10000000), written strictly BEFORE zap authentication. */
		put(&gpu, "rbbm_secvid_tsb_cntl", GPU_WORD(G8_RBBM_SECVID_TSB_CNTL), 0);
		put64(&gpu, "rbbm_secvid_tsb_trusted_base", GPU_WORD(G8_RBBM_SECVID_TSB_TRUSTED_BASE), 0xf0000000ull);
		put(&gpu, "rbbm_secvid_tsb_trusted_size", GPU_WORD(G8_RBBM_SECVID_TSB_TRUSTED_SIZE), 0x10000000u);

		PE_parse_boot_argn("adreno_blind", &blind, sizeof(blind));
		ring_at = 0;
		ring_sent = 0;
		if (core_scratch.memory != 0) {
			bzero((void *)core_scratch.memory, 64);
			to_memory(core_scratch.memory, 64);
		}
		put64(&gpu, "cp_rb_rptr_addr", GPU_WORD(G8_CP_RB_RPTR_ADDR), CORE_SCRATCH_ADDRESS);
		put64(&gpu, "cp_rb_rptr_addr_bv", GPU_WORD(G8_CP_RB_RPTR_ADDR_BV), CORE_SCRATCH_ADDRESS + 4u);
		put(&gpu, "cp_rb_cntl", GPU_WORD(G8_CP_RB_CNTL), 0x0000020cu);
		put64(&gpu, "cp_rb_base", GPU_WORD(G8_CP_RB_BASE), CORE_RING_ADDRESS);
		put64(&gpu, "cp_sqe_instr_base", GPU_WORD(G8_CP_SQE_INSTR_BASE), blind ? CORE_NOWHERE : CORE_SQE_ADDRESS);
		core_runs = true;
		announce(blind ? "start Gen8 SQE with microcode nowhere" : "start Gen8 SQE");
		put(&gpu, "cp_sqe_cntl", GPU_WORD(0x0815), 1);
		sleep_ms(20);
		{
			uint32_t fault, protect_st;

			g8_aperture(0, 1);
			fault = rd(gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE));
			protect_st = rd(gpu.base + GPU_WORD(G8_CP_PROTECT_STATUS_PIPE));
			g8_aperture_default();
			printf("adreno: %u: Gen8 SQE alive: status %#x, rbbm_int %#x, cp_fault %#x, cp_protect %#x, rptr %u\n",
			    step, rd(gpu.base + GPU_WORD(G8_RBBM_STATUS)), rd(gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS)),
			    fault, protect_st, rd(gpu.base + GPU_WORD(G8_CP_RB_RPTR)));
		}
		if (blind) {
			return space_faulted(&core_space);
		}
		if (second_space_is_on) {
			bool second_fault, core_fault;

			sleep_ms(200);
			second_fault = space_faulted(&second_space);
			core_fault = space_faulted(&core_space);
			return second_fault || !core_fault;
		}
		if (space_faulted(&core_space)) {
			return false;
		}
		announce("submit Gen8 10-dword CP_ME_INIT + CP_BOOTSTRAP_UCODE sequence");
		ring(0x70970001u);
		ring(0x08000000u);
		ring(0x70c80007u);
		ring(0x0000014bu);
		ring(0x00000003u);
		ring(0x20000000u);
		ring(0x00000002u);
		ring((uint32_t)(CORE_PWRUP_ADDRESS & 0xffffffffu));
		ring(0u);
		ring(0x80000000u);
		if (!ring_run("bootstrap Gen8 SQE")) {
			return false;
		}
		gen8_llcc_setup();
		printf("adreno: %u: GEN8 3D CORE TAKES COMMANDS\n", step);
		return true;
	}
	announce("write the 3D core's registers as Linux does before it starts the command processor: the first writes "
	    "to the core itself");
	put(&gbif, "halt", GBIF_HALT, 0);
	put(&gpu, "rbbm_gbif_halt", RBBM_GBIF_HALT, 0);
	put(&gpu, "rbbm_secvid_tsb_cntl", RBBM_SECVID_TSB_CNTL, 0);
	put64(&gpu, "rbbm_secvid_tsb_trusted_base", RBBM_SECVID_TSB_TRUSTED_BASE, 0);
	put(&gpu, "rbbm_secvid_tsb_trusted_size", RBBM_SECVID_TSB_TRUSTED_SIZE, 0);
	for (unsigned i = 0; i < sizeof(address_modes) / sizeof(address_modes[0]); i++) {
		put(&gpu, "address mode: 64 bits", GPU_WORD(address_modes[i]), 1);
	}
	for (unsigned i = 0; i < 4; i++) {
		put(&gbif, "qsb_side", GBIF_QSB_SIDE0 + 4 * i, 0x00071620);
	}
	put(&gpu, "rbbm_gbif_client_qos_cntl", RBBM_GBIF_CLIENT_QOS_CNTL, 3);
	put(&gpu, "rbbm_perfctr_gpu_busy_masked", RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffff);
	put64(&gpu, "uche_write_range_max", UCHE_WRITE_RANGE_MAX, 0x0001ffffffffffc0ull);
	put64(&gpu, "uche_trap_base", UCHE_TRAP_BASE, 0x0001fffffffff000ull);
	put64(&gpu, "uche_write_thru_base", UCHE_WRITE_THRU_BASE, 0x0001fffffffff000ull);
	put(&gpu, "uche_filter_cntl", UCHE_FILTER_CNTL, 0x804);
	put(&gpu, "uche_cache_ways", UCHE_CACHE_WAYS, 0x4);
	put(&gpu, "cp_roq_thresholds_2", CP_ROQ_THRESHOLDS_2, 0x02000140);
	put(&gpu, "cp_roq_thresholds_1", CP_ROQ_THRESHOLDS_1, 0x8040362c);
	put(&gpu, "cp_lpac_prog_fifo_size", CP_LPAC_PROG_FIFO_SIZE, 0x20);
	put(&gpu, "cp_mem_pool_size", CP_MEM_POOL_SIZE, 128);
	put(&gpu, "pc_dbg_eco_cntl", PC_DBG_ECO_CNTL, (gpu_profile ? gpu_profile->primitive_fifo : 0x00200000) | 0x200);
	put(&gpu, "cp_ahb_cntl", CP_AHB_CNTL, 1);
	/*
	 * How textures in the GPU's own tiled and compressed layouts are laid out in memory (Linux's
	 * a6xx_calc_ubwc_config, a6xx_set_ubwc_config for this GPU: highest bank bit 14, and the
	 * rest as below); Mesa is told the same (hakios_gpu_parameter()).
	 */
	put(&gpu, "rb_nc_mode_cntl", GPU_WORD(0x8e08), 1u << 11 | 1u << 4 | 1u << 1);
	put(&gpu, "tpl1_nc_mode_cntl", GPU_WORD(0xb604), 1u << 1);
	put(&gpu, "sp_nc_mode_cntl", GPU_WORD(0xae02), 2u << 4 | 1u << 1);
	put(&gpu, "uche_mode_cntl", GPU_WORD(0x0e01), 1u << 21);
	put(&gpu, "rbbm_nc_mode_cntl", GPU_WORD(0x0534), 1);
	put(&gpu, "rbbm_perfctr_cntl", RBBM_PERFCTR_CNTL, 1);
	put(&gpu, "rbbm_interface_hang_int_cntl", RBBM_INTERFACE_HANG_INT_CNTL, 1u << 30 | (gpu_profile ? gpu_profile->hang_cycles : 0x1fffff));
	put(&gpu, "uche_client_pf", UCHE_CLIENT_PF, 1u << 7 | 1);
	/* a6xx_start: A642 uses the A660 dual queue / almost-full configuration. */
	if (gpu_profile != NULL && gpu_profile->uche_cmdq_config != 0) {
		put(&gpu, "uche_cmdq_config", GPU_WORD(0x0e3c), gpu_profile->uche_cmdq_config);
	}
	core_protect();
	put(&gpu, "cp_chicken_dbg", CP_CHICKEN_DBG, 1);
	put(&gpu, "rbbm_gbif_client_qos_cntl", RBBM_GBIF_CLIENT_QOS_CNTL, 0);
	put(&gpu, "cp_apriv_cntl", CP_APRIV_CNTL, 1u << 6 | 1u << 5 | 1u << 3 | 1u << 2 | 1u << 1);
	put(&gpu, "rb_dbg_eco_cntl", RB_DBG_ECO_CNTL, 0x04100000);     /* Mesa's value for this GPU */
	/*
	 * adreno_blind=1: the command processor is started with its microcode at an address where
	 * nothing is. All it can do then is ask the SMMU for it, and the SMMU's record of the refusal
	 * shows that its requests come through context 0 as meant, and what they look like.
	 */
	PE_parse_boot_argn("adreno_blind", &blind, sizeof(blind));
	put64(&gpu, "cp_sqe_instr_base", CP_SQE_INSTR_BASE, blind ? CORE_NOWHERE : CORE_SQE_ADDRESS);
	put64(&gpu, "cp_rb_base", CP_RB_BASE, CORE_RING_ADDRESS);
	put(&gpu, "cp_rb_cntl", CP_RB_CNTL, CP_RB_CNTL_VALUE);
	get(&gpu, "cp_sqe_instr_base", CP_SQE_INSTR_BASE);
	get(&gpu, "cp_rb_base", CP_RB_BASE);
	get(&gpu, "cp_rb_cntl", CP_RB_CNTL);
	get(&gpu, "cp_apriv_cntl", CP_APRIV_CNTL);
	get(&gpu, "rbbm_status", RBBM_STATUS);

	announce(blind ? "start the 3D core's command processor with its microcode nowhere" :
	    "start the 3D core's command processor");
	core_runs = true;
	put(&gpu, "cp_sqe_cntl", CP_SQE_CNTL, 1);
	sleep_ms(20);
	printf("adreno: %u: alive after it; status %#x, interrupts %#x, command processor: fault %#x, interrupts %#x, "
	    "protection %#x, ring read up to %u\n", step, rd(gpu.base + RBBM_STATUS), rd(gpu.base + RBBM_INT_0_STATUS),
	    rd(gpu.base + CP_HW_FAULT), rd(gpu.base + CP_INTERRUPT_STATUS), rd(gpu.base + CP_PROTECT_STATUS),
	    rd(gpu.base + CP_RB_RPTR));
	get(&smmu, "sgfsr", SMMU_SGFSR);
	get(&smmu, "sgfsynr0", SMMU_SGFSR + 8);
	get(&smmu, "sgfsynr1", SMMU_SGFSR + 12);
	if (blind) {
		return space_faulted(&core_space);
	}
	if (second_space_is_on) {
		bool second_faulted, core_faulted;

		sleep_ms(200);
		second_faulted = space_faulted(&second_space);
		core_faulted = space_faulted(&core_space);
		return second_faulted || !core_faulted;
	}
	if (space_faulted(&core_space)) {
		return false;
	}

	announce("give the 3D core its first command, \"initialize\"");
	ring_command(CP_ME_INIT, 8);            /* a6xx_cp_init */
	ring(0x0000002f);
	ring(0x00000003);                       /* several hardware contexts */
	ring(0x20000000);                       /* error detection */
	ring(0);
	ring(0);
	ring(0);
	ring(0);
	ring(0);
	if (!ring_run("initialize its command processor")) {
		return false;
	}
	printf("adreno: %u: THE 3D CORE TAKES COMMANDS\n", step);
	return true;
}

/* ---- step 21: out of secure mode; a word written on command ------------------------------------------------ */

static bool
step_core_commands(void)
{
	volatile uint32_t *scratch = (volatile uint32_t *)core_scratch.memory;

	if (!cx_ready() || !core_runs) {
		return false;
	}
	if (is_gen8()) {
		if (!zap_is_loaded && !gen8_zap_load_now()) {
			return false;
		}
		announce("exit secure mode, set GMEM protect, patch pwrup_reglist, enable HWCG, and run CP_MEM_WRITE smoke test");
		ring(0x70e60001u);
		ring(0u);
		if (!ring_run("leave secure mode")) {
			return false;
		}
		g8_aperture(0, 1);
		put(&gpu, "rb_gmem_protect (BR)", GPU_WORD(0x8e09), 0x12000000u);
		g8_aperture_default();
		if (!gen8_patch_pwrup_reglist()) {
			return false;
		}
		gen8_hwcg_set(true);
		/* Write to +0x10 so we do not clobber RB RPTR shadows at +0x0 / +0x4. */
		ring_command(CP_MEM_WRITE, 3);
		ring(CORE_SCRATCH_ADDRESS + 0x10u);
		ring(0);
		ring(0x600dc0deu);
		if (!ring_run("write Gen8 smoke word to memory")) {
			return false;
		}
		to_memory(core_scratch.memory, 64);
		printf("adreno: %u: Gen8 scratch[4] reads %#x: %s\n", step, scratch[4], scratch[4] == 0x600dc0deu ?
		    "GEN8 3D CORE WRITES OUR MEMORY ON COMMAND" : "not what it was told to write");
		return scratch[4] == 0x600dc0deu;
	}
	announce("command the 3D core out of secure mode (it asks the zap shader), then to write a word into a page of ours");
	ring_command(CP_SET_SECURE_MODE, 1);
	ring(0);
	if (!ring_run("leave secure mode")) {
		return false;
	}
	ring_command(CP_MEM_WRITE, 3);
	ring(CORE_SCRATCH_ADDRESS);
	ring(0);
	ring(0x600dc0de);
	if (!ring_run("write a word to memory")) {
		return false;
	}
	to_memory(core_scratch.memory, 64);
	printf("adreno: %u: the page reads %#x: %s\n", step, scratch[0], scratch[0] == 0x600dc0de ?
	    "THE 3D CORE WRITES OUR MEMORY ON COMMAND" : "not what it was told to write");
	return scratch[0] == 0x600dc0de;
}

/* ---- step 22: a frame filled by the GPU, on the panel ------------------------------------------------------ */

/*
 * The simplest thing the 3D core draws: its 2D engine filling a rectangle with one colour (Mesa's
 * fd6_blitter.cc: fd6_clear_surface; the registers under their older names, as in Linux's
 * a6xx.xml), three times for three bands. The picture is 32-bit pixels in rows of a multiple of
 * 64 bytes, in memory of ours; the framebuffer driver copies it to the panel.
 */
#define RB_CCU_CNTL             0x8e07          /* register numbers: these are written by command */
#define GRAS_2D_BLIT_CNTL       0x8400
#define GRAS_2D_DST_TL          0x8405
#define GRAS_2D_DST_BR          0x8406
#define RB_2D_BLIT_CNTL         0x8c00
#define RB_2D_PIXEL_CNTL        0x8c01
#define RB_2D_DST_INFO          0x8c17
#define RB_2D_DST               0x8c18
#define RB_2D_DST_PITCH         0x8c1a
#define RB_2D_SRC_SOLID_C0      0x8c2c
#define SP_2D_DST_FORMAT        0xacc0
#define FORMAT_8888             0x30
#define BLIT_SOLID_8888         (1u << 7 | FORMAT_8888 << 8 | 0xfu << 20 | 0x10u << 24) /* one colour; all channels; 8-bit */
#define DST_BGRA_LINEAR         (FORMAT_8888 | 1u << 10)        /* rows of pixels, blue first in memory */
#define EVENT_FLUSH_COLOR       0x1d
#define EVENT_CACHE_FLUSH       0x04
#define TARGET_WIDTH            1080
#define TARGET_HEIGHT           2400
#define TARGET_ROW              4352            /* 1088 pixels: the next multiple of 64 bytes */

extern void MiniIOMobileFramebufferShow(const uint8_t *pixels, uint32_t width, uint32_t height, uint32_t row_bytes);

static void
ring_fill(uint32_t top, uint32_t bottom, uint32_t red, uint32_t green, uint32_t blue)
{
	ring_register(GRAS_2D_DST_TL, top << 16);
	ring_register(GRAS_2D_DST_BR, (TARGET_WIDTH - 1) | (bottom - 1) << 16);
	ring_register(RB_2D_SRC_SOLID_C0, red);         /* a register for each part of the colour, 0 to 255 */
	ring_register(RB_2D_SRC_SOLID_C0 + 1, green);
	ring_register(RB_2D_SRC_SOLID_C0 + 2, blue);
	ring_register(RB_2D_SRC_SOLID_C0 + 3, 255);
	ring_register(RB_2D_BLIT_CNTL, BLIT_SOLID_8888);
	ring_register(GRAS_2D_BLIT_CNTL, BLIT_SOLID_8888);
	ring_register(SP_2D_DST_FORMAT, 1 | FORMAT_8888 << 3 | 0xfu << 12);
	ring_register(RB_2D_PIXEL_CNTL, 0);
	ring_register(RB_2D_DST_INFO, DST_BGRA_LINEAR);
	ring_register(RB_2D_DST, CORE_TARGET_ADDRESS);
	ring_register(RB_2D_DST + 1, 0);
	ring_register(RB_2D_DST_PITCH, TARGET_ROW >> 6);
	ring_command(CP_WAIT_FOR_IDLE, 0);
	ring_command(CP_BLIT, 1);
	ring(3);                                /* "scale": the 2D engine's one operation */
}

static bool
step_frame(void)
{
	const volatile uint8_t *pixel;

	if (!cx_ready() || !core_runs) {
		return false;
	}
	if (is_gen8()) {
		printf("adreno: %u: step 22 (A660 2D blit) is not supported on Gen8; stop at step 21 (or use gpu=1)\n", step);
		return false;
	}
	announce("make a picture's worth of memory for the 3D core (10 MB) and have it fill three bands of colour");
	if (!block_new(&core_space, &core_target, CORE_TARGET_ADDRESS, TARGET_ROW * TARGET_HEIGHT, PTE_CORE)) {
		return false;
	}
	/* tables that the SMMU has in use have grown: it has not seen these addresses, so nothing stale to forget */
	for (uint32_t i = 0; i < core_space.table_count; i++) {
		to_memory((vm_offset_t)core_space.tables[i].table, 4096);
	}
	ring_command(CP_SET_MARKER, 1);
	ring(12);                               /* "2D blits follow" */
	ring_register(RB_CCU_CNTL, 0x10000004); /* Mesa's for this GPU when it draws straight into memory */
	ring_fill(0, 800, 255, 128, 0);         /* orange */
	ring_fill(800, 1600, 255, 255, 255);
	ring_fill(1600, TARGET_HEIGHT, 0, 128, 255);
	/*
	 * What it has drawn out of its caches into memory. Each of the two events is followed by an
	 * address and a word that the core writes there when it is done (Linux's a6xx_submit; Mesa's
	 * tu6_emit_event_write: the events named ..._TS): the core takes those three words whether
	 * they are there or not.
	 */
	ring_command(CP_EVENT_WRITE, 4);
	ring(EVENT_FLUSH_COLOR);
	ring(CORE_SCRATCH_ADDRESS + 32);
	ring(0);
	ring(0x0c0c0c0c);
	ring_command(CP_EVENT_WRITE, 4);
	ring(EVENT_CACHE_FLUSH);
	ring(CORE_SCRATCH_ADDRESS + 16);
	ring(0);
	ring(0x0d0e0d0e);
	ring_command(CP_WAIT_FOR_IDLE, 0);
	if (!ring_run("fill a picture")) {
		return false;
	}
	to_memory(core_scratch.memory, 64);
	printf("adreno: %u: the words it writes when its caches are in memory: %#x, %#x (told: 0xc0c0c0c, 0xd0e0d0e)\n", step,
	    ((volatile uint32_t *)core_scratch.memory)[8], ((volatile uint32_t *)core_scratch.memory)[4]);
	to_memory(core_target.memory, core_target.size);
	pixel = (const volatile uint8_t *)core_target.memory;
	printf("adreno: %u: the picture's first pixel is %02x %02x %02x %02x (blue green red alpha; told: 00 80 ff ff), one in "
	    "the middle %02x %02x %02x %02x, one in the last row %02x %02x %02x %02x\n", step, pixel[0], pixel[1], pixel[2],
	    pixel[3], pixel[1200 * TARGET_ROW + 2160], pixel[1200 * TARGET_ROW + 2161], pixel[1200 * TARGET_ROW + 2162],
	    pixel[1200 * TARGET_ROW + 2163], pixel[2399 * TARGET_ROW + 4316], pixel[2399 * TARGET_ROW + 4317],
	    pixel[2399 * TARGET_ROW + 4318], pixel[2399 * TARGET_ROW + 4319]);
	if ((pixel[0] | pixel[1] | pixel[2]) == 0 || pixel[1200 * TARGET_ROW + 2160] == 0 || (pixel[2399 * TARGET_ROW + 4316] |
	    pixel[2399 * TARGET_ROW + 4317] | pixel[2399 * TARGET_ROW + 4318]) == 0) {
		printf("adreno: %u: the picture is not what the 3D core was told to draw\n", step);
		return false;
	}
	MiniIOMobileFramebufferShow((const uint8_t *)core_target.memory, TARGET_WIDTH, TARGET_HEIGHT, TARGET_ROW);
	printf("adreno: %u: A PICTURE DRAWN BY THE GPU IS ON THE PANEL: orange, white, blue from the top\n", step);
	return true;
}

/* ---- the way back ------------------------------------------------------------------------------------- */

/*
 * Nothing of the GPU block may outlive the kernel that started it: the memory its SMMU context
 * points into is the next kernel's to use. In the order of Linux's a6xx_gmu_shutdown: the 3D
 * core given back, the GMU told to drop its votes ("slumber") and stopped, its RPMh channel put
 * to sleep; then the processor into reset and its stream sent nowhere.
 */
/*
 * The 3D core's own power switch is the GMU's to operate. Where the GMU is gone and has left it
 * on (it is in reset; it did not answer when told to slumber), the switch is turned off from
 * here (vendor's a6xx_gmu_suspend): a core that keeps its power while the rest of the block
 * loses it is found by the next start as the last one left it, in the middle of things.
 */
static void
gx_off(void)
{
	uint32_t gx = get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);

	if (gx & GDSC_POWER_ON) {
		put(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR, gx | GDSC_SW_COLLAPSE);
		wait_for(&gpucc, GPUCC_GX_GDSCR, GDSC_POWER_ON, 0, 100);
		get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
	}
}

/* What step 4 does when it finds the GPU block running: see there. Nothing here has been set up by this kernel. */
/* The register bus's clock, whose control register says nothing on this phone: measured, as cx_ready() does */
static bool
ahb_running(void)
{
	uint32_t hz = measure_quietly(GPUCC_DEBUG_AHB);

	return hz != MEASURE_FAILED && hz >= 1000000;
}

static bool core_bus_halt(bool for_good);

static bool
stale_stop(void)
{
	if (is_gen8()) {
		bool rscc_asleep;
		uint32_t cm3_reset, fw_init, rscc_status;

		if (!gpucc_running(G8_GPUCC_CX_GMU_CBCR) || !gpucc_running(G8_GPUCC_HUB_CX_INT_CBCR) ||
		    !gpucc_unhalted(G8_GPUCC_HUB_AON_CBCR) || !gpucc_unhalted(G8_GPUCC_AHB_CBCR)) {
			printf("adreno: %u: Gen8 GMU clocks are off: CX alone switched off\n", step);
			put(&gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR, rd(gpucc.base + G8_GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
			for (int i = 0; i < 1000 && cx_is_on(); i++) {
				sleep_us(100);
			}
			get(&gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR);
			return true;
		}
		need(&gmu);
		need(&rscc);
		cm3_reset = g8_gmu_rd(G8_GMU_CM3_SYSRESET_W);
		fw_init = g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W);
		rscc_status = rd(rscc.base + G8_RSCC_STATUS0_DRV0);
		g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 1);
		rscc_asleep = (rscc_status & G8_RSCC_ASLEEP) != 0;
		if (!rscc_asleep && (cm3_reset == 1u && fw_init == 0u)) {
			/* Cold-reset GMU never booted on this CX cycle (matching gen8_rscc_sleep_sequence bit 0 check). */
			rscc_asleep = true;
		} else if (!rscc_asleep) {
			g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 1);
			hakios_barrier();
			rscc_asleep = wait_for(&rscc, G8_RSCC_STATUS0_DRV0, G8_RSCC_ASLEEP, G8_RSCC_ASLEEP, 100);
			g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 0);
		}
		if (!rscc_asleep) {
			printf("adreno: %u: Gen8 stale RSCC did not acknowledge sleep (%#x): leaving SMMU and CX intact\n", step,
			    rd(rscc.base + G8_RSCC_STATUS0_DRV0));
			return false;
		}
		/* Halt CX GBIF before touching SMMU or collapsing CX so live DMA cannot hang the bus. */
		need(&gbif);
		if (!core_bus_halt(false)) {
			printf("adreno: %u: Gen8 stale GBIF halt did not acknowledge (%#x): leaving SMMU and CX intact\n", step,
			    rd(gbif.base + GBIF_HALT_ACK));
			return false;
		}
		if (gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR)) {
			if (smmu_layout()) {
				uint32_t cb_mask = 0x3u;        /* always disable CB0 (3D core) and CB1 (GMU) */

				/* Pass 1: detach all stream matches (incl. Stream 1 on SMR2 -> CB0) BEFORE disabling any CB. */
				for (uint32_t match = 0; match < 3u && match < smmu_matches; match++) {
					uint32_t smr = rd(smmu.base + SMMU_SMR(match));
					uint32_t s2cr = rd(smmu.base + SMMU_S2CR(match));

					if ((smr & SMMU_SMR_VALID) && (s2cr & (3u << 16)) == 0 && (s2cr & 0xffu) < 32u) {
						cb_mask |= 1u << (s2cr & 0xffu);
					}
					put(&smmu, "smr", SMMU_SMR(match), 0);
					put(&smmu, "s2cr", SMMU_S2CR(match), SMMU_S2CR_FAULT);
				}
				hakios_barrier();
				/* Pass 2: disable CB0, CB1, and any other CB that a valid SMR[0..2] actually targeted. */
				for (uint32_t cb = 0; cb < 32u && cb < smmu_contexts; cb++) {
					if (cb_mask & (1u << cb)) {
						put(&smmu, "cb sctlr", (smmu_pages + cb) * smmu_page + SMMU_CB_SCTLR, 0);
					}
				}
			}
		} else {
			printf("adreno: %u: Gen8 SMMU vote clock is off (%#x): skipping SMMU register teardown\n", step,
			    rd(gpucc.base + G8_GPUCC_SMMU_VOTE_CBCR));
		}
		put(&gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR, rd(gpucc.base + G8_GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && cx_is_on(); i++) {
			sleep_us(100);
		}
		get(&gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR);
		get(&gpucc, "cx_hw_ctrl", G8_GPUCC_CX_HW_CTRL);
		return true;
	}
	/*
	 * (the GMU, the RSCC and the SMMU are written only while their clocks run: a kernel that stopped before its step 5,
	 * or failed in it, leaves CX on with them off -- and a register of a block whose clock is off hangs the bus. Then CX
	 * alone is switched off: a GMU without its clock does not run anyway.)
	 */
	if (!gpucc_running(GPUCC_CX_GMU_CBCR) || !gpucc_running(GPUCC_HUB_AON_CBCR) || !ahb_running()) {
		printf("adreno: %u: the GMU's clocks are off: the GMU, the RSCC and the SMMU are not touched, CX alone switched off\n",
		    step);
		put(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR, rd(gpucc.base + GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && cx_is_on(); i++) {
			sleep_us(100);
		}
		get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
		return true;
	}
	need(&gmu);
	need(&rscc);
	put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
	gx_off();
	if (rd(rscc.base + RSCC_SEQ_MEM_0_DRV0) == 0xeaaae5a0 && !(rd(rscc.base + RSCC_RSC_STATUS0_DRV0) & RSCC_ASLEEP)) {
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 1);
		wait_for(&rscc, RSCC_RSC_STATUS0_DRV0, RSCC_ASLEEP, RSCC_ASLEEP, 100);
		get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
	}
	if (smmu_layout()) {
		for (uint32_t match = 0; match < 3; match++) {
			put(&smmu, "smr", SMMU_SMR(match), 0);
			put(&smmu, "s2cr", SMMU_S2CR(match), SMMU_S2CR_FAULT);
			put(&smmu, "cb sctlr", (smmu_pages + match) * smmu_page + SMMU_CB_SCTLR, 0);
		}
	}
	put(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR, rd(gpucc.base + GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
	for (int i = 0; i < 1000 && cx_is_on(); i++) {
		sleep_us(100);
	}
	get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
	get(&gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
	return true;
}

/*
 * The GPU block's bus interface is told to let what is under way finish and to start nothing
 * more (Linux's a6xx_bus_clear_pending_transactions). (Without it, a core whose SMMU context is
 * taken away under a draw leaves the SMMU waiting for good, and the CX half cannot be switched
 * off any more: only a restart of the phone gets the GPU back.)
 * `for_good`: the 3D core may be in the middle of a frame and nobody will tell it to stop (a
 * panic; a core that does not come to rest): its own side is halted too, and all of it stays
 * halted, so that nothing of it reaches memory after this, whatever becomes of its tables.
 * Otherwise the halt is lifted again at once, as Linux does: the GMU reaches its memory through
 * the same interface, and one that cannot read its messages does not answer "slumber".
 */
static bool
core_bus_halt(bool for_good)
{
	bool acknowledged = true;
	const uint32_t rbbm_halt = is_gen8() ? GPU_WORD(G8_RBBM_GBIF_HALT) : RBBM_GBIF_HALT;
	const uint32_t rbbm_ack = is_gen8() ? GPU_WORD(G8_RBBM_GBIF_HALT_ACK) : RBBM_GBIF_HALT_ACK;

	/* (each acknowledgement waited for 100 ms at most, by the clock -- also with interrupts off, on a run's way back) */
	if (for_good) {
		wr(gpu.base + rbbm_halt, 1);
		for (int i = 0; i < 10000 && !(rd(gpu.base + rbbm_ack) & 1); i++) {
			spin_us(10);
		}
		acknowledged &= (rd(gpu.base + rbbm_ack) & 1) != 0;
	}
	wr(gbif.base + GBIF_HALT, 1);
	for (int i = 0; i < 10000 && !(rd(gbif.base + GBIF_HALT_ACK) & 1); i++) {
		spin_us(10);
	}
	wr(gbif.base + GBIF_HALT, 2);
	for (int i = 0; i < 10000 && !(rd(gbif.base + GBIF_HALT_ACK) & 2); i++) {
		spin_us(10);
	}
	acknowledged &= (rd(gbif.base + GBIF_HALT_ACK) & 3) == 3;
	if (!for_good) {
		wr(gbif.base + GBIF_HALT, 0);
	}
	return acknowledged;
}

static bool core_stuck;                 /* the 3D core has not finished what it was given, and is not waited for */
static bool gpu_gx_lost;                /* the 3D core's half found without power or clock: gx_on() */

static void
gen8_gmu_power_off(void)
{
	uint32_t slumber[3] = { 0, gen8_active_bw_vote, gen8_active_perf_idx };
	bool power_off = cx_ours, gbif_halted = true, safe_power_off = true;

	step = 0;
	newest_step = ~0u;
	cx_off = false;
	gen8_smmu_unsafe = false;
	if (core_runs && core_is_on && !gpu_gx_lost && gpu.base != 0) {
		if (gpu_ifpc != 0 && gmu.base != 0 &&
		    ((g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE) & G8_GMU_PWR_STATE_MASK) != G8_GMU_PWR_STATE_ACTIVE ||
		    g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W) != 0 || !g8_gx_is_on())) {
			/* GX is collapsed or transitioning under IFPC; skip RBBM_STATUS poll so we never touch powered-off GX MMIO. */
		} else if (gmu.base == 0 || !g8_gx_is_on()) {
			printf("adreno: Gen8 GX power/clock is not on before shutdown (pwr_clk %#x): skipping RBBM access\n",
			    gmu.base != 0 ? g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W) : ~0u);
			gpu_gx_lost = true;
		} else if (core_stuck) {
			if (gbif.base == 0 || !core_bus_halt(true)) {
				printf("adreno: Gen8 stuck-core GBIF halt did not acknowledge\n");
				safe_power_off = false;
			}
		} else {
			bool idle = false;

			for (int i = 0; i < 1000; i++) {
				if (!g8_gx_is_on()) {
					if (gpu_ifpc != 0) {
						idle = true;
						break;
					}
					printf("adreno: Gen8 GX power/clock lost while waiting for idle (pwr_clk %#x)\n",
					    g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W));
					gpu_gx_lost = true;
					break;
				}
				if (!(rd(gpu.base + GPU_WORD(G8_RBBM_STATUS)) & ~1u)) {
					idle = true;
					break;
				}
				sleep_us(100);
			}
			if (!idle && !gpu_gx_lost) {
				printf("adreno: Gen8 3D core did not go idle before shutdown (rbbm_status %#x)\n",
				    rd(gpu.base + GPU_WORD(G8_RBBM_STATUS)));
				safe_power_off = false;
			}
		}
	}
	if (rsc_awake && rscc.base != 0) {
		for (uint32_t i = 0; i < G8_RSCC_TCS_COUNT; i++) {
			if (!wait_for(&rscc, G8_RSCC_TCS_STATUS(i), 1, 1, 2)) {
				printf("adreno: Gen8 RSCC TCS%u did not go idle (%#x)\n", i,
				    rd(rscc.base + G8_RSCC_TCS_STATUS(i)));
				safe_power_off = false;
			}
		}
	}
	if (gmu_runs && gmu.base != 0) {
		g8_gmu_put("cx_pwr_ctr_en", G8_GMU_CX_PWR_CTR_EN_W, 0);
		/* Clear both IFPC/preempt keepalives before HFI_PREPARE_SLUMBER so GMU can collapse GX cleanly. */
		lck_mtx_lock(&g8_keepalive_lock);
		g8_gx_keepalive_refs = 0;
		lck_mtx_unlock(&g8_keepalive_lock);
		g8_gmu_wr(G8_GMU_GMU_PWR_COL_KEEPALIVE, 0u);
		g8_gmu_wr(G8_GMU_PWR_COL_PREEMPT_KEEPALIVE, 0u);
		hakios_barrier();
	}
	if (core_is_on) {
		if (gmu.base != 0 && (gen8_boot_slumber_held || gpu_ifpc == 0)) {
			g8_oob_clear(G8_OOB_BOOT_SLUMBER);
		}
		gen8_boot_slumber_held = false;
		core_is_on = false;
	}
	lck_mtx_lock(&adreno_hfi_lock);
	if (gmu_talks) {
		if (!hfi_send("\"Gen8 slumber\"", HFI_PREPARE_SLUMBER, slumber, 3)) {
			printf("adreno: Gen8 HFI_PREPARE_SLUMBER was not acknowledged\n");
			safe_power_off = false;
		}
		g8_gmu_put("ao_ahb_fence_ctrl", G8_GMU_AO_AHB_FENCE_CTRL_W, 0);
		g8_gmu_put("cx_falnext_intf", G8_GMU_CX_FALNEXT_INTF_W, 1);
		if (!g8_gmu_wait(G8_GMU_AO_CX_BUSY_STATUS_W, 1u << 30, 0, 100)) {
			printf("adreno: Gen8 GMU CX busy bit did not clear (%#x)\n", g8_gmu_rd(G8_GMU_AO_CX_BUSY_STATUS_W));
			safe_power_off = false;
		}
		gmu_talks = false;
	}
	lck_mtx_unlock(&adreno_hfi_lock);
	if (gmu_runs) {
		if (gmu.base != 0) {
			g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 1);
			hakios_barrier();
			gen8_saved_gen9 = g8_gmu_rd(G8_GMU_GENERAL_9_W);
		}
		gmu_runs = false;
		core_runs = false;
	}
	if (rsc_awake) {
		if (gmu.base != 0 && rscc.base != 0) {
			g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 1);
			hakios_barrier();
			if (!wait_for(&rscc, G8_RSCC_STATUS0_DRV0, G8_RSCC_ASLEEP, G8_RSCC_ASLEEP, 100)) {
				printf("adreno: Gen8 RSCC did not acknowledge sleep (%#x)\n",
				    rd(rscc.base + G8_RSCC_STATUS0_DRV0));
				safe_power_off = false;
			}
			g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 0);
		} else {
			safe_power_off = false;
		}
		rsc_awake = false;
	}
	if (zap_is_loaded) {
		zap_unload();
		zap_is_loaded = false;
	}
	gen8_llcc_teardown();
	/* GX is already down; halt only CX GBIF (for_good=false) so we never touch RBBM in powered-off GX. */
	if (gmu_space_is_on || core_space_is_on || second_stream_is_on || second_space_is_on) {
		if (gbif.base == 0 || !core_bus_halt(false)) {
			gbif_halted = false;
			safe_power_off = false;
			gen8_smmu_unsafe = true;
			printf("adreno: Gen8 GBIF halt did not acknowledge (%#x): leaving SMMU contexts and CX intact\n",
			    gbif.base != 0 ? rd(gbif.base + GBIF_HALT_ACK) : 0u);
		}
	}
	if (gbif_halted && (gmu_space_is_on || core_space_is_on || second_stream_is_on || second_space_is_on)) {
		if (gpucc_answers() && gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR)) {
			if (gmu_space_is_on) {
				space_faulted(&gmu_space);
				space_off(&gmu_space, GMU_MATCH);
				gmu_space_is_on = false;
				power_off = true;
			}
			if (second_space_is_on) {
				space_faulted(&second_space);
				space_off(&second_space, SECOND_MATCH);
				second_space_is_on = false;
				power_off = true;
			}
			if (second_stream_is_on) {
				put(&smmu, "smr", SMMU_SMR(SECOND_MATCH), 0);
				put(&smmu, "s2cr", SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
				second_stream_is_on = false;
				power_off = true;
			}
			if (core_space_is_on) {
				space_faulted(&core_space);
				space_off(&core_space, CORE_MATCH);
				core_space_is_on = core_runs = false;
				power_off = true;
			}
		} else {
			printf("adreno: Gen8 SMMU vote clock off during shutdown: leaving contexts and CX intact\n");
			safe_power_off = false;
			gen8_smmu_unsafe = true;
		}
	}
	if (gmu.base != 0) {
		g8_gmu_wr(G8_GMU_GMU2HOST_INTR_MASK_W, 0xffffffffu);
		g8_gmu_wr(G8_GMU_AO_HOST_INTR_MASK_W, 0xffffffffu);
	}
	if (cx_misc.base != 0) {
		wr(cx_misc.base + G8_CX_MISC_HOST_INTR_MASK, 0);
	}
	if (power_off && safe_power_off && gpucc_answers()) {
		static const uint32_t branches[] = {
			G8_GPUCC_SMMU_VOTE_CBCR, G8_GPUCC_CX_GMU_CBCR, G8_GPUCC_MEMNOC_GFX_CBCR,
			G8_GPUCC_HUB_CX_INT_CBCR, G8_GPUCC_CXO_CBCR, G8_GPUCC_AHB_CBCR,
		};

		for (unsigned i = 0; i < sizeof(branches) / sizeof(branches[0]); i++) {
			wr(gpucc.base + branches[i], rd(gpucc.base + branches[i]) & ~CBCR_ENABLE);
		}
		put(&gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR, rd(gpucc.base + G8_GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && cx_is_on(); i++) {
			sleep_us(100);
		}
		get(&gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR);
		get(&gpucc, "cx_hw_ctrl", G8_GPUCC_CX_HW_CTRL);
		cx_off = !cx_is_on();
		cx_ours = false;
	} else if (power_off && !safe_power_off) {
		printf("adreno: Gen8 shutdown unconfirmed: keeping GPUCC clocks and CX powered to avoid bus hang\n");
	}
	if (cx_off) {
		if (gcc_ours.memnoc) {
			put(&gcc, "gpu_gemnoc_gfx", G8_GCC_GPU_GEMNOC_GFX_CBCR,
			    rd(gcc.base + G8_GCC_GPU_GEMNOC_GFX_CBCR) & ~CBCR_ENABLE);
		}
		if (gcc_ours.pll_vote) {
			put(&gcc, "pll votes", GCC_PLL_VOTE, rd(gcc.base + GCC_PLL_VOTE) & ~GCC_PLL_VOTE_GPU_DIV);
		}
		if (gcc_ours.pll_main_vote) {
			put(&gcc, "pll main vote", GCC_PLL_VOTE, rd(gcc.base + GCC_PLL_VOTE) & ~GCC_PLL_VOTE_GPU_MAIN);
		}
		if (gen8_gcc_ahb_ours) {
			put(&gcc, "qmip_gpu_ahb", G8_GCC_QMIP_GPU_AHB_CBCR,
			    rd(gcc.base + G8_GCC_QMIP_GPU_AHB_CBCR) & ~CBCR_ENABLE);
			gen8_gcc_ahb_ours = false;
		}
		if (gen8_gcc_cfg_ahb_ours) {
			put(&gcc, "gpu_cfg_ahb", G8_GCC_GPU_CFG_AHB_CBCR,
			    rd(gcc.base + G8_GCC_GPU_CFG_AHB_CBCR) & ~CBCR_ENABLE);
			gen8_gcc_cfg_ahb_ours = false;
		}
		bzero(&gcc_ours, sizeof(gcc_ours));
	}
}

static void
gpu_block_stop(void)
{
	uint32_t slumber[3] = { 0, 0, 0 };
	bool power_off = cx_ours;               /* (also where a step failed before the GMU had its memory: steps 5 to 12) */

	if (is_gen8()) {
		gen8_gmu_power_off();
		return;
	}

	step = 0;
	newest_step = ~0u;
	if (core_runs && core_is_on && !gpu_gx_lost) {
		/* (what the core looks like when it is given back: a GMU that then does not answer may have its reasons here) */
		printf("adreno: %u: the 3D core before it is stopped: status %#x, interrupts %#x, ring read up to %u of %u; the GMU "
		    "sees it busy: %#x\n", step, rd(gpu.base + RBBM_STATUS), rd(gpu.base + RBBM_INT_0_STATUS),
		    rd(gpu.base + CP_RB_RPTR), ring_at, rd(gmu.base + GMU_AO_GPU_CX_BUSY_STATUS));
		core_bus_halt(core_stuck);
		printf("adreno: %u: the GPU block's bus has been halted%s (rbbm_gbif_halt_ack %#x, gbif halt_ack %#x)\n", step,
		    core_stuck ? ", the 3D core's side too, and stays so" : " and let go again", rd(gpu.base + RBBM_GBIF_HALT_ACK),
		    rd(gbif.base + GBIF_HALT_ACK));
	}
	if (core_is_on) {
		put(&gmu, "host2gmu_intr_set", GMU_HOST2GMU_INTR_SET, 1u << 31);
		core_is_on = false;
	}
	if (gmu_talks) {
		hfi_send("\"slumber\"", HFI_PREPARE_SLUMBER, slumber, 3);
		if (!wait_for(&gmu, GMU_AO_GPU_CX_BUSY_STATUS, 1u << 23, 0, 100)) {
			get(&gmu, "ao_gpu_cx_busy_status", GMU_AO_GPU_CX_BUSY_STATUS);
		}
		get(&gmu, "sptprac_pwr_clk_status", GMU_SPTPRAC_PWR_CLK_STATUS);
		get(&gpucc, "gx_gdscr", GPUCC_GX_GDSCR);
		gmu_talks = false;
	}
	if (gmu_runs) {
		put(&gmu, "cm3_sysreset", GMU_CM3_SYSRESET, 1);
		gmu_runs = false;
		gx_off();                               /* (a GMU that has slumbered has done it itself) */
		core_runs = false;                      /* (no register of the 3D core is to be reached from here on) */
	}
	if (zap_is_loaded) {
		/* the next kernel loads its own: see step_zap_load() */
		printf("adreno: %u: the zap shader: %s\n", step, zap_unload() ? "TrustZone has given it up" :
		    "TRUSTZONE DOES NOT GIVE IT UP; the next kernel will find it there");
		zap_is_loaded = false;
	}
	/* vendor's a6xx_rscc_sleep_sequence: the GMU's votes in RPMh are dropped, by the always-on sequencer */
	if (rsc_awake && rd(rscc.base + RSCC_SEQ_MEM_0_DRV0) == 0xeaaae5a0) {
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 1);
		if (!wait_for(&rscc, RSCC_RSC_STATUS0_DRV0, RSCC_ASLEEP, RSCC_ASLEEP, 100)) {
			printf("adreno: %u: the GMU's RPMh channel does not go to sleep\n", step);
		}
		get(&rscc, "rsc_status0_drv0", RSCC_RSC_STATUS0_DRV0);
		put(&gmu, "rscc_control_req", GMU_RSCC_CONTROL_REQ, 0);
	}
	rsc_awake = false;
	if (gmu_space_is_on) {
		space_faulted(&gmu_space);
		space_off(&gmu_space, GMU_MATCH);
		gmu_space_is_on = false;
		power_off = true;
	}
	if (second_space_is_on) {
		space_faulted(&second_space);
		space_off(&second_space, SECOND_MATCH);
		second_space_is_on = false;
	}
	if (second_stream_is_on) {
		put(&smmu, "smr", SMMU_SMR(SECOND_MATCH), 0);
		put(&smmu, "s2cr", SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
		second_stream_is_on = false;
	}
	if (core_space_is_on) {
		space_faulted(&core_space);
		space_off(&core_space, CORE_MATCH);
		core_space_is_on = core_runs = false;
	}
	/*
	 * And the CX half off again, as it was when the phone started: the GMU with all it remembers
	 * and the SMMU lose their power, and the next time starts from nothing (vendor's
	 * a6xx_gmu_suspend). The switch takes votes; ours is all this withdraws.
	 */
	if (power_off && gpucc_answers()) {
		put(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR, rd(gpucc.base + GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && cx_is_on(); i++) {
			sleep_us(100);
		}
		get(&gpucc, "cx_gdscr", GPUCC_CX_GDSCR);
		get(&gpucc, "cx_hw_ctrl", GPUCC_CX_HW_CTRL);
		cx_off = !cx_is_on();
		cx_ours = false;
	}
	/* (and what step 5 turned on in the global controller, once nothing of the GPU's runs: as the phone's start leaves it) */
	if (cx_off) {
		if (gcc_ours.ddrss) {
			put(&gcc, "ddrss_gpu_axi", GCC_DDRSS_GPU_AXI_CBCR, rd(gcc.base + GCC_DDRSS_GPU_AXI_CBCR) & ~CBCR_ENABLE);
		}
		if (gcc_ours.snoc) {
			put(&gcc, "gpu_snoc_dvm_gfx", GCC_GPU_SNOC_DVM_GFX_CBCR, rd(gcc.base + GCC_GPU_SNOC_DVM_GFX_CBCR) & ~CBCR_ENABLE);
		}
		if (gcc_ours.memnoc) {
			put(&gcc, "gpu_memnoc_gfx", GCC_GPU_MEMNOC_GFX_CBCR, rd(gcc.base + GCC_GPU_MEMNOC_GFX_CBCR) & ~CBCR_ENABLE);
		}
		if (gcc_ours.pll_vote) {
			put(&gcc, "pll votes", GCC_PLL_VOTE, rd(gcc.base + GCC_PLL_VOTE) & ~GCC_PLL_VOTE_GPU_DIV);
		}
		if (gcc_ours.pll_main_vote) {
			put(&gcc, "pll main vote", GCC_PLL_VOTE, rd(gcc.base + GCC_PLL_VOTE) & ~GCC_PLL_VOTE_GPU_MAIN);
		}
		bzero(&gcc_ours, sizeof(gcc_ours));
	}
}

/*
 * The same when there is no time for asking: the kernel is on its way back to the loader (the
 * end of a run, a panic). Only the two writes that keep the GMU out of memory that is no longer
 * its to use.
 */
/* Quiet, allocation-free check used during panic/loader_return quiesce before touching Gen8 SMMU MMIO. */
static bool
g8_smmu_clock_on_quiet(void)
{
	uint32_t cfg, qmip;

	if (gcc.base == 0 || gpucc.base == 0) {
		return false;
	}
	cfg = rd(gcc.base + G8_GCC_GPU_CFG_AHB_CBCR);
	qmip = rd(gcc.base + G8_GCC_QMIP_GPU_AHB_CBCR);
	if (!(cfg & CBCR_ENABLE) || ((cfg & CBCR_OFF) && !(cfg & CBCR_HWCG)) ||
	    !(qmip & CBCR_ENABLE) || ((qmip & CBCR_OFF) && !(qmip & CBCR_HWCG))) {
		return false;
	}
	return cx_is_on() && gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR);
}

void
hakios_adreno_quiesce(void)
{
	bool gen8_gbif_tried = false, gen8_gbif_halted = false;

	os_atomic_store(&gpu_gov_stop, 1u, release);
	if (cx_off) {
		return;
	}
	if (gmu_runs) {
		if (is_gen8()) {
			if (gmu.base != 0) {
				g8_gmu_wr(G8_GMU_CM3_SYSRESET_W, 1);
			}
		} else if (gmu.base != 0) {
			wr(gmu.base + GMU_CM3_SYSRESET, 1);
		}
		gmu_runs = false;
	}
	if (core_runs) {
		/*
		 * (only while the 3D core has its power: a stop that a panic cut short after gx_off() leaves core_runs set, and a
		 * register of a block whose power is off hangs the bus)
		 */
		if (is_gen8() ? (gmu.base != 0 && gpu.base != 0 && gbif.base != 0 && g8_gx_is_on()) :
		    (gpucc.base != 0 && gpu.base != 0 && gbif.base != 0 && (rd(gpucc.base + GPUCC_GX_GDSCR) & GDSC_POWER_ON) != 0)) {
			gen8_gbif_tried = true;
			gen8_gbif_halted = core_bus_halt(true);
		}
		core_runs = false;
	}
	if (is_gen8() && (gmu_space_is_on || core_space_is_on || second_stream_is_on || second_space_is_on)) {
		/* Honor gen8_gmu_power_off()'s safeguard and verify SMMU clock + GBIF halt before touching SMMU MMIO. */
		if (gen8_smmu_unsafe || smmu.base == 0 || smmu_pages == 0 || smmu_page == 0 || !g8_smmu_clock_on_quiet()) {
			return;
		}
		if (gen8_gbif_tried && !gen8_gbif_halted) {
			return;
		}
		if (!gen8_gbif_tried && (gbif.base == 0 || !core_bus_halt(false))) {
			return;
		}
	}
	/*
	 * (each stream's match taken away and its stream sent to fault, as space_off() does: a context with its SCTLR alone
	 * cleared is one whose translation is skipped, and what the core or the GMU still writes would go to the physical
	 * memory its addresses name -- somebody else's after the run)
	 */
	if (gmu_space_is_on) {
		wr(smmu.base + SMMU_SMR(GMU_MATCH), 0);
		wr(smmu.base + SMMU_S2CR(GMU_MATCH), SMMU_S2CR_FAULT);
		wr(smmu.base + smmu_context(&gmu_space) + SMMU_CB_SCTLR, 0);
		gmu_space_is_on = false;
	}
	/* (the core's second stream goes through context 0 too: sent to fault before that context stops translating) */
	if (second_stream_is_on) {
		wr(smmu.base + SMMU_SMR(SECOND_MATCH), 0);
		wr(smmu.base + SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
		second_stream_is_on = false;
	}
	if (core_space_is_on) {
		wr(smmu.base + SMMU_SMR(CORE_MATCH), 0);
		wr(smmu.base + SMMU_S2CR(CORE_MATCH), SMMU_S2CR_FAULT);
		wr(smmu.base + smmu_context(&core_space) + SMMU_CB_SCTLR, 0);
		core_space_is_on = false;
	}
	if (second_space_is_on) {
		wr(smmu.base + SMMU_SMR(SECOND_MATCH), 0);
		wr(smmu.base + SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
		wr(smmu.base + smmu_context(&second_space) + SMMU_CB_SCTLR, 0);
		second_space_is_on = false;
	}
}

/* ---- the GPU kept on, for the system to draw with --------------------------------------------------- */

/*
 * With boot-arg adreno_keep=1 the steps are not undone: the GPU block stays as step 21 leaves it,
 * the 3D core powered and taking commands, and the service HakiosGPU (iokit/Kernel/BoardGPU.cpp)
 * hands it to programs through the interface of Linux's msm driver, which is what Mesa's
 * freedreno speaks. That file keeps the buffers and the clients; what is the GPU's is here:
 * addresses in the 3D core's SMMU context, the ring, and the word by which the core says how
 * far it has got (a "fence": a submission's number, written by the core when it is through
 * with it). The caller holds one lock around all of these.
 *
 * Boot-arg gpu_recover=1: a submission the core never finishes does not cost the rest of the
 * run. The core's own half is reset and started again, and what was outstanding is given up
 * (hakios_gpu_recover() below, which says what is done and which source says so). Without it
 * such a submission is only reported, and the GPU stays stopped.
 */
#define GPU_CHIP_ID             (gpu_profile ? (uint64_t)gpu_profile->chip_id : 0x06030500ull)
#define GPU_ADDRESSES_START     0x20000000ull   /* above everything the steps use; below 4 GB, as Linux keeps them */
#define GPU_ADDRESSES_SIZE      0xe0000000ull
#define GPU_ADDRESSES_SIZE_GEN8 0xd0000000ull   /* leaves [0xf0000000, 0x100000000) reserved for Gen8 secure TSB */

static inline uint64_t
gpu_va_size(void)
{
	return is_gen8() ? GPU_ADDRESSES_SIZE_GEN8 : GPU_ADDRESSES_SIZE;
}
#define GPU_FENCE_AT            0x40            /* in the scratch page */
#define GPU_TIMES_AT            0x400           /* ... and when the core began and ended each of its last submissions */
#define GPU_TIMES               64
#define CP_ALWAYS_ON_COUNTER    0x0980          /* ticks of the 19.2 MHz crystal, 64 bits: for the core to read itself */
#define CP_REG_TO_MEM           0x3e
#define CP_SCRATCH_REG2         0x0885
#define CP_IB1_BASE             GPU_WORD(0x0928)
#define CP_IB1_REM_SIZE         GPU_WORD(0x092a)
#define CP_IB2_BASE             GPU_WORD(0x092b)
#define CP_IB2_REM_SIZE         GPU_WORD(0x092d)
#define CP_INDIRECT_BUFFER      0x3f
#define EVENT_INVALIDATE_DEPTH  0x18
#define EVENT_INVALIDATE_COLOR  0x19
/* Gen8 CP_EVENT_WRITE7 (opcode 0x46, 4 payload dwords): WRITE_ENABLED (bit 27) | CACHE_CLEAN (0x31), no IRQ. */
#define G8_EVENT_CACHE_CLEAN_TS 0x08000031u
/* and, for a core that has stopped answering (gpu_recover=1: hakios_gpu_recover() below) */
#define RBBM_SW_RESET_CMD       GPU_WORD(0x0043)        /* a6xx.xml; 1 holds the 3D core's own half (GX) in reset */
#define RBBM_INT_CLEAR_CMD      GPU_WORD(0x0037)        /* the bits of rbbm_int_0_status written here are forgotten */
#define GMU_PWR_COL_KEEPALIVE   GMU_WORD(0x50c3)        /* a6xx_gmu.xml; 1: the GMU keeps the core powered, whatever it makes of it */
#define GMU_AHB_FENCE_STATUS_CLR GMU_WORD(0x9314)       /* the bits of ahb_fence_status written here are forgotten */
#define GPU_RECOVERIES          64                      /* at most in one run: a program that hangs every submission fills no log with this */

static bool gpu_kept;
static uint32_t gpu_fence;              /* the number of the last submission */
static uint32_t gpu_committed_fence;    /* last committed submission fence (published atomically after ring_send) */
static uint32_t gpu_timed;              /* ... of the last whose times have been added up */
static uint64_t gpu_ticks;              /* how long the core has worked on the submissions added up */
static uint32_t gpu_timed_count;
static uint32_t gpu_timed_by[7];        /* ... how many of them under 0.1, 0.25, 0.5, 1, 2, 4 ms, and longer */
static uint32_t gpu_exact = 1;          /* boot-arg gpu_exact=0: the core does not wait to be idle before it notes the time */
static uint32_t gpu_recover;            /* boot-arg gpu_recover=1: a core that has stopped answering is reset and given work again */
static uint32_t gpu_recoveries;         /* ... and how many times that has been done in this run */
uint32_t gpu_log;                       /* boot-arg gpu_log=1: a line for every submission and the time the core spent on it */
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
static struct {
	uint64_t start, size;
} gpu_free[1024];                       /* the addresses not in use, in order */
static unsigned gpu_free_count;

/*
 * ---- the 3D core's addresses, and who owns them -------------------------------------------
 *
 * There is one address space for everything the 3D core reads and writes: context 0 of the
 * GPU's SMMU, 39 bits of it, three levels of 4K pages, made by step 18 (core_space above).
 * Below GPU_ADDRESSES_START the steps put their own blocks at constants of their own -- the
 * ring at 0x01000000, the microcode at 0x01100000, the scratch page at 0x01200000, the test's
 * target at 0x10000000 -- and those are constants and not allocations: there is one of each
 * for the whole run. From GPU_ADDRESSES_START up the addresses are handed out a buffer at a
 * time by hakios_gpu_address() out of gpu_free, which is this driver's whole allocator: a
 * list of what is not in use, lowest first, first fit, coalesced when given back.
 *
 * That division of labour is Linux's msm, not an invention here. There the kernel picks an
 * address out of a drm_mm when a buffer is first asked about and keeps it in the object until
 * the object goes (msm_gem_get_iova -> get_vma_locked), and userspace only asks:
 * MSM_INFO_GET_IOVA. Mesa's freedreno does exactly that and nothing else -- fd_bo_init_common
 * sets bo->iova from msm_bo_iova(), one GEM_INFO call per buffer -- so the kernel is the
 * allocator for both of this port's consumers and neither of them fights it.
 *
 * One thing to know before anything is built on these addresses: there is one space, so an
 * address is the same memory in every program. That is what makes an argument buffer possible
 * at all -- a buffer of addresses means something wherever it is read -- and it is also why
 * one program's shader can reach another's buffers by naming an address it was never given.
 * Nothing here can check an address a shader computes; only page tables of the client's own
 * could, and there is one context for everybody (space_on() above, context 0).
 *
 * boot-arg gpu_va:
 *   0 (the default)  as it has always been. Addresses packed one allocation after another,
 *                    and VA_START/VA_SIZE not answered.
 *   1                VA_START and VA_SIZE answered, and the space's state printed with the
 *                    other GPU numbers. Not one address changes.
 *   2               ... and a granule of addresses left unmapped after every buffer, so that a
 *                    read or a write that runs off the end of one buffer falls into nothing and
 *                    the SMMU says so with the address (space_faulted()) instead of landing
 *                    silently in whatever buffer was made next. This is for argument buffers
 *                    above all: there the GPU dereferences an address that a program wrote into
 *                    memory, and a wrong address is otherwise indistinguishable from wrong data.
 *                    Every address moves, so it is not the default.
 *
 * Why VA_START and VA_SIZE are behind the arg rather than always answered: in msm they mean
 * "this space is yours to place buffers in", and msm refuses them outright to a client that
 * does not have page tables of its own (adreno_gpu.c, adreno_get_param: -EINVAL when
 * ctx->aspace == gpu->aspace). Here every client is in the one context 0, so the honest
 * default is msm's refusal; with the arg they are answered as what they are here, which is
 * the range the kernel allocates out of -- a number to size a heap or maxBufferLength against,
 * not a licence to place anything. Nothing in Mesa is affected either way: freedreno asks
 * VA_SIZE only at drm version 9 and up (FD_VERSION_VA_SIZE), and components/metal/tools/mesa/darwin-drm says 1.7.
 */
uint32_t gpu_va;                        /* boot-arg gpu_va: 0 as before, 1 describe, 2 also guard */
#define GPU_ADDRESS_GRANULE     0x10000ull      /* what one allocation is rounded up to */
static uint64_t gpu_va_used;            /* addresses handed out and not given back */
static uint32_t gpu_va_live;            /* ... to how many buffers */
static unsigned gpu_va_holes;           /* the most entries of gpu_free ever in use at once */
static uint64_t gpu_va_lost;            /* given back, and gpu_free had no room to remember it */
static uint32_t gpu_va_refused;         /* allocations that found no run long enough */

/*
 * How many addresses a buffer of so many bytes takes. Both ends of the allocator use this, so
 * the guard is part of the allocation and not a hole left between two: a buffer given back
 * returns its guard with it and the free list coalesces exactly as it did without the arg.
 * A hole per live buffer would instead fill the 1024 entries and start losing addresses.
 */
static uint64_t
gpu_address_span(uint64_t size)
{
	uint64_t span = (size + (GPU_ADDRESS_GRANULE - 1)) & ~(GPU_ADDRESS_GRANULE - 1);

	return gpu_va >= 2 ? span + GPU_ADDRESS_GRANULE : span;
}

extern void HakiosGPUStart(void);
extern void HakiosGPUStop(void);       /* takes the clients' lock, then calls hakios_gpu_stop() */
static void gpu_block_stop(void);

/*
 * A run that ends in order -- its time is up, the host asks for the end, five fingers on the
 * screen, a halt: whoever is about to call loader_return() for one of these calls
 * hakios_adreno_stop() first, from a thread that may wait -- gives the GPU back as the steps'
 * own ending does, and the next kernel finds the GPU block as the phone's start leaves it. A
 * panic cannot: it leaves the GPU block running but quiet (hakios_adreno_quiesce()), and the
 * next kernel's step 4 takes it down (stale_stop()). Boot-arg adreno_dirty=1 makes every ending
 * a panic's in this respect, to see that work.
 */
static bool gpu_gov_quiesce(void);
static bool gen8_preempt_on;
static volatile bool gen8_preempt_halted;
static bool gen8_preempt_all_done(void);
static bool gen8_preempt_stop(void);

void
hakios_gpu_stop(void)
{
	if (gpu_kept) {
		uint32_t waited = 0;

		gpu_kept = false;                       /* (nothing more is taken) */
		os_atomic_store(&gpu_committed_fence, 0u, release);
		if (!gpu_gov_quiesce()) {               /* stop Gen8 DVFS thread before HFI_PREPARE_SLUMBER */
			printf("adreno: gpu_gov thread did not stop before shutdown; leaving GPU powered for stale_stop\n");
			return;
		}
		quiet = false;
		/*
		 * What the core has been given, it finishes first: told to slumber in the middle of a
		 * frame, the GMU may not answer. Half a second at the most; then its bus is halted
		 * for good, and its power switched off from here.
		 */
		if (os_atomic_load(&gen8_preempt_on, acquire)) {
			while (!gen8_preempt_all_done() && waited < 5000) {
				sleep_us(100);
				waited++;
			}
			if (!gen8_preempt_stop()) {
				printf("adreno: gen8 preemption thread did not stop before shutdown; leaving GPU powered for stale_stop\n");
				return;
			}
			core_stuck = !gen8_preempt_all_done();
		} else {
			while (!hakios_gpu_done(gpu_fence) && waited < 5000) {
				sleep_us(100);
				waited++;
			}
			core_stuck = !hakios_gpu_done(gpu_fence);
		}
		printf("adreno: the run is about to end: the GPU is given back (%s after %u us)\n",
		    core_stuck ? "STILL AT WORK" : "it had finished what it was given", 100 * waited);
		gpu_block_stop();
	}
}

void
hakios_adreno_stop(void)
{
	uint32_t dirty = 0;

	if (gpu_kept && !(PE_parse_boot_argn("adreno_dirty", &dirty, sizeof(dirty)) && dirty)) {
		HakiosGPUStop();
	}
}

bool
hakios_gpu_ready(void)
{
	return gpu_kept;
}

bool
hakios_gpu_preempt_active(void)
{
	return os_atomic_load(&gen8_preempt_on, acquire);
}

/*
 * The 3D core's clock now, as the SoC's frequency counter measures it, in MHz (28 ms, asleep); 0 when the GPU is
 * not up or its core has no power. For board/thermal.c's lines: the core's speed is the GMU's to set, and a GPU
 * slowed by heat is told apart from a slow frame only so.
 */
uint32_t
hakios_adreno_core_mhz(void)
{
	uint32_t hz;

	if (!gpu_kept || !core_is_on) {
		return 0;
	}
	if (is_gen8()) {
		return core_khz / 1000u;
	}
	hz = measure(GPUCC_DEBUG_GX_GFX3D);
	return hz == MEASURE_FAILED ? 0 : (hz + 500000) / 1000000;
}

/* The answers to msm's GET_PARAM (Linux's adreno_get_param for this GPU; the numbers are msm_drm.h's). */
bool
hakios_gpu_parameter(uint32_t which, uint64_t *value)
{
	if (gpu_profile == NULL) { return false; }
	switch (which) {
	case 0x01:                              /* GPU_ID: none, the chip ID says it */
	case 0x08:                              /* PP_PGTABLE */
	case 0x09:                              /* FAULTS */
	case 0x0a:                              /* SUSPENDS */
	case 0x11:                              /* RAYTRACING */
	case 0x15:                              /* HAS_PRR */
	case 0x17:                              /* AQE */
		*value = 0;
		return true;
	case 0x06:                              /* GMEM_BASE */
		*value = is_gen8() ? 0x04000000ull : 0;
		return true;
	case 0x02:                              /* GMEM_SIZE */
		*value = (is_gen8() && gen8_gmem_bytes != 0) ? gen8_gmem_bytes : gpu_profile->gmem_bytes;
		return true;
	case 0x03:                              /* CHIP_ID, with the speed bin above it */
		*value = GPU_CHIP_ID | (uint64_t)speed_bin << 32;
		return true;
	case 0x04:                              /* MAX_FREQ */
		if (is_gen8() && gpu_profile->speed_count > 1) {
			*value = (uint64_t)gpu_profile->speeds[gpu_profile->speed_count - 1].khz * 1000ull;
		} else {
			*value = core_khz * 1000ull;
		}
		return true;
	case 0x05:                              /* TIMESTAMP */
		*value = mach_absolute_time();
		return true;
	case 0x07:                              /* PRIORITIES */
		*value = 1;
		return true;
	case 0x10:                              /* HIGHEST_BANK_BIT */
		*value = gpu_profile->highest_bank_bit;
		return true;
	case 0x12:                              /* UBWC_SWIZZLE */
		*value = 6;
		return true;
	case 0x13:                              /* MACROTILE_MODE */
		*value = 1;
		return true;
	case 0x14:                              /* MSM_PARAM_UCHE_TRAP_BASE */
		*value = 0x0001fffffffff000ull;
		return true;
	case 0x0e:                              /* VA_START */
	case 0x0f:                              /* VA_SIZE */
		/*
		 * Addresses are ours to give, so without gpu_va these are refused, which is what
		 * Linux's msm does for a client that shares the GPU's own page tables. With the
		 * arg they say what the range the kernel allocates out of is -- see gpu_va above.
		 */
		if (gpu_va == 0) {
			return false;
		}
		*value = which == 0x0e ? GPU_ADDRESSES_START : gpu_va_size();
		return true;
	default:
		return false;
	}
}

/*
 * Addresses for a buffer of so many bytes; 0: none left. The address is the buffer's from here
 * until hakios_gpu_address_free(): nothing moves a live buffer, which is what userspace is
 * promised when it asks MSM_INFO_GET_IOVA once and keeps the answer (as freedreno does).
 */
uint64_t
hakios_gpu_address(uint64_t size)
{
	/*
	 * (a size of 0, or one within a granule of 2^64, made a span of 0: an address given and not taken from the free
	 * list, given again to the next buffer, and its free later a hole of nothing that made the real one's look freed twice)
	 */
	if (size == 0 || size > UINT64_MAX - 2 * GPU_ADDRESS_GRANULE) {
		gpu_va_refused++;
		return 0;
	}
	size = gpu_address_span(size);
	for (unsigned i = 0; i < gpu_free_count; i++) {
		if (gpu_free[i].size >= size) {
			uint64_t address = gpu_free[i].start;

			gpu_free[i].start += size;
			gpu_free[i].size -= size;
			if (gpu_free[i].size == 0) {
				memmove(&gpu_free[i], &gpu_free[i + 1], (--gpu_free_count - i) * sizeof(gpu_free[0]));
			}
			gpu_va_used += size;
			gpu_va_live++;
			return address;
		}
	}
	gpu_va_refused++;
	return 0;
}

void
hakios_gpu_address_free(uint64_t address, uint64_t size)
{
	unsigned at;

	size = gpu_address_span(size);
	for (at = 0; at < gpu_free_count && gpu_free[at].start < address; at++) {
	}
	/* a range that overlaps one that is free already was given back twice: leave the list as it is, instead of merging it into nonsense */
	if ((at > 0 && gpu_free[at - 1].start + gpu_free[at - 1].size > address) ||
	    (at < gpu_free_count && address + size > gpu_free[at].start)) {
		printf("adreno: the addresses %#llx (%#llx bytes) are free already: not given back again\n", address, size);
		return;
	}
	gpu_va_used -= size;
	gpu_va_live--;
	if (at > 0 && gpu_free[at - 1].start + gpu_free[at - 1].size == address) {
		gpu_free[at - 1].size += size;
		if (at < gpu_free_count && address + size == gpu_free[at].start) {
			gpu_free[at - 1].size += gpu_free[at].size;
			memmove(&gpu_free[at], &gpu_free[at + 1], (--gpu_free_count - at) * sizeof(gpu_free[0]));
		}
	} else if (at < gpu_free_count && address + size == gpu_free[at].start) {
		gpu_free[at].start = address;
		gpu_free[at].size += size;
	} else if (gpu_free_count < sizeof(gpu_free) / sizeof(gpu_free[0])) {
		memmove(&gpu_free[at + 1], &gpu_free[at], (gpu_free_count++ - at) * sizeof(gpu_free[0]));
		gpu_free[at].start = address;
		gpu_free[at].size = size;
	} else {
		/*
		 * These addresses are lost: there is no room to remember the hole, and handing
		 * them out again without remembering would hand out somebody's live buffer. It
		 * is counted rather than passed over in silence, because a program that makes
		 * and frees buffers in an order that leaves 1024 holes loses address space
		 * steadily and nothing else would say so.
		 */
		gpu_va_lost += size;
	}
	if (gpu_free_count > gpu_va_holes) {
		gpu_va_holes = gpu_free_count;
	}
}

/*
 * What the 3D core's address space holds, for whoever prints the GPU's numbers (gpu_va=1).
 * `largest` is the longest run of addresses still free -- what the biggest buffer that can
 * still be made is bounded by -- and `most` is the most holes there have ever been at once,
 * which is the distance to the one way this allocator fails: at 1024 it starts losing them.
 */
void
hakios_gpu_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most, uint64_t *lost,
    uint32_t *refused)
{
	*largest = 0;
	for (unsigned i = 0; i < gpu_free_count; i++) {
		if (gpu_free[i].size > *largest) {
			*largest = gpu_free[i].size;
		}
	}
	*used = gpu_va_used;
	*live = gpu_va_live;
	*holes = gpu_free_count;
	*most = gpu_va_holes;
	*lost = gpu_va_lost;
	*refused = gpu_va_refused;
}

/*
 * One 4K page of ours at an address of the 3D core's; after the last of a buffer's, hakios_gpu_mapped(). A page the
 * kernel does not manage (not memory it hands out: a carve-out, or a device's registers) is said, the first few of a
 * run: a 3D core writing where no memory answers would stop the bus behind it, every core of the SoC with it.
 */
extern boolean_t pmap_valid_page(ppnum_t pn);
static unsigned gpu_unmanaged_said;

bool
hakios_gpu_map(uint64_t address, uint64_t phys, bool read_only)
{
	if (gpu_unmanaged_said < 8 && !pmap_valid_page((ppnum_t)(phys >> PAGE_SHIFT))) {
		gpu_unmanaged_said++;
		printf("adreno: gpu: %#llx mapped to %#llx%s, a page the kernel does not manage\n", address, phys,
		    read_only ? " (read only)" : "");
	}
	return space_map(&core_space, address, phys, pte_core() | (read_only ? PTE_READ_ONLY : 0));
}

void
hakios_gpu_mapped(void)
{
	space_commit(&core_space);
}

static bool gpu_unmap_pending;

void
hakios_gpu_unmap_defer(uint64_t address, uint64_t size)
{
	if (size == 0) {
		return;
	}
	for (uint64_t offset = 0; offset < size; offset += 4096) {
		space_map(&core_space, address + offset, 0, 0);
	}
	gpu_unmap_pending = true;
}

bool
hakios_gpu_unmap_flush(void)
{
	uint32_t context;

	if (!gpu_unmap_pending && core_space.retire_head < 0) {
		return true;
	}
	context = smmu_context(&core_space);
	space_commit(&core_space);
	if (!gpu_kept) {
		space_reclaim_retired(&core_space);
		gpu_unmap_pending = false;
		return true;            /* (the GPU given back: its SMMU context is off, and its registers not to be touched) */
	}
	wr(smmu.base + context + SMMU_CB_TLBIASID, core_space.context);
	wr(smmu.base + context + SMMU_CB_TLBSYNC, 1);
	/* (the pages go back to the system once this returns: what the TLB held of them is gone first, 10 ms at most) */
	for (int i = 0; i < 1000 && (rd(smmu.base + context + SMMU_CB_TLBSTATUS) & 1); i++) {
		spin_us(10);
	}
	if (rd(smmu.base + context + SMMU_CB_TLBSTATUS) & 1) {
		printf("adreno: gpu: the SMMU's TLB did not say it had forgotten unmapped batch: the 3D core may yet reach them, and they "
		    "stay its own\n");
		return false;
	}
	space_reclaim_retired(&core_space);
	gpu_unmap_pending = false;
	return true;
}

bool
hakios_gpu_unmap(uint64_t address, uint64_t size)
{
	hakios_gpu_unmap_defer(address, size);
	return hakios_gpu_unmap_flush();
}

/* Memory that the 3D core and a program see without this processor's cache in between: out of that cache. */
void
hakios_gpu_to_memory(void *start, uint64_t size)
{
	to_memory((vm_offset_t)start, size);
}

/*
 * gpu_fair_ms (iokit/Kernel/BoardGPU.cpp): every program but the window server submits once its last submission is done
 * or that many milliseconds have gone by. 30 by default: Maps panned, A/B in one boot (26.11, fair2/fair3), 60.5 -> 65.2
 * frames a second at 2x samples and 42 -> 50.5 at 4x, the frames over 34 ms 52-61 -> 1-9 a stretch -- Maps handed the
 * GPU frame after frame, 71 a second where the window server showed 54, each of the window server's waiting ~30 ms behind
 * them. Boot-arg gpu_fair_ms=N sets it (0: off); sysctl kern.hakios.gpu_fair_ms changes it in a run.
 */
uint32_t hakios_gpu_fair_ms = 30;
SYSCTL_DECL(_kern_hakios);
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_fair_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_gpu_fair_ms, 0,
    "every program but the window server waits for its last GPU submission, at most this many ms (0: off)");

/*
 * The GPU's programs' buffers given back and kept for the next of the same size (iokit/Kernel/BoardGPU.cpp, struct
 * gpu_kept) are let go once given back longer than this many seconds ago (0: only when their program asks again, as
 * before); sysctl kern.hakios.gpu_kept_seconds. And what every program holds, a line each: sysctl kern.hakios.gpu_memory.
 */
uint32_t hakios_gpu_kept_seconds = 30;
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_kept_seconds, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_gpu_kept_seconds, 0,
    "a GPU buffer kept for its program is let go this many seconds after it was given back (0: never so)");

uint32_t hakios_gpu_trim_low = 12;
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_trim_low, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_gpu_trim_low, 0,
    "memorystatus_level percentage below which GPU spare/kept caches soft-trim to mild floor (critical drain at <5%)");

uint32_t hakios_gpu_spare_resume = 16;
SYSCTL_UINT(_kern_hakios, OID_AUTO, gpu_spare_resume, CTLFLAG_RW | CTLFLAG_LOCKED, &hakios_gpu_spare_resume, 0,
    "memorystatus_level percentage at or above which paused GPU spare refill resumes");

extern int hakios_gpu_memory_report(char *out, size_t room);

static int
sysctl_gpu_memory SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	const size_t room = 16384;
	char *text = kalloc_data(room, Z_WAITOK | Z_ZERO);
	int n, error;

	if (text == NULL) {
		return ENOMEM;
	}
	n = hakios_gpu_memory_report(text, room);
	error = SYSCTL_OUT(req, text, (size_t)n + 1);
	kfree_data(text, room);
	return error;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, gpu_memory, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_gpu_memory, "A",
    "what each program of the GPU holds: its own buffers, the surfaces it draws into, what it keeps; and the surfaces");

/*
 * ---- Gen8 2-ring hardware preemption (boot-arg gpu8_preempt=1, opt-in default 0) ----------------------
 *
 * Ported from melvincarroz/ios-hyper (adreno_gen8.c) / Linux a8xx_preempt.c:
 *   - Ring 0 (CORE_RING_ADDRESS = 0x01000000): backboardd (high priority, even tickets)
 *   - Ring 1 (CORE_RING1_ADDRESS = 0x01500000): all other clients (low priority, odd tickets)
 *   - Scratch page layout (4096 bytes at CORE_SCRATCH_ADDRESS = 0x01200000, zero overlap):
 *       +0x00 / +0x04 : ring 0 rptr / bv_rptr shadow (preserved from step 20)
 *       +0x40 / +0x48 : ring 0 fence / BV fence (GPU_FENCE_AT)
 *       +0x50 / +0x58 : ring 1 fence / BV fence
 *       +0x80 / +0x84 : ring 1 rptr / bv_rptr shadow
 *       +0x400..+0x7ff: ring 0 timestamps (64 x 16 bytes)
 *       +0x800..+0xbff: ring 1 timestamps (64 x 16 bytes)
 * When gpu8_preempt=0 (default), gen8_preempt_on remains false and the single-ring code path is
 * completely untouched.
 */
#define G8_PREEMPT_RINGS                2u
#define CORE_RING1_ADDRESS              0x01500000u
#define CORE_SMMU_INFO_ADDRESS          0x01600000u
#define CORE_POSTAMBLE_ADDRESS          0x01700000u
#define CORE_RECORD_ADDRESS(r)          (0x08000000u + 0x01000000u * (r))
#define PREEMPT_RECORD_SIZE             (13536u * 1024u)
#define G8_RPTR_AT(r)                   (0x80u * (r))
#define G8_BV_RPTR_AT(r)                (0x80u * (r) + 4u)
#define G8_BV_FENCE_AT                  (GPU_FENCE_AT + 8u)
#define G8_RING_FENCE_AT(r)             (GPU_FENCE_AT + 0x10u * (r))
#define G8_RING_TIMES_AT(r)             (GPU_TIMES_AT + 0x400u * (r))

#define CP_WAIT_TIMESTAMP               0x14u
#define CP_THREAD_CONTROL               0x17u
#define CP_REG_RMW                      0x21u
#define CP_WAIT_REG_MEM                 0x3cu
#define CP_SET_AMBLE                    0x55u
#define CP_SET_PSEUDO_REG               0x56u
#define CP_SET_PROTECTED_MODE           0x5fu
#define CP_CONTEXT_SWITCH_YIELD         0x6bu
#define G8_THREAD_BR                    1u
#define G8_THREAD_BV                    2u
#define G8_THREAD_BOTH                  3u
#define G8_SYNC_THREADS                 (1u << 31)
#define G8_PSEUDO_SMMU_INFO             0u
#define G8_PSEUDO_NON_SECURE_SAVE_ADDR  1u
#define G8_PSEUDO_NON_PRIV_SAVE_ADDR    3u
#define G8_PSEUDO_COUNTER               4u
#define G8_KMD_AMBLE_TYPE               3u
#define G8_MARKER_IFPC_OFF              0x101u
#define G8_MARKER_IFPC_ON               0x100u
#define G8_MARKER_IB1LIST_START         0x00du
#define G8_MARKER_IB1LIST_END           0x00eu
#define G8_SWITCH_STOP                  (1u << 0)
#define G8_SWITCH_LEVEL(l)              ((l) << 6)
#define G8_SWITCH_USES_GMEM             (1u << 8)
#define G8_SWITCH_SKIP_SAVE_RESTORE     (1u << 9)
#define G8_PREEMPT_RECORD_MAGIC         0xae399d6eu
#define G8_SMMU_INFO_MAGIC              0x241350d5u
#define G8_PREEMPT_WATCHDOG_S           10u
#define G8_PREEMPT_POLL_US              250u

struct g8_preempt_record {
	uint32_t magic, info, errno_, data, cntl, rptr, wptr, pad;
	uint64_t rptr_addr, rbase, counter, bv_rptr_addr;
};
struct g8_cp_smmu_info {
	uint32_t magic, pad;
	uint64_t ttbr0;
	uint32_t asid, context_idr, context_bank;
};

enum { G8_PREEMPT_NONE, G8_PREEMPT_START, G8_PREEMPT_FINISH, G8_PREEMPT_TRIGGERED, G8_PREEMPT_FAULTED };

static uint32_t gpu8_preempt_arg = 0;   /* boot-arg gpu8_preempt=1 (or 2 for SMMU info); default 0 (safe opt-in) */
/*
 * boot-arg gpu8_preempt_ib=1: mid-submission IB1LIST markers (default 0).
 * g8_preempt_trigger() uses G8_SWITCH_SKIP_SAVE_RESTORE (NON_PRIV_SAVE_ADDR /
 * GMEM_SAVE_RESTORE_ADDR unprogrammed), so mid-IB1-list preemption risks
 * clobbering live pipeline/blend/GMEM state; default 0 switches rings cleanly
 * at end-of-submission CP_CONTEXT_SWITCH_YIELD (g8_ring_yield(1)).
 */
static uint32_t gpu8_preempt_ib = 0;
static uint32_t gpu8_preempt_post = 1;  /* boot-arg gpu8_preempt_post=1: perfctr SRAM clear postamble */
static struct gpu_block g8_core_record[G8_PREEMPT_RINGS], g8_core_smmu_info, g8_core_postamble;
static uint32_t g8_postamble_words;
static uint32_t g8_preempt_state, g8_cur_ring, g8_next_ring;
static bool g8_restore_wptr[G8_PREEMPT_RINGS];
static uint32_t g8_last_ticket[G8_PREEMPT_RINGS];
static uint32_t g8_ring_count[G8_PREEMPT_RINGS];
static uint32_t g8_ring_timed[G8_PREEMPT_RINGS];
static uint32_t g8_submit_ring;
static uint64_t g8_preempt_began;
static int g8_preempt_poller;
static uint32_t g8_preempt_running;
static LCK_GRP_DECLARE(g8_preempt_group, "hakios-adreno-preempt");
static LCK_MTX_DECLARE(g8_preempt_lock, &g8_preempt_group);
static struct gpu_block *const g8_ring_blocks[G8_PREEMPT_RINGS] = { &core_ring, &core_ring1 };
static uint32_t *const g8_ring_ats[G8_PREEMPT_RINGS] = { &ring_at, &ring1_at };
static struct {
	uint64_t since, switching, longest;
	uint32_t triggered, completed, faulted, submitted[G8_PREEMPT_RINGS], full[G8_PREEMPT_RINGS];
} g8_preempt_stat;

static inline uint32_t
g8_scratch_word(uint32_t at)
{
	volatile uint32_t *word = (volatile uint32_t *)(core_scratch.memory + at);

	to_memory((vm_offset_t)word, 4);
	return *word;
}

static inline void
g8_ring_select(uint32_t r)
{
	ring_cur_block = g8_ring_blocks[r];
	ring_cur_pos = g8_ring_ats[r];
}

static inline void
g8_ring_thread(uint32_t what)
{
	ring_command(CP_THREAD_CONTROL, 1);
	ring(what);
}

static inline bool
g8_preempt_in_flight(void)
{
	return !(g8_preempt_state == G8_PREEMPT_NONE || g8_preempt_state == G8_PREEMPT_FINISH);
}

static uint32_t
g8_ring_rptr(uint32_t r)
{
	return g8_scratch_word(G8_RPTR_AT(r));
}

static bool
g8_ring_idle(uint32_t r)
{
	return *g8_ring_ats[r] == g8_ring_rptr(r) || g8_scratch_word(G8_RING_FENCE_AT(r)) == g8_last_ticket[r];
}

static bool
gen8_preempt_all_done(void)
{
	for (uint32_t r = 0; r < G8_PREEMPT_RINGS; r++) {
		if (g8_last_ticket[r] != 0 &&
		    (int32_t)(g8_scratch_word(G8_RING_FENCE_AT(r)) - g8_last_ticket[r]) < 0) {
			return false;
		}
	}
	return true;
}

static int
g8_preempt_next_ring(void)
{
	for (uint32_t r = 0; r < G8_PREEMPT_RINGS; r++) {
		if (!g8_ring_idle(r)) {
			return (int)r;
		}
	}
	return -1;
}

static void
g8_preempt_update_wptr(uint32_t r)
{
	if (g8_restore_wptr[r]) {
		(void)g8_fenced_write(G8_CP_RB_WPTR, *g8_ring_ats[r], G8_AHB_FENCE_WRITEDROPPED0);
		g8_restore_wptr[r] = false;
	}
}

static void
g8_preempt_keepalive(bool on)
{
	g8_gmu_wr(G8_GMU_PWR_COL_PREEMPT_KEEPALIVE, on ? 1u : 0u);
}

static void
g8_preempt_trigger(void)
{
	int pick;
	uint32_t r;

	if (g8_preempt_state != G8_PREEMPT_NONE) {
		return;
	}
	g8_preempt_state = G8_PREEMPT_START;
	pick = g8_preempt_next_ring();
	if (pick < 0 || (uint32_t)pick == g8_cur_ring) {
		g8_preempt_state = G8_PREEMPT_FINISH;
		g8_preempt_update_wptr(g8_cur_ring);
		g8_preempt_state = G8_PREEMPT_NONE;
		return;
	}
	r = (uint32_t)pick;
	{
		struct g8_preempt_record *rec = (struct g8_preempt_record *)g8_core_record[r].memory;

		rec->wptr = *g8_ring_ats[r];
		to_memory((vm_offset_t)rec, sizeof(*rec));
	}
	{
		uint64_t restore_addr = CORE_RECORD_ADDRESS(r);
		uint64_t smmu_addr = gpu8_preempt_arg == 2u ? (uint64_t)(CORE_SMMU_INFO_ADDRESS + 0x1000u * r) : 0ull;
		uint32_t cntl = G8_SWITCH_LEVEL(1u) | G8_SWITCH_USES_GMEM | G8_SWITCH_SKIP_SAVE_RESTORE | G8_SWITCH_STOP;

		/*
		 * Matches msm_kgsl.ko:gen8_preemption_trigger (0x68418-0x68574): assert PREEMPT_KEEPALIVE,
		 * wake GX from IFPC via fenced writes in range 1 (0x8c0..0x8c8, WRITEDROPPED1) + wait for
		 * RPMH_POWER_STATE active transition (0x59824) before triggering CP_CONTEXT_SWITCH_CNTL.
		 */
		g8_restore_wptr[r] = false;
		g8_preempt_keepalive(true);
		hakios_barrier();
		if (!g8_fenced_write(G8_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR, (uint32_t)restore_addr,
		    G8_AHB_FENCE_WRITEDROPPED1) ||
		    (gpu_ifpc != 0 && !g8_wait_for_active_transition()) ||
		    !g8_fenced_write(G8_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR + 1u, (uint32_t)(restore_addr >> 32),
		    G8_AHB_FENCE_WRITEDROPPED1) ||
		    !g8_fenced_write(G8_CP_CONTEXT_SWITCH_SMMU_INFO, (uint32_t)smmu_addr, G8_AHB_FENCE_WRITEDROPPED1) ||
		    !g8_fenced_write(G8_CP_CONTEXT_SWITCH_SMMU_INFO + 1u, (uint32_t)(smmu_addr >> 32),
		    G8_AHB_FENCE_WRITEDROPPED1)) {
			g8_preempt_keepalive(false);
			g8_preempt_state = G8_PREEMPT_NONE;
			return;
		}
		g8_next_ring = r;
		g8_preempt_began = mach_absolute_time();
		g8_preempt_stat.triggered++;
		g8_preempt_state = G8_PREEMPT_TRIGGERED;
		hakios_barrier();
		if (!g8_fenced_write(G8_CP_CONTEXT_SWITCH_CNTL, cntl, G8_AHB_FENCE_WRITEDROPPED1)) {
			g8_preempt_stat.triggered--;
			g8_preempt_keepalive(false);
			g8_preempt_state = G8_PREEMPT_NONE;
			return;
		}
		(void)rd(gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_CNTL));
	}
}

static bool
g8_preempt_poll(void)
{
	if (!os_atomic_load(&gen8_preempt_on, acquire) || gen8_preempt_halted || gpu_gx_lost) {
		return false;
	}
	if (g8_preempt_state == G8_PREEMPT_TRIGGERED) {
		uint64_t now = mach_absolute_time(), ns = 0;
		uint32_t cntl = rd(gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_CNTL));

		absolutetime_to_nanoseconds(now - g8_preempt_began, &ns);
		if ((cntl & G8_SWITCH_STOP) != 0) {
			if (ns < (uint64_t)G8_PREEMPT_WATCHDOG_S * NSEC_PER_SEC) {
				return true;
			}
			g8_preempt_state = G8_PREEMPT_FAULTED;
			g8_preempt_stat.faulted++;
			printf("adreno: gpu: Gen8 PREEMPTION FAULTED: switch ring %u -> %u hung >%us (cntl %#x, level %#x, int %#x)\n",
			    g8_cur_ring, g8_next_ring, G8_PREEMPT_WATCHDOG_S, cntl,
			    rd(gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_LEVEL_STATUS)),
			    rd(gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS)));
			g8_preempt_keepalive(false);
			return false;
		}
		g8_cur_ring = g8_next_ring;
		g8_preempt_state = G8_PREEMPT_FINISH;
		g8_preempt_update_wptr(g8_cur_ring);
		g8_preempt_state = G8_PREEMPT_NONE;
		g8_preempt_keepalive(false);
		g8_preempt_stat.completed++;
		g8_preempt_stat.switching += now - g8_preempt_began;
		if (now - g8_preempt_began > g8_preempt_stat.longest) {
			g8_preempt_stat.longest = now - g8_preempt_began;
		}
		if (gpu_log) {
			hakios_tl("tl: P %u in %llu\n", g8_cur_ring, ns / 1000u);
		}
	}
	if (g8_preempt_state != G8_PREEMPT_NONE) {
		return false;
	}
	g8_preempt_trigger();
	if (g8_preempt_state == G8_PREEMPT_TRIGGERED) {
		return true;
	}
	for (uint32_t r = 0; r < G8_PREEMPT_RINGS; r++) {
		if (r != g8_cur_ring && !g8_ring_idle(r)) {
			return true;
		}
	}
	return false;
}

static void
g8_preempt_thread(void *arg __unused, wait_result_t wr_arg __unused)
{
	for (;;) {
		uint64_t now, ns = 0;
		bool again;

		lck_mtx_lock(&g8_preempt_lock);
		if (gen8_preempt_halted || !os_atomic_load(&gen8_preempt_on, acquire)) {
			lck_mtx_unlock(&g8_preempt_lock);
			break;
		}
		again = g8_preempt_poll();
		now = mach_absolute_time();
		absolutetime_to_nanoseconds(now - g8_preempt_stat.since, &ns);
		if (ns >= 10ull * NSEC_PER_SEC) {
			if (g8_preempt_stat.submitted[0] + g8_preempt_stat.submitted[1] != 0 || g8_preempt_stat.faulted != 0) {
				uint64_t avg_ns = 0, max_ns = 0;

				absolutetime_to_nanoseconds(g8_preempt_stat.completed ?
				    g8_preempt_stat.switching / g8_preempt_stat.completed : 0, &avg_ns);
				absolutetime_to_nanoseconds(g8_preempt_stat.longest, &max_ns);
				printf("adreno: gpu: Gen8 preemption 10s: %u trig, %u done, %u fault; avg %llu us max %llu us; "
				    "ring0 %u (full %u), ring1 %u (full %u), cur %u\n",
				    g8_preempt_stat.triggered, g8_preempt_stat.completed, g8_preempt_stat.faulted,
				    avg_ns / 1000u, max_ns / 1000u, g8_preempt_stat.submitted[0], g8_preempt_stat.full[0],
				    g8_preempt_stat.submitted[1], g8_preempt_stat.full[1], g8_cur_ring);
			}
			bzero(&g8_preempt_stat, sizeof(g8_preempt_stat));
			g8_preempt_stat.since = now;
		}
		if (again) {
			assert_wait_timeout((event_t)&g8_preempt_poller, THREAD_UNINT, G8_PREEMPT_POLL_US, NSEC_PER_USEC);
		} else {
			assert_wait_timeout((event_t)&g8_preempt_poller, THREAD_UNINT, 10000, NSEC_PER_MSEC);
		}
		lck_mtx_unlock(&g8_preempt_lock);
		thread_block(THREAD_CONTINUE_NULL);
	}
	os_atomic_store(&g8_preempt_running, 0u, release);
}

static bool
gen8_preempt_stop(void)
{
	bool release_keepalive = false;

	lck_mtx_lock(&g8_preempt_lock);
	gen8_preempt_halted = true;
	lck_mtx_unlock(&g8_preempt_lock);
	thread_wakeup((event_t)&g8_preempt_poller);
	for (unsigned i = 0; i < 500 && os_atomic_load(&g8_preempt_running, acquire) != 0; i++) {
		thread_wakeup((event_t)&g8_preempt_poller);
		sleep_ms(1);
	}
	if (os_atomic_load(&g8_preempt_running, acquire) != 0) {
		return false;
	}
	lck_mtx_lock(&g8_preempt_lock);
	if (g8_preempt_state == G8_PREEMPT_TRIGGERED) {
		g8_preempt_state = G8_PREEMPT_NONE;
		release_keepalive = true;
	}
	lck_mtx_unlock(&g8_preempt_lock);
	if (release_keepalive) {
		g8_preempt_keepalive(false);
	}
	os_atomic_store(&gen8_preempt_on, false, release);
	g8_ring_select(0);
	return true;
}

static void
g8_ring_pseudo_regs(uint32_t r)
{
	ring_command(CP_SET_PSEUDO_REG, 12);
	ring(G8_PSEUDO_SMMU_INFO);
	ring(0);
	ring(0);
	ring(G8_PSEUDO_NON_SECURE_SAVE_ADDR);
	ring(CORE_RECORD_ADDRESS(r));
	ring(0);
	ring(G8_PSEUDO_NON_PRIV_SAVE_ADDR);
	ring(0);
	ring(0);
	ring(G8_PSEUDO_COUNTER);
	ring(0);
	ring(0);
	ring_command(CP_SET_AMBLE, 3);
	ring(CORE_POSTAMBLE_ADDRESS);
	ring(0);
	ring(g8_postamble_words | (G8_KMD_AMBLE_TYPE << 20));
}

static void
g8_ring_yield(uint32_t data)
{
	ring_command(CP_CONTEXT_SWITCH_YIELD, 4);
	ring(0);
	ring(0);
	ring(data);
	ring(0);
}

static void
g8_ring_flush(uint32_t r)
{
	to_memory(g8_ring_blocks[r]->memory, g8_ring_blocks[r]->size);
	if (!g8_preempt_in_flight() && g8_cur_ring == r) {
		(void)g8_fenced_write(G8_CP_RB_WPTR, *g8_ring_ats[r], G8_AHB_FENCE_WRITEDROPPED0);
	} else {
		g8_restore_wptr[r] = true;
	}
}

static void
gen8_preempt_setup(void)
{
	volatile uint32_t *postamble;
	uint32_t count = 0;
	uint64_t saved_smmu_info = 0;
	uint32_t saved_gmem_sr_en = 0;
	bool hw_touched = false, ring_published = false, safe_to_free = true;
	thread_t thread;

	if (!is_gen8() || gpu8_preempt_arg == 0) {
		return;
	}
	PE_parse_boot_argn("gpu8_preempt_ib", &gpu8_preempt_ib, sizeof(gpu8_preempt_ib));
	PE_parse_boot_argn("gpu8_preempt_post", &gpu8_preempt_post, sizeof(gpu8_preempt_post));
	printf("adreno: Gen8 preemption (gpu8_preempt=%u): ring 1 at %#x, records at %#x/%#x (%u KB each), ib=%u post=%u\n",
	    gpu8_preempt_arg, CORE_RING1_ADDRESS, CORE_RECORD_ADDRESS(0), CORE_RECORD_ADDRESS(1),
	    PREEMPT_RECORD_SIZE / 1024u, gpu8_preempt_ib, gpu8_preempt_post);
	if (!block_new(&core_space, &core_ring1, CORE_RING1_ADDRESS, CORE_RING_SIZE, pte_core()) ||
	    !block_new(&core_space, &g8_core_smmu_info, CORE_SMMU_INFO_ADDRESS, 0x1000u * G8_PREEMPT_RINGS,
	    pte_gmu() | PTE_READ_ONLY) ||
	    !block_new(&core_space, &g8_core_postamble, CORE_POSTAMBLE_ADDRESS, 0x1000u, pte_gmu() | PTE_READ_ONLY) ||
	    !block_new(&core_space, &g8_core_record[0], CORE_RECORD_ADDRESS(0), PREEMPT_RECORD_SIZE, pte_gmu()) ||
	    !block_new(&core_space, &g8_core_record[1], CORE_RECORD_ADDRESS(1), PREEMPT_RECORD_SIZE, pte_gmu())) {
		printf("adreno: Gen8 preemption: allocation failed; staying on single ring\n");
		goto fail;
	}
	for (uint32_t i = 0; i < core_space.table_count; i++) {
		to_memory((vm_offset_t)core_space.tables[i].table, 4096);
	}
	for (uint32_t r = 0; r < G8_PREEMPT_RINGS; r++) {
		struct g8_preempt_record *rec = (struct g8_preempt_record *)g8_core_record[r].memory;
		struct g8_cp_smmu_info *info = (struct g8_cp_smmu_info *)(g8_core_smmu_info.memory + 0x1000u * r);

		info->magic = G8_SMMU_INFO_MAGIC;
		info->ttbr0 = core_space.tables[0].phys;
		info->asid = 0xdecafbadu;
		info->context_idr = 0;
		info->context_bank = core_space.context;
		rec->magic = G8_PREEMPT_RECORD_MAGIC;
		rec->info = 0;
		rec->data = 0;
		rec->rptr = 0;
		rec->wptr = 0;
		rec->cntl = 0x0000020cu;        /* matches G8_CP_RB_CNTL from step 20 */
		rec->rbase = r == 0 ? CORE_RING_ADDRESS : CORE_RING1_ADDRESS;
		rec->counter = 0;
		rec->rptr_addr = CORE_SCRATCH_ADDRESS + G8_RPTR_AT(r);
		rec->bv_rptr_addr = CORE_SCRATCH_ADDRESS + G8_BV_RPTR_AT(r);
		to_memory(g8_core_record[r].memory, 4096);
	}
	to_memory(g8_core_smmu_info.memory, g8_core_smmu_info.size);

	postamble = (volatile uint32_t *)g8_core_postamble.memory;
	postamble[count++] = 7u << 28 | 3u | odd_parity(3u) << 15 | CP_REG_RMW << 16 | odd_parity(CP_REG_RMW) << 23;
	postamble[count++] = G8_RBBM_PERFCTR_SRAM_INIT_CMD;
	postamble[count++] = 0;
	postamble[count++] = 1;
	postamble[count++] = 7u << 28 | 6u | odd_parity(6u) << 15 | CP_WAIT_REG_MEM << 16 | odd_parity(CP_WAIT_REG_MEM) << 23;
	postamble[count++] = 3u;
	postamble[count++] = G8_RBBM_PERFCTR_SRAM_INIT_STATUS;
	postamble[count++] = 0;
	postamble[count++] = 1;
	postamble[count++] = 1;
	postamble[count++] = 0;
	g8_postamble_words = count;
	if (!gpu8_preempt_post) {
		postamble[0] = 7u << 28 | (count - 1u) | odd_parity(count - 1u) << 15 | CP_NOP << 16 | odd_parity(CP_NOP) << 23;
	}
	to_memory(g8_core_postamble.memory, g8_core_postamble.size);

	need(&gpu);
	if (gpu.base != 0) {
		saved_smmu_info = (uint64_t)rd(gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO)) |
		    ((uint64_t)rd(gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO) + 4u) << 32);
		g8_aperture(0, 1);
		saved_gmem_sr_en = rd(gpu.base + GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE));
		g8_aperture_default();
	}
	hw_touched = true;
	put64(&gpu, "cp_ctx_switch_smmu_info", GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO), 0ull);
	g8_aperture(0, 1);
	put(&gpu, "rb_ctx_switch_gmem_sr_en", GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE), 1u);
	g8_aperture_default();
	(void)gen8_patch_pwrup_reglist();

	g8_preempt_state = G8_PREEMPT_NONE;
	g8_cur_ring = 0;
	ring1_at = 0;
	g8_last_ticket[0] = g8_last_ticket[1] = 0;
	g8_ring_count[0] = g8_ring_count[1] = 0;
	g8_ring_timed[0] = g8_ring_timed[1] = 0;
	g8_restore_wptr[0] = g8_restore_wptr[1] = false;
	gen8_preempt_halted = false;

	{
		uint32_t prev_sent = ring_sent;

		/*
		 * Matches msm_kgsl.ko:gen8_rb_start (0x52898..0x52950): emit CP_SET_PSEUDO_REG,
		 * CP_SET_AMBLE, and CP_CONTEXT_SWITCH_YIELD directly in privileged ring mode
		 * (CP_APRIV_CNTL_PIPE = 0x6f) without turning off CP_SET_PROTECTED_MODE.
		 */
		g8_ring_select(0);
		g8_ring_pseudo_regs(0);
		g8_ring_yield(0);
		if (!ring_run("enable Gen8 2-ring preemption (a8xx_preempt_start)")) {
			/*
			 * If ring_send() succeeded (ring_sent advanced), the CP may still be executing
			 * CP_SET_PSEUDO_REG / CP_SET_AMBLE or holding the IOVAs. Keep the mappings pinned
			 * rather than unmapping/freeing them underneath an active or wedged CP.
			 */
			if (ring_sent != prev_sent) {
				safe_to_free = false;
				printf("adreno: Gen8 preemption: a8xx_preempt_start stalled after WPTR publish; keeping buffers pinned\n");
			} else {
				printf("adreno: Gen8 preemption: a8xx_preempt_start failed before WPTR publish; staying on single ring\n");
			}
			goto fail;
		}
		ring_published = true;
	}
	g8_preempt_stat.since = mach_absolute_time();
	os_atomic_store(&gen8_preempt_on, true, release);
	os_atomic_store(&g8_preempt_running, 1u, release);
	if (kernel_thread_start(g8_preempt_thread, NULL, &thread) != KERN_SUCCESS) {
		os_atomic_store(&g8_preempt_running, 0u, release);
		os_atomic_store(&gen8_preempt_on, false, release);
		printf("adreno: Gen8 preemption: could not start poll thread; staying on single ring\n");
		goto fail;
	}
	thread_deallocate(thread);
	printf("adreno: Gen8 TWO RINGS, HARDWARE PREEMPTION ACTIVE (ring 0 = backboardd, ring 1 = clients)\n");
	return;

fail:
	os_atomic_store(&gen8_preempt_on, false, release);
	if (ring_published) {
		g8_ring_select(0);
		ring_command(CP_SET_PSEUDO_REG, 12);
		ring(G8_PSEUDO_SMMU_INFO);
		ring(0);
		ring(0);
		ring(G8_PSEUDO_NON_SECURE_SAVE_ADDR);
		ring(0);
		ring(0);
		ring(G8_PSEUDO_NON_PRIV_SAVE_ADDR);
		ring(0);
		ring(0);
		ring(G8_PSEUDO_COUNTER);
		ring(0);
		ring(0);
		ring_command(CP_SET_AMBLE, 3);
		ring(0);
		ring(0);
		ring(G8_KMD_AMBLE_TYPE << 20);
		if (!ring_run("clear Gen8 preemption pseudo regs after setup failure")) {
			safe_to_free = false;
			printf("adreno: Gen8 preemption: failed to clear CP pseudo regs; keeping buffers pinned to avoid SMMU UAF\n");
		}
	}
	if (safe_to_free) {
		if (hw_touched) {
			put64(&gpu, "cp_ctx_switch_smmu_info", GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO), saved_smmu_info);
			g8_aperture(0, 1);
			put(&gpu, "rb_ctx_switch_gmem_sr_en", GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE), saved_gmem_sr_en);
			g8_aperture_default();
			(void)gen8_patch_pwrup_reglist();
		}
		block_free(&core_space, &g8_core_record[1]);
		block_free(&core_space, &g8_core_record[0]);
		block_free(&core_space, &g8_core_postamble);
		block_free(&core_space, &g8_core_smmu_info);
		block_free(&core_space, &core_ring1);
		if (core_space_is_on && smmu.base != 0) {
			uint32_t context = smmu_context(&core_space);

			wr(smmu.base + context + SMMU_CB_TLBIASID, core_space.context);
			wr(smmu.base + context + SMMU_CB_TLBSYNC, 1);
			for (int i = 0; i < 1000 && (rd(smmu.base + context + SMMU_CB_TLBSTATUS) & 1); i++) {
				spin_us(10);
			}
		}
		g8_postamble_words = 0;
	}
	g8_preempt_state = G8_PREEMPT_NONE;
	g8_cur_ring = 0;
	g8_ring_select(0);
}

void
hakios_gpu_next_ring(uint32_t ring_idx)
{
	g8_submit_ring = ring_idx != 0 ? 1u : 0u;
}

/* How far the 3D core has got. */
bool
hakios_gpu_done(uint32_t fence)
{
	const uint32_t at = os_atomic_load(&gen8_preempt_on, acquire) ? G8_RING_FENCE_AT(fence & 1u) : GPU_FENCE_AT;
	volatile uint32_t *word = (volatile uint32_t *)(core_scratch.memory + at);

	to_memory((vm_offset_t)word, 4);
	return (int32_t)(*word - fence) >= 0;
}

uint32_t
hakios_gpu_last(void)
{
	return gpu_fence;
}

/*
 * How long (ms) the 3D core has had unfinished work without any fence advancing; 0 when idle or
 * not kept. Called by BoardGPU::gpuWait() and hakios_gpu_submit() under gGPULock so short client
 * waits (e.g. Turnip 100 ms polls) still detect a stuck core after GPU_STUCK_MS (3 s).
 */
uint64_t
hakios_gpu_stuck_ms(void)
{
	static uint64_t since;
	static uint32_t seen;
	uint32_t done;
	bool idle;
	uint64_t now = mach_absolute_time(), ns = 0;

	if (!gpu_kept || core_scratch.memory == 0) {
		return 0;
	}
	if (os_atomic_load(&gen8_preempt_on, acquire)) {
		done = g8_scratch_word(G8_RING_FENCE_AT(0)) + g8_scratch_word(G8_RING_FENCE_AT(1));
		idle = gen8_preempt_all_done();
	} else {
		done = g8_scratch_word(GPU_FENCE_AT);
		idle = gpu_fence == 0 || (int32_t)(done - gpu_fence) >= 0;
	}
	if (done != seen || since == 0 || idle) {
		seen = done;
		since = now;
		return 0;
	}
	absolutetime_to_nanoseconds(now - since, &ns);
	return ns / NSEC_PER_MSEC;
}

/* The core is to write down what time it is: at one end of submission `fence`. */
static void
ring_time(uint32_t fence, uint32_t end)
{
	const uint32_t counter = is_gen8() ? G8_CP_ALWAYS_ON_COUNTER : CP_ALWAYS_ON_COUNTER;

	ring_command(CP_REG_TO_MEM, 3);
	ring(counter | 2u << 18 | 1u << 30);       /* two words, a 64-bit register */
	ring(CORE_SCRATCH_ADDRESS + GPU_TIMES_AT + 16 * (fence % GPU_TIMES) + 8 * end);
	ring(0);
}

/* Add up the times of the submissions the core has finished since this was last done. */
static void
gpu_times(void)
{
	static const uint32_t under[6] = { 1920, 4800, 9600, 19200, 38400, 76800 };     /* (19.2 ticks a microsecond) */

	if (os_atomic_load(&gen8_preempt_on, acquire)) {
		to_memory(core_scratch.memory, 4096);
		for (uint32_t r = 0; r < G8_PREEMPT_RINGS; r++) {
			volatile uint64_t *times = (volatile uint64_t *)(core_scratch.memory + G8_RING_TIMES_AT(r));
			uint32_t done_cnt = g8_ring_count[r];
			uint32_t done_fence = *(volatile uint32_t *)(core_scratch.memory + G8_RING_FENCE_AT(r));

			if (g8_last_ticket[r] != 0 && (int32_t)(done_fence - g8_last_ticket[r]) < 0) {
				uint32_t inflight = (g8_last_ticket[r] - done_fence) / 2u;
				done_cnt = done_cnt > inflight ? done_cnt - inflight : g8_ring_timed[r];
			}
			if (done_cnt - g8_ring_timed[r] > GPU_TIMES) {
				g8_ring_timed[r] = done_cnt - GPU_TIMES;
			}
			while (g8_ring_timed[r] != done_cnt) {
				uint32_t slot = g8_ring_timed[r]++ % GPU_TIMES;

				if (times[2 * slot + 1] > times[2 * slot]) {
					uint64_t ticks = times[2 * slot + 1] - times[2 * slot];
					unsigned by = 0;

					while (by < 6 && ticks >= under[by]) {
						by++;
					}
					gpu_timed_by[by]++;
					gpu_ticks += ticks;
					os_atomic_add(&gpu_total_ticks, ticks, relaxed);
					gpu_timed_count++;
				}
			}
		}
		return;
	}
	volatile uint64_t *times = (volatile uint64_t *)(core_scratch.memory + GPU_TIMES_AT);
	uint32_t done;

	to_memory(core_scratch.memory, 4096);
	done = *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT);
	if (done - gpu_timed > GPU_TIMES) {
		gpu_timed = done - GPU_TIMES;           /* (the older ones have been written over) */
	}
	while (gpu_timed != done) {
		uint32_t slot = ++gpu_timed % GPU_TIMES;

		if (gpu_timed != 0 && times[2 * slot + 1] > times[2 * slot]) {
			uint64_t ticks = times[2 * slot + 1] - times[2 * slot];
			unsigned by = 0;

			if (gpu_log) {
				/* "tl: q FENCE took US from US": what the core spent on that submission, and when it began by the
				 * GPU's always-on counter (19.2 MHz, as the processor's; from another origin, some 21525 s from mach
				 * time on redwood, so against iokit/Kernel/BoardGPU.cpp's tl: Q, when it was given, the gaps
				 * between submissions are what compare) */
				hakios_tl("tl: q %u took %llu from %llu\n", gpu_timed, ticks * 10 / 192, times[2 * slot] * 10 / 192);
			}

			while (by < 6 && ticks >= under[by]) {
				by++;
			}
			gpu_timed_by[by]++;
			gpu_ticks += ticks;
			os_atomic_add(&gpu_total_ticks, ticks, relaxed);
			gpu_timed_count++;
		}
	}
}

/*
 * How long the 3D core has worked since this was last asked, on how many submissions, and how
 * many of those took it under 0.1, 0.25, 0.5, 1, 2, 4 milliseconds and longer.
 */
void
hakios_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	gpu_times();
	*microseconds = gpu_ticks * 10 / 192;
	*submissions = gpu_timed_count;
	memcpy(by, gpu_timed_by, sizeof(gpu_timed_by));
	bzero(gpu_timed_by, sizeof(gpu_timed_by));
	gpu_ticks = 0;
	gpu_timed_count = 0;
}

/*
 * Whether the 3D core's half (GX) has power and its clock, by the GMU's word for it (the CX half, ours for the whole run):
 * Linux's a6xx_gmu_gx_is_on(). A register of the 3D core read or written while GX has neither is a bus access nobody
 * answers, and that does not stop at the core that made it -- the register bus behind it stops, and with it every core
 * of the SoC, the loader's too, without a word. So every register of the 3D core touched after the steps is touched
 * only once this has said yes; the first no is said, with what the GMU and the core's power switch say, and the GPU is
 * then given nothing more (gpu_gx_lost; nor is it looked at or halted when it is given back). It is a guard, not the
 * cause of the runs that stop dead on a submission never seen done (darwin/tools/gpuhang.py): one did, at 550 MHz,
 * with it in place and never having said no.
 */

static bool
gx_on(const char *when)
{
	uint32_t status;

	if (gpu_gx_lost) {
		return false;
	}
	if (is_gen8()) {
		if (gpu_ifpc != 0) {
			uint32_t fw_init = g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W);
			uint32_t gmu_intr = g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W);
			uint32_t pwr_state = g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE);
			bool fw_ok = (fw_init == 0xbabefaceu) ||
			    ((fw_init & GMU_STARTED_MASK) == GMU_STARTED && (fw_init & GMU_FAILED) == 0);
			bool intr_ok = (gmu_intr & G8_GMU2HOST_FAULT_MASK) == 0;
			bool pwr_ok = g8_pwr_state_healthy_ifpc(pwr_state);

			if (fw_ok && intr_ok && pwr_ok) {
				return true;
			}
			gpu_gx_lost = true;
			printf("adreno: gpu: GEN8 GMU UNHEALTHY UNDER IFPC (%s, submission %u): fw_init %#x, gmu2host %#x, "
			    "rpmh_pwr_state %#x, pwr_clk %#x, cx_busy %#x, fence %#x\n", when, gpu_fence, fw_init, gmu_intr,
			    pwr_state, g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W), g8_gmu_rd(G8_GMU_AO_CX_BUSY_STATUS_W),
			    g8_gmu_rd(G8_GMU_AHB_FENCE_STATUS_W));
			return false;
		}
		status = g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W);
		if ((status & 3u) == 0) {
			return true;
		}
		for (int i = 0; i < 5000; i++) {
			uint32_t again;

			spin_us(10);
			again = g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W);
			if ((again & 3u) == 0) {
				printf("adreno: gpu: Gen8 GX recovered (%s, submission %u): pwr_clk %#x -> %#x after %d us\n",
				    when, gpu_fence, status, again, 10 * (i + 1));
				return true;
			}
		}
		gpu_gx_lost = true;
		printf("adreno: gpu: GEN8 3D CORE LOST GX POWER/CLOCK (%s, submission %u): pwr_clk %#x, cx_busy %#x, "
		    "gmu2host %#x, fence %#x, fw_init %#x\n", when, gpu_fence, status,
		    g8_gmu_rd(G8_GMU_AO_CX_BUSY_STATUS_W), g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W),
		    g8_gmu_rd(G8_GMU_AHB_FENCE_STATUS_W), g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W));
		return false;
	}
	status = rd(gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS);
	if ((status & 0xc0) == 0) {
		return true;
	}
	/* (a moment's gap -- the GMU's own clock gating, if it does that -- is waited out, 50 ms at most, and said) */
	for (int i = 0; i < 5000; i++) {
		uint32_t again;

		spin_us(10);
		again = rd(gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS);
		if ((again & 0xc0) == 0) {
			printf("adreno: gpu: the 3D core was without power or clock for a moment (%s, submission %u): sptprac %#x, "
			    "back after %d us\n", when, gpu_fence, status, 10 * (i + 1));
			return true;
		}
	}
	gpu_gx_lost = true;
	printf("adreno: gpu: THE 3D CORE HAS LOST ITS POWER OR CLOCK (%s, submission %u, the core has done %u): sptprac %#x "
	    "(bit 6 power, 7 clock), gx_gdscr %#x, rpmh_power_state %#x, cx_busy %#x, gmu2host %#x, fence status %#x, fw_init "
	    "%#x: nothing of it is touched again, nothing more is given it\n", when, gpu_fence,
	    *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT), status, rd(gpucc.base + GPUCC_GX_GDSCR),
	    rd(gmu.base + GMU_RPMH_POWER_STATE), rd(gmu.base + GMU_AO_GPU_CX_BUSY_STATUS), rd(gmu.base + GMU_GMU2HOST_INTR_INFO),
	    rd(gmu.base + GMU_AHB_FENCE_STATUS), rd(gmu.base + GMU_CM3_FW_INIT_RESULT));
	return false;
}

/*
 * Command buffers for the 3D core to run, in order: each an address and a count of words. As
 * Linux's a6xx_submit puts them in the ring. Returns the submission's number; 0: the ring is
 * full and the core is not reading it.
 */
static uint32_t
gen8_submit_rings(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	uint32_t r = g8_submit_ring, wanted = 96u + 4u * count, room = 0, ticket, slot;

	g8_submit_ring = 0;
	if (wanted >= RING_WORDS) {
		return 0;
	}
	lck_mtx_lock(&g8_preempt_lock);
	for (int i = 0; i < 20000; i++) {
		room = (g8_ring_rptr(r) + RING_WORDS - *g8_ring_ats[r] - 1u) % RING_WORDS;
		if (room >= wanted) {
			break;
		}
		if (i == 0) {
			g8_preempt_stat.full[r]++;
		}
		lck_mtx_unlock(&g8_preempt_lock);
		thread_wakeup((event_t)&g8_preempt_poller);
		sleep_us(100);
		lck_mtx_lock(&g8_preempt_lock);
	}
	if (room < wanted) {
		lck_mtx_unlock(&g8_preempt_lock);
		return 0;
	}
	gpu_times();
	ticket = gpu_fence + 1u;
	if ((ticket & 1u) != r) {
		ticket++;
	}
	if (ticket == 0) {
		ticket = 2u;
	}
	gpu_fence = ticket;
	g8_last_ticket[r] = ticket;
	slot = g8_ring_count[r]++ % GPU_TIMES;
	g8_preempt_stat.submitted[r]++;

	g8_ring_select(r);
	g8_ring_thread(G8_SYNC_THREADS | G8_THREAD_BR);
	g8_ring_pseudo_regs(r);
	ring_command(CP_REG_TO_MEM, 3);
	ring(G8_CP_ALWAYS_ON_COUNTER | 2u << 18 | 1u << 30);
	ring(CORE_SCRATCH_ADDRESS + G8_RING_TIMES_AT(r) + 16u * slot);
	ring(0);
	g8_ring_thread(G8_THREAD_BOTH);
	ring_command(CP_SET_MARKER, 1);
	ring(G8_MARKER_IFPC_OFF);
	if (gpu8_preempt_ib) {
		ring_command(CP_SET_MARKER, 1);
		ring(G8_MARKER_IB1LIST_START);
	}
	for (uint32_t i = 0; i < count; i++) {
		ring_command(CP_INDIRECT_BUFFER, 3);
		ring((uint32_t)addresses[i]);
		ring((uint32_t)(addresses[i] >> 32));
		ring(words[i]);
	}
	if (gpu8_preempt_ib) {
		ring_command(CP_SET_MARKER, 1);
		ring(G8_MARKER_IB1LIST_END);
	}
	ring_register(G8_CP_SCRATCH_GLOBAL_REG(2), ticket);
	g8_ring_thread(G8_THREAD_BR);
	ring_command(CP_EVENT_WRITE, 1);
	ring(EVENT_INVALIDATE_DEPTH);
	ring_command(CP_EVENT_WRITE, 1);
	ring(EVENT_INVALIDATE_COLOR);
	g8_ring_thread(G8_THREAD_BV);
	ring_command(CP_EVENT_WRITE, 4);
	ring(G8_EVENT_CACHE_CLEAN_TS);
	ring(CORE_SCRATCH_ADDRESS + G8_RING_FENCE_AT(r) + 8u);
	ring(0);
	ring(ticket);
	g8_ring_thread(G8_THREAD_BR);
	ring_command(CP_WAIT_TIMESTAMP, 4);
	ring(0);
	ring(CORE_SCRATCH_ADDRESS + G8_RING_FENCE_AT(r) + 8u);
	ring(0);
	ring(ticket);
	ring_command(CP_REG_TO_MEM, 3);
	ring(G8_CP_ALWAYS_ON_COUNTER | 2u << 18 | 1u << 30);
	ring(CORE_SCRATCH_ADDRESS + G8_RING_TIMES_AT(r) + 16u * slot + 8u);
	ring(0);
	ring_command(CP_EVENT_WRITE, 4);
	ring(G8_EVENT_CACHE_CLEAN_TS);
	ring(CORE_SCRATCH_ADDRESS + G8_RING_FENCE_AT(r));
	ring(0);
	ring(ticket);
	g8_ring_thread(G8_THREAD_BOTH);
	ring_command(CP_SET_MARKER, 1);
	ring(G8_MARKER_IFPC_ON);
	g8_ring_yield(1);
	g8_ring_select(0);
	g8_ring_flush(r);
	g8_preempt_trigger();
	lck_mtx_unlock(&g8_preempt_lock);
	thread_wakeup((event_t)&g8_preempt_poller);
	os_atomic_store(&gpu_committed_fence, ticket, release);
	os_atomic_store(&gpu_last_submit_at, mach_absolute_time(), release);
	os_atomic_inc(&gpu_submit_seq, release);
	gpu_gov_signal();
	return ticket;
}

uint32_t
hakios_gpu_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	const uint32_t overhead = is_gen8() ? 64u : 26u;
	uint32_t wanted, room = 0, saved_ring_at, saved_fence;

	if (count > (RING_WORDS - overhead - 1u) / 4u) {
		return 0;               /* (more than the ring holds: avoids wrap and ensures room < RING_WORDS) */
	}
	wanted = overhead + 4u * count;

	/*
	 * (the run is ending, or has given the GPU back: its core has no power, and a register of it would hang the bus. The
	 * caller holds the lock hakios_gpu_stop() is called under, so what it sees here stays so until it lets go; a
	 * submission that looked before taking the lock -- BoardGPU.cpp's externalMethod -- is turned away here.)
	 */
	if (!gpu_kept || !gx_on("a submission")) {
		return 0;
	}
	(void)hakios_gpu_stuck_ms();
	if (os_atomic_load(&gen8_preempt_on, acquire)) {
		return gen8_submit_rings(addresses, words, count);
	}

	for (int i = 0; i < 20000; i++) {
		uint32_t rptr = is_gen8() ? g8_scratch_word(G8_RPTR_AT(0)) : rd(gpu.base + CP_RB_RPTR);

		room = (rptr + RING_WORDS - ring_at - 1) % RING_WORDS;
		if (room >= wanted) {
			break;
		}
		sleep_us(100);
	}
	if (room < wanted) {
		return 0;
	}
	gpu_times();
	saved_ring_at = ring_at;
	saved_fence = gpu_fence;
	if (++gpu_fence == 0) {
		gpu_fence = 1;
	}
	if (is_gen8()) {
		/*
		 * Gen8 concurrent-binning (BR/BV) single-ring submission wrapper: Turnip A840 emits
		 * BR+BV packets inside every IB1, so the ring must bracket IBs with CP_THREAD_CONTROL
		 * (THREAD_BOTH) + IFPC_OFF/ON and synchronize BV completion via G8_BV_FENCE_AT before
		 * BR records end timestamp and publishes the submission fence at GPU_FENCE_AT.
		 */
		g8_ring_thread(G8_SYNC_THREADS | G8_THREAD_BR);
		ring_time(gpu_fence, 0);
		g8_ring_thread(G8_THREAD_BOTH);
		ring_command(CP_SET_MARKER, 1);
		ring(G8_MARKER_IFPC_OFF);
		for (uint32_t i = 0; i < count; i++) {
			ring_command(CP_INDIRECT_BUFFER, 3);
			ring((uint32_t)addresses[i]);
			ring((uint32_t)(addresses[i] >> 32));
			ring(words[i]);
		}
		ring_register(G8_CP_SCRATCH_GLOBAL_REG(2), gpu_fence);
		g8_ring_thread(G8_THREAD_BR);
		ring_command(CP_EVENT_WRITE, 1);
		ring(EVENT_INVALIDATE_DEPTH);
		ring_command(CP_EVENT_WRITE, 1);
		ring(EVENT_INVALIDATE_COLOR);
		g8_ring_thread(G8_THREAD_BV);
		ring_command(CP_EVENT_WRITE, 4);
		ring(G8_EVENT_CACHE_CLEAN_TS);
		ring(CORE_SCRATCH_ADDRESS + G8_BV_FENCE_AT);
		ring(0);
		ring(gpu_fence);
		g8_ring_thread(G8_THREAD_BR);
		ring_command(CP_WAIT_TIMESTAMP, 4);
		ring(0);
		ring(CORE_SCRATCH_ADDRESS + G8_BV_FENCE_AT);
		ring(0);
		ring(gpu_fence);
		if (gpu_exact) {
			ring_command(CP_WAIT_FOR_IDLE, 0);
		}
		ring_time(gpu_fence, 1);
		ring_command(CP_EVENT_WRITE, 4);
		ring(G8_EVENT_CACHE_CLEAN_TS);
		ring(CORE_SCRATCH_ADDRESS + GPU_FENCE_AT);
		ring(0);
		ring(gpu_fence);
		g8_ring_thread(G8_THREAD_BOTH);
		ring_command(CP_SET_MARKER, 1);
		ring(G8_MARKER_IFPC_ON);
	} else {
		ring_time(gpu_fence, 0);
		ring_command(CP_EVENT_WRITE, 1);
		ring(EVENT_INVALIDATE_DEPTH);
		ring_command(CP_EVENT_WRITE, 1);
		ring(EVENT_INVALIDATE_COLOR);
		for (uint32_t i = 0; i < count; i++) {
			ring_command(CP_INDIRECT_BUFFER, 3);
			ring((uint32_t)addresses[i]);
			ring((uint32_t)(addresses[i] >> 32));
			ring(words[i]);
		}
		if (gpu_exact) {
			ring_command(CP_WAIT_FOR_IDLE, 0);      /* the time is the pipeline's, not the command processor's, which is ahead of it */
		}
		ring_time(gpu_fence, 1);
		ring_register(CP_SCRATCH_REG2, gpu_fence);
		ring_command(CP_EVENT_WRITE, 4);
		ring(EVENT_CACHE_FLUSH);
		ring(CORE_SCRATCH_ADDRESS + GPU_FENCE_AT);
		ring(0);
		ring(gpu_fence);
	}
	if (!ring_send()) {
		printf("adreno: gpu: Gen8 WPTR fenced write failed for submission %u: rolling back ring %u -> %u\n", gpu_fence,
		    ring_at, saved_ring_at);
		ring_at = saved_ring_at;
		gpu_fence = saved_fence;
		return 0;
	}
	os_atomic_store(&gpu_committed_fence, gpu_fence, release);
	os_atomic_store(&gpu_last_submit_at, mach_absolute_time(), release);
	os_atomic_inc(&gpu_submit_seq, release);
	gpu_gov_signal();
	return gpu_fence;
}

/* Change Gen8 GX OPP + DDR bus vote at runtime over HFI; returns true on GMU ACK. */
static bool
gen8_set_perf_level(uint32_t perf_idx)
{
	uint32_t khz, bw_vote, vote[4];
	bool ok;

	if (gpu_profile == NULL || perf_idx < 1 || perf_idx >= gpu_profile->speed_count) {
		return false;
	}
	lck_mtx_lock(&adreno_hfi_lock);
	if (!gpu_kept || gpu_gx_lost || !gmu_talks || !core_is_on || os_atomic_load(&gpu_gov_stop, acquire) != 0) {
		lck_mtx_unlock(&adreno_hfi_lock);
		return false;
	}
	if (perf_idx == gen8_active_perf_idx) {
		lck_mtx_unlock(&adreno_hfi_lock);
		return true;
	}
	khz = gpu_profile->speeds[perf_idx].khz;
	bw_vote = 0xffff0000u | gen8_bw_idx_for_khz(khz);
	vote[0] = 0;
	vote[1] = 1;
	vote[2] = perf_idx;
	vote[3] = bw_vote;
	ok = hfi_send_quiet(HFI_GX_BW_PERF_VOTE, vote, 4);
	if (ok) {
		gen8_active_perf_idx = perf_idx;
		gen8_active_bw_vote = bw_vote;
		core_khz = khz;
	}
	lck_mtx_unlock(&adreno_hfi_lock);
	return ok;
}

#define GPU_GOV_MS                16u
#define GPU_GOV_IDLE_MS           250u
#define GPU_GOV_BOOST_MS          120u
#define GPU_GOV_BOOST_KHZ         580000u /* ~578 MHz (idx 10 on SM8850 Bin 1) */
#define GPU_GOV_BOOST_IDX         10u     /* fallback when profile speeds are unavailable */
#define GPU_GOV_WAKE_KHZ          425000u /* ~422 MHz (idx 7 on SM8850 Bin 1) on wake from idle_sleep */
#define GPU_GOV_WAKE_IDX          7u      /* fallback when profile speeds are unavailable */
#define GPU_GOV_DOWN_HYST         4u      /* 4 ticks (~64 ms at 16 ms) before stepping down */
#define GPU_GOV_THERMAL_START     5u      /* ~25% of 20: begin GPU thermal capping alongside CPU braking */
#define GPU_GOV_THERMAL_CRIT      18u     /* critical thermal: allow dropping below active floor */
#define GPU_GOV_THERMAL_FLOOR_KHZ 385000u /* ~382 MHz (idx 6 on SM8850 Bin 1) active floor while th_s < crit */
#define GPU_GOV_THERMAL_FLOOR_IDX 6u      /* fallback when profile speeds are unavailable */

static uint32_t
gpu_gov_idx_for_khz(const struct adreno_board_profile *p, uint32_t target_khz, uint32_t fallback_idx)
{
	uint32_t best = 0u;
	bool has_nonzero = false;

	if (p == NULL || p->speed_count <= 1u) {
		return fallback_idx > 0u ? fallback_idx : 1u;
	}
	uint32_t top = p->speed_count - 1u;

	for (uint32_t i = 1u; i <= top; i++) {
		uint32_t khz = p->speeds[i].khz;

		if (khz == 0u) {
			continue;
		}
		has_nonzero = true;
		if (khz <= target_khz) {
			best = i;
		}
	}
	if (!has_nonzero) {
		return MIN(top, MAX(1u, fallback_idx));
	}
	return best != 0u ? best : 1u;
}

void hakios_gpu_boost(void);

void
hakios_gpu_boost(void)
{
	uint64_t now = mach_absolute_time();

	os_atomic_store(&gpu_boost_at, now != 0 ? now : 1ull, release);
	gpu_gov_signal();
}

/*
 * Compute the thermal-capped GPU OPP ceiling. Begin stepping the GPU ceiling down smoothly at ~25%
 * of th_of (step 5 of 20, or step 3 of 11 when narrowed by scmi_max/scmi_prime_max) down to an
 * active floor at idx 6 (~382 MHz on SM8850 Bin 1), lifting that floor below critical thermal
 * (step >= 18 when th_of >= 20, or ~90% when th_of < 20).
 */
static uint32_t
gpu_gov_compute_cap(uint32_t min_idx, uint32_t max_idx, uint32_t th_s, uint32_t th_of, uint32_t th_g)
{
	uint32_t cap = max_idx;

	if (th_of != 0) {
		uint32_t start = th_of >= 20u ? GPU_GOV_THERMAL_START :
		    MIN(th_of, MAX(1u, (th_of * 25u + 50u) / 100u));
		uint32_t crit = th_of >= 20u ? GPU_GOV_THERMAL_CRIT :
		    MIN(th_of, MAX(start + 1u, (th_of * 90u + 50u) / 100u));

		if (th_s >= start) {
			uint32_t eff_s = MIN(th_s, th_of);
			uint32_t floor_ref = gpu_gov_idx_for_khz(gpu_profile, GPU_GOV_THERMAL_FLOOR_KHZ,
			    GPU_GOV_THERMAL_FLOOR_IDX);
			uint32_t floor_idx = th_s >= crit ? min_idx :
			    MIN(max_idx, MAX(min_idx, floor_ref));

			if (th_of >= start) {
				uint32_t num = eff_s - (start - 1u);
				uint32_t den = th_of - (start - 1u);
				uint32_t drop = ((max_idx - min_idx) * num + den / 2u) / den;

				cap = max_idx > min_idx + drop ? max_idx - drop : min_idx;
			} else {
				cap = min_idx;
			}
			if (cap < floor_idx) {
				cap = floor_idx;
			}
		}
	}
	if (th_g != 0) {
		/* Thermal guard / Low Power Mode step (0..9 -> min_idx..max_idx ceiling) */
		uint32_t gdrop = (max_idx - min_idx) * MIN(th_g, 9u) / 9u;
		uint32_t gcap = max_idx > min_idx + gdrop ? max_idx - gdrop : min_idx;

		if (gcap < cap) {
			cap = gcap;
		}
	}
	return cap;
}

static uint32_t
gpu_gov_compute_target(uint32_t min_idx, uint32_t cap, uint32_t cur, uint32_t wake_idx, uint32_t boost_idx,
    uint32_t raw_busy, uint32_t ewma_busy, uint32_t dsub, bool active_now, bool idle_expired,
    bool boost_active, bool woke_from_idle, uint32_t *down_ticks, uint32_t *high_ticks)
{
	uint32_t target = cur;
	uint32_t eff_busy = MAX(raw_busy, ewma_busy);

	if (!active_now && dsub == 0 && !boost_active && idle_expired) {
		target = min_idx;
		*down_ticks = 0;
		*high_ticks = 0;
	} else if (woke_from_idle && (active_now || dsub != 0)) {
		uint32_t wake_target = MIN(cap, MAX(min_idx, wake_idx));

		target = MAX(cur, wake_target);
		*down_ticks = 0;
		*high_ticks = 0;
	} else if (raw_busy >= 85u) {
		if (++(*high_ticks) >= 2u) {
			target = cap;
		} else {
			target = MIN(cap, cur + 4u);
		}
		*down_ticks = 0;
	} else if (eff_busy >= 70u) {
		target = MIN(cap, cur + 2u);
		*down_ticks = 0;
		*high_ticks = 0;
	} else if (eff_busy >= 50u) {
		target = MIN(cap, cur + 1u);
		*down_ticks = 0;
		*high_ticks = 0;
	} else if (ewma_busy >= 25u) {
		*down_ticks = 0;
		*high_ticks = 0;
	} else {
		*high_ticks = 0;
		if (!boost_active) {
			if (++(*down_ticks) >= GPU_GOV_DOWN_HYST) {
				uint32_t step_down = ewma_busy < 10u ? 2u : 1u;

				target = cur > min_idx + step_down ? cur - step_down : min_idx;
				*down_ticks = 0;
			}
		} else {
			*down_ticks = 0;
		}
	}
	if (boost_active) {
		uint32_t boost_target = MIN(cap, MAX(min_idx, boost_idx));

		if (target < boost_target) {
			target = boost_target;
		}
		*down_ticks = 0;
	}
	if (target > cap) {
		target = cap;
	}
	if (target < min_idx) {
		target = min_idx;
	}
	return target;
}

static void
gpu_gov_thread(void *arg __unused, wait_result_t wr __unused)
{
	const uint32_t min_idx = gpu_profile->default_speed;
	const uint32_t max_idx = MAX(min_idx, gpu_gov_max_idx);
	const uint32_t wake_idx = gpu_gov_idx_for_khz(gpu_profile, GPU_GOV_WAKE_KHZ, GPU_GOV_WAKE_IDX);
	const uint32_t boost_idx = gpu_gov_idx_for_khz(gpu_profile, GPU_GOV_BOOST_KHZ, GPU_GOV_BOOST_IDX);
	uint64_t prev_ticks = os_atomic_load(&gpu_total_ticks, relaxed);
	uint64_t prev_sample_us = 0, gpu_active_since_us = 0, init_ns = 0;
	uint32_t prev_seq = os_atomic_load(&gpu_submit_seq, acquire);
	uint32_t down_ticks = 0, high_ticks = 0, ewma_busy = 0, failures = 0;
	bool idle_sleep = false;
	uint32_t idle_kick = 0, idle_seq = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &init_ns);
	prev_sample_us = init_ns / 1000ull;

	while (os_atomic_load(&gpu_gov_stop, acquire) == 0 && gpu_kept && !gpu_gx_lost) {
		bool woke_from_idle = false;

		if (idle_sleep) {
			woke_from_idle = true;
			assert_wait(&gpu_gov_wake, THREAD_UNINT);
			os_atomic_store(&gpu_gov_sleeping, 1u, seq_cst);
			if (os_atomic_load(&gpu_gov_stop, seq_cst) != 0 || !gpu_kept || gpu_gx_lost ||
			    os_atomic_load(&gpu_gov_kick, seq_cst) != idle_kick ||
			    os_atomic_load(&gpu_submit_seq, seq_cst) != idle_seq) {
				os_atomic_store(&gpu_gov_sleeping, 0u, seq_cst);
				clear_wait(current_thread(), THREAD_AWAKENED);
				idle_sleep = false;
			} else {
				thread_block(THREAD_CONTINUE_NULL);
				os_atomic_store(&gpu_gov_sleeping, 0u, seq_cst);
				idle_sleep = false;
			}
		} else {
			assert_wait_timeout(&gpu_gov_wake, THREAD_UNINT, GPU_GOV_MS, NSEC_PER_MSEC);
			if (os_atomic_load(&gpu_gov_stop, acquire) != 0 || !gpu_kept || gpu_gx_lost) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				break;
			}
			thread_block(THREAD_CONTINUE_NULL);
		}
		if (os_atomic_load(&gpu_gov_stop, acquire) != 0 || !gpu_kept || gpu_gx_lost) {
			break;
		}
		uint32_t sample_kick = os_atomic_load(&gpu_gov_kick, acquire);
		uint64_t ticks = os_atomic_load(&gpu_total_ticks, relaxed);
		uint32_t seq = os_atomic_load(&gpu_submit_seq, acquire);
		uint64_t last_sub = os_atomic_load(&gpu_last_submit_at, acquire);
		uint64_t boost_at = os_atomic_load(&gpu_boost_at, acquire);
		uint32_t fence = os_atomic_load(&gpu_committed_fence, acquire);
		uint64_t now = mach_absolute_time(), now_ns = 0;
		uint64_t dticks = ticks - prev_ticks;
		uint32_t dsub = seq - prev_seq;
		bool active_now = fence != 0 && !hakios_gpu_done(fence);
		bool boost_active = false;
		uint64_t idle_ns = 0, now_us, dt_us, done_us, inflight_us = 0, busy_us;
		uint32_t raw_busy_pct, cur = gen8_active_perf_idx, cap, target;
		uint32_t th_of = 0, th_s = hakios_thermal_step(&th_of);
		uint32_t th_g = hakios_thermal_guard();

		absolutetime_to_nanoseconds(now, &now_ns);
		now_us = now_ns / 1000ull;
		dt_us = now_us > prev_sample_us ? now_us - prev_sample_us : GPU_GOV_MS * 1000ull;
		if (dt_us < 1000ull) {
			dt_us = 1000ull;
		} else if (dt_us > 100000ull) {
			dt_us = 100000ull;
		}
		done_us = dticks * 10ull / 192ull;
		if (active_now) {
			if (gpu_active_since_us == 0) {
				uint64_t sub_us = prev_sample_us;

				if (last_sub != 0) {
					uint64_t sub_ns = 0;

					absolutetime_to_nanoseconds(last_sub, &sub_ns);
					sub_us = sub_ns / 1000ull;
					if (sub_us < prev_sample_us) {
						sub_us = prev_sample_us;
					} else if (sub_us > now_us) {
						sub_us = now_us;
					}
				}
				gpu_active_since_us = sub_us;
			}
			uint64_t inflight_start = MAX(prev_sample_us, gpu_active_since_us);

			if (now_us > inflight_start) {
				inflight_us = now_us - inflight_start;
			}
		} else {
			gpu_active_since_us = 0;
		}
		busy_us = MIN(dt_us, done_us + inflight_us);
		raw_busy_pct = (uint32_t)MIN(100ull, (busy_us * 100ull) / dt_us);
		if (woke_from_idle) {
			ewma_busy = raw_busy_pct;
			down_ticks = 0;
			high_ticks = 0;
		} else {
			ewma_busy = (ewma_busy * 5u + raw_busy_pct * 3u + 4u) / 8u;
		}
		prev_sample_us = now_us;
		prev_ticks = ticks;
		prev_seq = seq;
		if (boost_at != 0) {
			if (now >= boost_at) {
				uint64_t boost_ns = 0;

				absolutetime_to_nanoseconds(now - boost_at, &boost_ns);
				boost_active = boost_ns < (uint64_t)GPU_GOV_BOOST_MS * NSEC_PER_MSEC;
			} else {
				boost_active = true;
			}
		}
		if (!active_now && last_sub != 0 && now > last_sub) {
			absolutetime_to_nanoseconds(now - last_sub, &idle_ns);
		}
		bool idle_expired = last_sub == 0 || idle_ns >= (uint64_t)GPU_GOV_IDLE_MS * NSEC_PER_MSEC;

		cap = gpu_gov_compute_cap(min_idx, max_idx, th_s, th_of, th_g);
		target = gpu_gov_compute_target(min_idx, cap, cur, wake_idx, boost_idx, raw_busy_pct, ewma_busy,
		    dsub, active_now, idle_expired, boost_active, woke_from_idle, &down_ticks, &high_ticks);
		if (target != cur) {
			if (!gen8_set_perf_level(target)) {
				if (++failures >= 3u) {
					printf("adreno: gpu_gov: HFI vote failed %u times; stopping GPU DVFS at %u MHz\n",
					    failures, core_khz / 1000);
					break;
				}
			} else {
				failures = 0;
			}
		}
		if (!active_now && dsub == 0 && !boost_active && idle_expired &&
		    gen8_active_perf_idx == min_idx) {
			idle_sleep = true;
			idle_kick = sample_kick;
			idle_seq = seq;
			gpu_active_since_us = 0;
			ewma_busy = 0;
		}
	}
	os_atomic_store(&gpu_gov_sleeping, 0u, seq_cst);
	os_atomic_store(&gpu_gov_running, 0, release);
}

static void
gpu_gov_start(void)
{
	thread_t thread;

	if (!is_gen8() || gpu_gov == 0 || gpu_profile == NULL || gpu_gov_max_idx <= gpu_profile->default_speed) {
		return;
	}
	os_atomic_store(&gpu_gov_stop, 0, release);
	os_atomic_store(&gpu_gov_sleeping, 0, release);
	os_atomic_store(&gpu_gov_running, 1, release);
	if (kernel_thread_start(gpu_gov_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
		printf("adreno: gpu_gov: Gen8 DVFS active (%u..%u MHz, idx %u..%u)\n",
		    gpu_profile->speeds[gpu_profile->default_speed].khz / 1000,
		    gpu_profile->speeds[gpu_gov_max_idx].khz / 1000,
		    gpu_profile->default_speed, gpu_gov_max_idx);
	} else {
		os_atomic_store(&gpu_gov_running, 0, release);
	}
}

static bool
gpu_gov_quiesce(void)
{
	lck_mtx_lock(&adreno_hfi_lock);
	os_atomic_store(&gpu_gov_stop, 1, seq_cst);
	lck_mtx_unlock(&adreno_hfi_lock);
	if (os_atomic_load(&gpu_gov_running, acquire) == 0) {
		return true;
	}
	thread_wakeup(&gpu_gov_wake);
	for (unsigned i = 0; i < 500 && os_atomic_load(&gpu_gov_running, acquire) != 0; i++) {
		if (i > 0 && (i % 50u) == 0) {
			thread_wakeup(&gpu_gov_wake);
		}
		sleep_ms(1);
	}
	return os_atomic_load(&gpu_gov_running, acquire) == 0;
}

/* where the command processor is in its two levels of command buffers (the GPU's addresses; 0: in none) */
void
hakios_gpu_ib(uint64_t ib[2])
{
	if (!gpu_kept || !gx_on("where the command processor is")) {
		ib[0] = ib[1] = 0;
		return;
	}
	if (is_gen8()) {
		if (!g8_gx_keepalive_acquire()) {
			ib[0] = ib[1] = 0;
			return;
		}
		/* G8_CP_IB1/IB2_* are per-pipe aperture registers; reading under PIPE_NONE returns 0xdeafbead. */
		g8_aperture(0, 1);
		ib[0] = rd(gpu.base + GPU_WORD(G8_CP_IB1_REM_SIZE)) != 0 ?
		    (uint64_t)rd(gpu.base + GPU_WORD(G8_CP_IB1_BASE) + 4) << 32 | rd(gpu.base + GPU_WORD(G8_CP_IB1_BASE)) : 0;
		ib[1] = rd(gpu.base + GPU_WORD(G8_CP_IB2_REM_SIZE)) != 0 ?
		    (uint64_t)rd(gpu.base + GPU_WORD(G8_CP_IB2_BASE) + 4) << 32 | rd(gpu.base + GPU_WORD(G8_CP_IB2_BASE)) : 0;
		g8_aperture_default();
		g8_gx_keepalive_release();
		return;
	}
	ib[0] = rd(gpu.base + CP_IB1_REM_SIZE) != 0 ? (uint64_t)rd(gpu.base + CP_IB1_BASE + 4) << 32 | rd(gpu.base + CP_IB1_BASE) : 0;
	ib[1] = rd(gpu.base + CP_IB2_REM_SIZE) != 0 ? (uint64_t)rd(gpu.base + CP_IB2_BASE + 4) << 32 | rd(gpu.base + CP_IB2_BASE) : 0;
}

/* A submission does not come back: what the 3D core and its SMMU context say. */
void
hakios_gpu_report(const char *why)
{
	uint32_t context = smmu_context(&core_space);

	if (!gpu_kept) {
		printf("adreno: gpu: %s: the GPU has been given back: nothing of it is read\n", why);
		return;
	}
	if (!gx_on(why)) {
		return;
	}
	if (is_gen8()) {
		uint32_t done_br = core_scratch.memory != 0 ? g8_scratch_word(GPU_FENCE_AT) : 0;
		uint32_t done_bv = core_scratch.memory != 0 ? g8_scratch_word(G8_BV_FENCE_AT) : 0;
		uint32_t cp_int_global;
		uint32_t br_fault, br_int, br_protect, br_sqe, br_ib1_rem, br_ib2_rem;
		uint32_t bv_fault, bv_int, bv_protect, bv_sqe, bv_ib1_rem, bv_ib2_rem;
		uint64_t br_ib1, br_ib2, bv_ib1, bv_ib2;

		if (!g8_gx_keepalive_acquire()) {
			printf("adreno: gpu: %s (Gen8): GX fenced/IFPC (fence_ctrl %#x, pwr_state %#x, pwr_clk %#x); "
			    "submission %u, done BR %u BV %u, shadow rptr %u wptr %u\n", why,
			    g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W), g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE),
			    g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W), gpu_fence, done_br, done_bv,
			    core_scratch.memory != 0 ? g8_scratch_word(G8_RPTR_AT(0)) : 0u, ring_at);
			step = 0;
			if (space_faulted(&core_space)) {
				wr(smmu.base + context + SMMU_CB_FSR, SMMU_FSR_ALL);
			}
			return;
		}
		cp_int_global = rd(gpu.base + GPU_WORD(G8_CP_INTERRUPT_STATUS_GLOBAL));

		g8_aperture(0, 1);
		br_fault = rd(gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE));
		br_int = rd(gpu.base + GPU_WORD(G8_CP_INTERRUPT_STATUS_PIPE));
		br_protect = rd(gpu.base + GPU_WORD(G8_CP_PROTECT_STATUS_PIPE));
		br_sqe = rd(gpu.base + GPU_WORD(G8_CP_SQE_STATUS_PIPE));
		br_ib1 = (uint64_t)rd(gpu.base + GPU_WORD(G8_CP_IB1_BASE) + 4) << 32 | rd(gpu.base + GPU_WORD(G8_CP_IB1_BASE));
		br_ib1_rem = rd(gpu.base + GPU_WORD(G8_CP_IB1_REM_SIZE));
		br_ib2 = (uint64_t)rd(gpu.base + GPU_WORD(G8_CP_IB2_BASE) + 4) << 32 | rd(gpu.base + GPU_WORD(G8_CP_IB2_BASE));
		br_ib2_rem = rd(gpu.base + GPU_WORD(G8_CP_IB2_REM_SIZE));

		g8_aperture(0, 2);
		bv_fault = rd(gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE));
		bv_int = rd(gpu.base + GPU_WORD(G8_CP_INTERRUPT_STATUS_PIPE));
		bv_protect = rd(gpu.base + GPU_WORD(G8_CP_PROTECT_STATUS_PIPE));
		bv_sqe = rd(gpu.base + GPU_WORD(G8_CP_SQE_STATUS_PIPE));
		bv_ib1 = (uint64_t)rd(gpu.base + GPU_WORD(G8_CP_IB1_BASE) + 4) << 32 | rd(gpu.base + GPU_WORD(G8_CP_IB1_BASE));
		bv_ib1_rem = rd(gpu.base + GPU_WORD(G8_CP_IB1_REM_SIZE));
		bv_ib2 = (uint64_t)rd(gpu.base + GPU_WORD(G8_CP_IB2_BASE) + 4) << 32 | rd(gpu.base + GPU_WORD(G8_CP_IB2_BASE));
		bv_ib2_rem = rd(gpu.base + GPU_WORD(G8_CP_IB2_REM_SIZE));
		g8_aperture_default();

		printf("adreno: gpu: %s (Gen8): submission %u, done BR %u BV %u; ring rptr %u bv_rptr %u wptr %u; "
		    "status %#x, rbbm_int %#x, cp_int_global %#x\n", why, gpu_fence, done_br, done_bv,
		    rd(gpu.base + GPU_WORD(G8_CP_RB_RPTR)), rd(gpu.base + GPU_WORD(G8_CP_RB_RPTR_BV)), ring_at,
		    rd(gpu.base + GPU_WORD(G8_RBBM_STATUS)), rd(gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS)), cp_int_global);
		g8_gx_keepalive_release();
		printf("adreno: gpu:   BR: fault %#x int %#x protect %#x sqe %#x; IB1 %#llx (%u rem), IB2 %#llx (%u rem)\n",
		    br_fault, br_int, br_protect, br_sqe, br_ib1, br_ib1_rem, br_ib2, br_ib2_rem);
		printf("adreno: gpu:   BV: fault %#x int %#x protect %#x sqe %#x; IB1 %#llx (%u rem), IB2 %#llx (%u rem)\n",
		    bv_fault, bv_int, bv_protect, bv_sqe, bv_ib1, bv_ib1_rem, bv_ib2, bv_ib2_rem);
		step = 0;
		if (space_faulted(&core_space)) {
			wr(smmu.base + context + SMMU_CB_FSR, SMMU_FSR_ALL);
		}
		return;
	}

	printf("adreno: gpu: %s: submission %u is the last, the core has done %u; ring: read up to %u, written up to %u; status "
	    "%#x, interrupts %#x; command processor: fault %#x, interrupts %#x, protection %#x\n", why, gpu_fence,
	    *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT), rd(gpu.base + CP_RB_RPTR), ring_at,
	    rd(gpu.base + RBBM_STATUS), rd(gpu.base + RBBM_INT_0_STATUS), rd(gpu.base + CP_HW_FAULT),
	    rd(gpu.base + CP_INTERRUPT_STATUS), rd(gpu.base + CP_PROTECT_STATUS));
	printf("adreno: gpu:   in the first command buffer at %#llx, %u words to go; in the second at %#llx, %u to go\n",
	    (uint64_t)rd(gpu.base + CP_IB1_BASE + 4) << 32 | rd(gpu.base + CP_IB1_BASE), rd(gpu.base + CP_IB1_REM_SIZE),
	    (uint64_t)rd(gpu.base + CP_IB2_BASE + 4) << 32 | rd(gpu.base + CP_IB2_BASE), rd(gpu.base + CP_IB2_REM_SIZE));
	step = 0;
	if (space_faulted(&core_space)) {
		wr(smmu.base + context + SMMU_CB_FSR, SMMU_FSR_ALL);    /* so that the next one shows */
	}
}

/*
 * boot-arg gpu_recover=1: the 3D core is put back where step 20 and step 21 left it, and
 * everything it had been given is given up, so that the next submission is its own again.
 * Returns whether that worked; without the boot-arg, false at once and nothing is touched.
 *
 * Why it is worth doing: one submission the core never finishes otherwise costs the rest of the
 * run. gpuWait() (iokit/Kernel/BoardGPU.cpp) stops waiting for good after the first such
 * submission, and from then on every wait says at once that the GPU is not done -- so every
 * later submission "succeeds" and writes nothing, which reads like a measurement and is not
 * one. With this, a core that hangs costs one submission.
 *
 * What is done, and who says so (Linux, drivers/gpu/drm/msm/adreno/a6xx_gpu.c unless said
 * otherwise):
 *
 *   - the command processor is halted first, so that nothing more of the ring is fetched while
 *     the rest of this happens (a6xx_recover: "Halt SQE first", cp_sqe_cntl = 3; step 20 starts
 *     it with 1, and bit 0 is what runs it);
 *   - the GMU is told to keep the core powered whatever it makes of what follows (Linux sets
 *     the same word when its hang interrupt is about to look at a core that has stopped:
 *     a6xx_fault_detect_irq. Nothing has set it here, there being no interrupt of ours);
 *   - what the core has under way on the bus is let finish and nothing new is taken
 *     (a6xx_bus_clear_pending_transactions with gx_off, which a6xx_recover calls before it
 *     pulls the reset line: core_bus_halt(true) here, which also halts the core's own side);
 *   - the reset line of the core's own half (GX) is pulled and let go (a6xx_gpu_sw_reset, whose
 *     timings and read in between these are: the line is held for 100 us). Everything that was
 *     wedged is in that half -- the shader cores, the depth and colour pipeline, the caches,
 *     the command processor. The CX half is not reset, so the SMMU keeps its tables and the
 *     core's memory stays where it was mapped; nothing of ours has to be made again;
 *   - the ring is put back to where the core says it reads from, with nothing to read;
 *   - and the core is started again exactly as the steps start it: step 20's registers, its
 *     command processor, "initialize"; then step 21, out of secure mode and a word written to
 *     memory on command, which is that step's own proof that the core does as it is told. The
 *     zap shader stays where TrustZone put it -- Linux does not load it again either
 *     (a6xx_zap_shader_init keeps a flag) and asks the core to leave secure mode after every
 *     reset just the same.
 *
 * Not Linux's, and the reason this is behind a boot-arg: Linux never lets go of that reset line
 * on a part whose GMU runs firmware of its own. a6xx_recover() does the reset only for the a6xx
 * parts whose "GMU" is a wrapper with no firmware; on a part like this one it takes the whole
 * CX half's power away instead and starts from nothing, because its GMU is set up afresh every
 * time the GPU is woken. The one place Linux resets GX on a part with a real GMU is
 * a6xx_gmu_force_off() (a6xx_gmu.c), and there it pulls the line and leaves it pulled -- the CX
 * half is about to lose power anyway. Here the GMU is set up once, by steps 15 to 17, and never
 * spoken to again, so there is nothing of its state that a submission depends on; but whether a
 * GMU that was told none of this goes on believing it owns a core that has just been reset is a
 * question the phone answers, not the sources. So: with the boot-arg left out, none of this
 * runs and a wedge costs the run, exactly as before.
 *
 * Steps 20 and 21 are called as they are rather than copied, so that there is one list of the
 * core's registers and not two. That costs their two cx_ready() calls, which measure the
 * register bus's clock (some 28 ms each) and leave `quiet` false, so the recovery says every
 * register it writes. Once per hang, that is evidence rather than noise.
 */
bool
hakios_gpu_recover(void)
{
	uint32_t fence_status;

	if (!gpu_kept || !gpu_recover || gpu_gx_lost) {
		return false;
	}
	if (is_gen8()) {
		printf("adreno: gpu: Gen8 online SW reset recovery is not supported; leaving GPU halted\n");
		return false;
	}
	if (gpu_recoveries >= GPU_RECOVERIES) {
		printf("adreno: gpu: the 3D core has been recovered %u times in this run already: no more\n", gpu_recoveries);
		return false;
	}
	gpu_recoveries++;
	step = 0;                               /* (the steps are over: no line of theirs waits for the loader any more) */
	newest_step = ~0u;

	wr(gpu.base + CP_SQE_CNTL, 3);
	wr(gmu.base + GMU_PWR_COL_KEEPALIVE, 1);
	if (!core_bus_halt(true)) {
		/* (a reset pulled while the bus still has the core's transactions under way leaves the SMMU waiting for good) */
		printf("adreno: gpu: the core's bus did not say it had halted: not reset, the GPU is not waited for again\n");
		wr(gmu.base + GMU_PWR_COL_KEEPALIVE, 0);        /* (so that the slumber at the end is not refused for it) */
		return false;
	}
	wr(gpu.base + RBBM_SW_RESET_CMD, 1);
	rd(gpu.base + RBBM_SW_RESET_CMD);       /* (Linux reads it back and waits, to be sure of the order) */
	sleep_us(101);
	wr(gpu.base + RBBM_SW_RESET_CMD, 0);
	rd(gpu.base + RBBM_SW_RESET_CMD);
	sleep_us(1);
	/*
	 * Whatever the GMU dropped of writes of ours while the core was wedged is forgotten, and its
	 * fence is put back where it lets them through -- Linux does both before it resets a core
	 * (a6xx_gmu_force_off, a6xx_gmu.c; nothing here has ever written the fence's control word, so
	 * zero is what it already holds). A fence gone to dropping writes would swallow every
	 * register step 20 writes below, silently, and the failure would then read as a core that
	 * does not start rather than as writes that never arrived. Hence also the status word in the
	 * line below: its bits are exactly those writes.
	 */
	fence_status = rd(gmu.base + GMU_AHB_FENCE_STATUS);
	wr(gmu.base + GMU_AHB_FENCE_STATUS_CLR, 7);
	wr(gmu.base + GMU_AO_AHB_FENCE_CTRL, 0);
	/*
	 * Where the ring stands is the core's word for it: a position left over from before would
	 * have it fetch words it has run already, or words of a submission that is being given up.
	 * The two positions are made equal, whatever it says, so there is nothing to fetch until
	 * something is submitted; step 20 then writes the ring's address and size again itself.
	 */
	ring_at = ring_sent = rd(gpu.base + CP_RB_RPTR) % RING_WORDS;
	wr(gpu.base + CP_RB_WPTR, ring_at);
	wr(gpu.base + RBBM_INT_CLEAR_CMD, rd(gpu.base + RBBM_INT_0_STATUS));    /* so that what is reported next is this core's */
	printf("adreno: gpu: the 3D core's half has been reset: status %#x, interrupts %#x, ring at %u; the GMU sees it busy: "
	    "%#x, and powered: %#x (bits 6 and 7 clear); it had dropped writes of ours: %#x\n", rd(gpu.base + RBBM_STATUS),
	    rd(gpu.base + RBBM_INT_0_STATUS), ring_at, rd(gmu.base + GMU_AO_GPU_CX_BUSY_STATUS),
	    rd(gmu.base + GMU_SPTPRAC_PWR_CLK_STATUS), fence_status);

	if (!step_core_start() || !step_core_commands()) {
		printf("adreno: gpu: THE 3D CORE DOES NOT TAKE COMMANDS AGAIN after the reset: it is given up for this run, as it "
		    "would have been without gpu_recover=1\n");
		wr(gmu.base + GMU_PWR_COL_KEEPALIVE, 0);
		quiet = true;
		return false;
	}
	wr(gmu.base + GMU_PWR_COL_KEEPALIVE, 0);
	quiet = true;                           /* (cx_ready() measures a clock, and measure_quietly() ends by clearing this) */

	/*
	 * And everything the core had been given is given up: the word by which it says how far it
	 * has got is set to the last submission's number, so that every wait outstanding ends. The
	 * submission that hung, and whatever was behind it in the ring, did not run and now never
	 * will; calling them done is what Linux does with the ring's fence when it recovers
	 * (msm_gpu.c, recover_worker: "advance the fence by one more to clear the faulting
	 * submit"), and it is the only answer that lets the waiters go. Their times go with them:
	 * a submission that did not run is not counted among those the core worked on.
	 */
	bzero((void *)core_scratch.memory, 4096);
	*(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT) = gpu_fence;
	to_memory(core_scratch.memory, 4096);
	gpu_timed = gpu_fence;
	printf("adreno: gpu: THE 3D CORE IS RECOVERED (%u time%s in this run); submissions up to %u are given up as done\n",
	    gpu_recoveries, gpu_recoveries == 1 ? "" : "s", gpu_fence);
	return true;
}

/* ---- all of it together ---------------------------------------------------------------------------- */

static bool(*const steps[])(void) = {
	step_outside, step_fuses, step_gpucc, step_cx_power, step_clocks, step_first_words, step_rscc, step_smmu,
	step_smmu_context, step_gmu_memory, step_trustzone, step_zap_signature, step_gmu_space, step_gmu_firmware,
	step_gmu_start, step_gmu_queues, step_core_power, step_core_space, step_zap_load, step_core_start, step_core_commands,
	step_frame,
};
#define STEPS                   ((uint32_t)(sizeof(steps) / sizeof(steps[0])))

/* ---- beside the steps: how warm the GPU is ------------------------------------------------------------------ */

/*
 * The SoC's temperature sensors report by themselves, in a block that is always on (dt: tsens1,
 * whose readings are at 0xc265000; Linux's tsens-v2.c): a status word a sensor, the last reading
 * in its low 12 bits, signed, in tenths of a degree, and bit 21 when there is one. Sensors 1 and
 * 2 sit at the GPU (dt: gpuss-0, gpuss-1). Read, never written: once a minute while the GPU is
 * kept, for the line beside the kernel's line about memory (osfmk/arm64/loader_return.c). A
 * sensor caught between two readings has none for a moment and is asked again; one that still
 * has none is put down as -273.0.
 */
static struct block tsens = { "tsens1", 0, 0x200 };                     /* soc: adreno { } tsens; 0: none to read */
#define TSENS_STATUS(sensor)    (0xa0 + 4 * (sensor))
#define TSENS_VALID             (1u << 21)

void
hakios_adreno_minute(void)
{
	int32_t tenths[2];

	if (!gpu_kept || tsens.phys == 0) {
		return;
	}
	need(&tsens);
	for (unsigned i = 0; i < 2; i++) {
		tenths[i] = -2730;
		for (unsigned again = 0; again < 16 && tenths[i] == -2730; again++) {
			uint32_t status = rd(tsens.base + TSENS_STATUS(1 + i));

			if (status & TSENS_VALID) {
				tenths[i] = (int32_t)(status << 20) >> 20;
			}
		}
	}
	if (is_gen8() && gpu_ifpc != 0 && gmu.base != 0) {
		uint32_t fence_ctrl = g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W);
		uint32_t pwr_state = g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE);
		uint32_t lo = g8_gmu_rd(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_L);
		uint32_t hi = g8_gmu_rd(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_H);
		uint64_t ifpc_ms = (((uint64_t)hi << 32) | lo) / 19200ull;

		printf("adreno: the GPU's sensors read %d.%d and %d.%d degrees; its clock is set to %u MHz; GX: %s (IFPC %llu ms)\n",
		    tenths[0] / 10, tenths[0] % 10 < 0 ? -(tenths[0] % 10) : tenths[0] % 10,
		    tenths[1] / 10, tenths[1] % 10 < 0 ? -(tenths[1] % 10) : tenths[1] % 10,
		    core_khz / 1000,
		    (fence_ctrl != 0 || (pwr_state & G8_GMU_PWR_STATE_MASK) != G8_GMU_PWR_STATE_ACTIVE) ? "IFPC" : "active",
		    ifpc_ms);
		return;
	}
	printf("adreno: the GPU's sensors read %d.%d and %d.%d degrees; its clock is set to %u MHz\n", tenths[0] / 10,
	    tenths[0] % 10 < 0 ? -(tenths[0] % 10) : tenths[0] % 10, tenths[1] / 10,
	    tenths[1] % 10 < 0 ? -(tenths[1] % 10) : tenths[1] % 10, core_khz / 1000);
}

/* ---- beside the steps: what the firmware left the display doing (boot-arg display_probe=1) ---------------- */

/*
 * The panel is a DSI video panel (dt: qcom,mdss_dsi_m20_36_02_0a_dsc_vid: 1080 x 2400 at 120
 * frames a second, 2432 lines with the porches; or at 60 with a longer vertical front porch):
 * the display controller sends it the framebuffer over and over at the rate of its timing
 * registers, which nobody has touched since the firmware. This reads them. Each read is behind
 * a check that what it reads has its clock: the bus clock of the display's clock controller (by
 * GCC, which answers always; the firmware leaves it off, Linux keeps it on always, and so it is
 * turned on here: one write), in that controller the display block's power switch and the bus
 * clock of its registers (the firmware set the panel going and took that clock away again; it
 * is turned on here: the other write, and the last), then the timing of the interface the panel
 * hangs on (Linux's dpu_hw_intf.c has the registers' meaning) and its two counters, read twice a
 * known time apart: how many frames a second the panel is really sent. Neither clock is turned
 * off again. Every access is announced and waited for (adreno_pause), as in the newest step.
 *
 * Seen: 476 clocks a line (360 of them picture: the panel takes it compressed three to one),
 * 2432 lines a frame of which 2400 are shown, and 119.93 frames a second: the panel runs in
 * its 120 Hz mode, whatever is put into the framebuffer 60 times a second. The two counters
 * count although the register that enables them reads 0; the line counter goes from 0 to 2431,
 * 429 lines in 1.47 ms. (The first clock is found off again by the next kernel.)
 */
static struct block dispcc = { "dispcc", 0, 0x20000 };                  /* soc: clocks { } dispcc */
static struct block disp_intf;                                          /* the interface the panel hangs on */
#define GCC_DISP_AHB_CBCR       (hakios_board()->clocks.gcc_disp_ahb_cbcr)      /* gcc_disp_ahb_clk */
/*
 * Where the clocks and the panel's interface are differs between SoCs (on shima the DSI interfaces are
 * intf1 and intf2 at 0x6b800 and 0x6c000 in the display block; yupik has its one elsewhere), so it is
 * the board's data: its soc.dtsi, clocks { } and display { } intf1.
 */
struct display_layout {
	uint32_t core_gdscr, pclk0_cbcr, mdp_cbcr, ahb_cbcr;
	uint32_t intf_page, intf_at;                    /* the interface's page, and its registers within it */
};
/* the board's (board/board.h: clocks { } and display { } of its SoC's file), once display_layout_known() has said yes */
static struct display_layout display_of_board;
static const struct display_layout *display = &display_of_board;

static bool
display_layout_known(void)
{
	const struct hakios_board *board = hakios_board();

	if (board == NULL || board->display.intf == 0 || board->clocks.dispcc == 0) {
		return false;
	}
	gcc.phys = board->clocks.gcc;
	dispcc.phys = board->clocks.dispcc;
	display_of_board = (struct display_layout){
		.core_gdscr = board->clocks.dispcc_mdss_gdscr, .pclk0_cbcr = board->clocks.dispcc_mdss_pclk0_cbcr,
		.mdp_cbcr = board->clocks.dispcc_mdss_mdp_cbcr, .ahb_cbcr = board->clocks.dispcc_mdss_ahb_cbcr,
		.intf_page = board->display.intf & ~0xfffu, .intf_at = board->display.intf & 0xfffu,
	};
	return true;
}
#define DISPCC_MDSS_CORE_GDSCR  (display->core_gdscr)
#define DISPCC_MDSS_PCLK0_CBCR  (display->pclk0_cbcr)
#define DISPCC_MDSS_MDP_CBCR    (display->mdp_cbcr)
#define DISPCC_MDSS_AHB_CBCR    (display->ahb_cbcr)
#define INTF_TIMING_ENGINE_EN   (display->intf_at + 0x000)
#define INTF_HSYNC_CTL          (display->intf_at + 0x008)      /* clocks a line << 16 | of which the pulse */
#define INTF_VSYNC_PERIOD       (display->intf_at + 0x00c)      /* clocks a frame */
#define INTF_DISPLAY_V_START    (display->intf_at + 0x01c)      /* clocks before the first line shown, and */
#define INTF_DISPLAY_V_END      (display->intf_at + 0x024)      /* ... up to the last */
#define INTF_DISPLAY_HCTL       (display->intf_at + 0x03c)
#define INTF_FRAME_LINE_COUNT_EN (display->intf_at + 0x0a8)
#define INTF_FRAME_COUNT        (display->intf_at + 0x0ac)
#define INTF_LINE_COUNT         (display->intf_at + 0x0b0)

static void
display_probe(void)
{
	uint32_t saved_fine = fine, line, frame, shown, counting, frames[2], lines[2], bus;
	uint64_t times[2];
	struct block probe_intf = { "intf1", display->intf_page, 0x1000 };

	step = newest_step = 0;
	fine = 1;
	announce("the display: has its clock controller its bus clock (gcc 0x127004; GCC answers always)");
	if (get(&gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR) & CBCR_OFF) {
		announce("turn the bus clock of the display's clock controller on (gcc 0x127004 bit 0: THE ONE WRITE)");
		put(&gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR, rd(gcc.base + GCC_DISP_AHB_CBCR) | CBCR_ENABLE);
		sleep_ms(10);
	}
	/*
	 * Turned on, the register still says the clock is off (seen: 0x8000000b). Its bit 1 is
	 * set as the firmware left it: the clock is gated by the hardware itself while nobody
	 * talks to the block, and that is what "off" then means. Linux turns the clock on the same
	 * way, never looks at this bit and reads the clock controller next; so does this, if the
	 * clock is at least asked for.
	 */
	if (!(get(&gcc, "disp_ahb_cbcr", GCC_DISP_AHB_CBCR) & CBCR_ENABLE)) {
		printf("adreno: 0: the display's clock controller has no bus clock, and does not get one: nothing more is read\n");
		goto out;
	}
	announce("the display block's power switch and clocks, in its clock controller (NOT READ BEFORE)");
	get(&dispcc, "mdss_mdp_cbcr", DISPCC_MDSS_MDP_CBCR);
	get(&dispcc, "mdss_pclk0_cbcr", DISPCC_MDSS_PCLK0_CBCR);
	if (!(get(&dispcc, "mdss_core_gdscr", DISPCC_MDSS_CORE_GDSCR) & GDSC_POWER_ON)) {
		printf("adreno: 0: the display block is without power: nothing more is read\n");
		goto out;
	}
	bus = get(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR);
	if (bus & CBCR_OFF) {
		/* (seen: the power switch on, the display's own clock and the pixel clock running, this one off: 0x80000000) */
		announce("turn the bus clock of the display block's registers on (dispcc mdss_ahb_cbcr bit 0: THE ONE WRITE THERE)");
		put(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR, bus | CBCR_ENABLE);
		sleep_ms(10);
		bus = get(&dispcc, "mdss_ahb_cbcr", DISPCC_MDSS_AHB_CBCR);
	}
	if (bus & CBCR_OFF) {
		/* (Linux waits for this bit to go, and gives up if it does not: there is no clock to read the block with) */
		printf("adreno: 0: the bus clock of the display block's registers does not run (%#x): nothing more is read\n", bus);
		goto out;
	}
	announce("the timing of the interface the panel hangs on (NOT READ BEFORE)");
	get(&probe_intf, "timing_engine_en", INTF_TIMING_ENGINE_EN);
	line = get(&probe_intf, "hsync_ctl", INTF_HSYNC_CTL) >> 16;
	frame = get(&probe_intf, "vsync_period", INTF_VSYNC_PERIOD);
	shown = get(&probe_intf, "display_v_end", INTF_DISPLAY_V_END) - get(&probe_intf, "display_v_start", INTF_DISPLAY_V_START);
	get(&probe_intf, "display_hctl", INTF_DISPLAY_HCTL);
	counting = get(&probe_intf, "frame_line_count_en", INTF_FRAME_LINE_COUNT_EN);
	frames[0] = get(&probe_intf, "frame_count", INTF_FRAME_COUNT);
	lines[0] = get(&probe_intf, "line_count", INTF_LINE_COUNT);
	/* the two counters together, twice, a second apart by our own clock */
	quiet = true;
	for (int i = 0, again = 0; i < 2; i++) {
		frames[i] = rd(probe_intf.base + INTF_FRAME_COUNT);
		lines[i] = rd(probe_intf.base + INTF_LINE_COUNT);
		absolutetime_to_nanoseconds(mach_absolute_time(), &times[i]);
		/* (a frame began between the two reads: once more; but not for ever, for a counter that never holds still) */
		if (rd(probe_intf.base + INTF_FRAME_COUNT) != frames[i] && again++ < 16) {
			i--;
			continue;
		}
		if (i == 0) {
			sleep_ms(1000);
		}
	}
	quiet = false;
	if (line != 0) {
		printf("adreno: 0: THE DISPLAY: %u lines a frame, of which %u shown, %u clocks a line (the device tree's timing "
		    "for 120 frames a second has 2432 lines; for 60, about twice that)\n", frame / line, (shown + 1) / line, line);
	}
	printf("adreno: 0: the interface's counters (frame_line_count_en %#x): frame %u line %u, then frame %u line %u %llu us "
	    "later\n", counting, frames[0], lines[0], frames[1], lines[1], (times[1] - times[0]) / 1000);
	if (line != 0 && frame >= line && frames[1] != frames[0] && times[1] > times[0]) {
		/* in thousandths of a frame a second: the frames gone by, and the part of one that the lines say */
		uint64_t per_frame = frame / line;
		uint64_t gone = (uint64_t)(frames[1] - frames[0]) * per_frame + lines[1] - lines[0];
		uint64_t rate = gone * 1000000000ull / per_frame * 1000 / (times[1] - times[0]);

		printf("adreno: 0: THE PANEL IS SENT %llu.%03llu FRAMES A SECOND (%llu lines in that time)\n", rate / 1000, rate % 1000,
		    gone);
	}
	/* where the scan is, read eight times a millisecond and a bit apart: how fast it goes down the panel */
	for (int i = 0; i < 8; i++) {
		uint64_t nanos;

		absolutetime_to_nanoseconds(mach_absolute_time(), &nanos);
		printf("adreno: 0: the scan: at %llu us line %u of frame %u\n", nanos / 1000 % 1000000, rd(probe_intf.base + INTF_LINE_COUNT),
		    rd(probe_intf.base + INTF_FRAME_COUNT));
		sleep_us(1300);
	}
	/*
	 * Who reads the framebuffer: the source pipes' fetch (their address, sizes, format, stride), the control path's
	 * layer and flush registers and the mixers' stages -- for showing a frame by its address (flipping) rather
	 * than by writing it into the one buffer the firmware set going. Reads only (except DPU 7 clk force-on/restore).
	 */
	if ((display->intf_page & 0xff000000u) == 0x0a000000u) {
		/* (a pipe that is not fetching has its clock gated by the hardware, and a read of it hangs the bus -- dma1 in
		 * 202436-run.log, dma0 in 204350-run.log, which had answered once: the gating follows the pipe's idling. So each
		 * pipe's clock is forced on first, as Linux's dpu_hw_top setup_clk_force_ctrl does it -- the device tree's
		 * qcom,sde-sspp-clk-ctrl: vig0 0x2ac bit 0, dma0 0x2ac bit 8, dma1 0x2b4 bit 8, dma2 0x2c4 bit 8 in the top
		 * block at 0xae01000; its clk-status beside them -- and put back as it was after.) */
		static struct block pipes[4] = { { "sspp_vig0", 0x0ae05000, 0x1000 }, { "sspp_dma0", 0x0ae25000, 0x1000 },
						 { "sspp_dma1", 0x0ae27000, 0x1000 }, { "sspp_dma2", 0x0ae29000, 0x1000 } };
		static struct block mdp_top = { "mdp_top", 0x0ae01000, 0x1000 };
		static const uint32_t clk_ctrl[4] = { 0x2ac, 0x2ac, 0x2b4, 0x2c4 }, clk_bit[4] = { 0, 8, 8, 8 };
		static const uint32_t clk_status[4] = { 0x2b0, 0x2b0, 0x2b8, 0x2c8 }, status_bit[4] = { 0, 12, 12, 12 };
		static struct block ctl0 = { "ctl0", 0x0ae16000, 0x1000 }, lm0 = { "lm0", 0x0ae45000, 0x1000 };
		static const struct { const char *name; uint32_t at; } pipe_regs[] = {
			{ "src_size", 0x00 }, { "src_img_size", 0x04 }, { "src_xy", 0x08 }, { "out_size", 0x0c }, { "out_xy", 0x10 },
			{ "src0_addr", 0x14 }, { "src1_addr", 0x18 }, { "src_ystride0", 0x24 }, { "src_ystride1", 0x28 },
			{ "src_format", 0x30 }, { "src_unpack", 0x34 }, { "src_op_mode", 0x38 }, { "src_constant_color", 0x3c },
			{ "fetch_config", 0x48 }, { "danger_lut", 0x60 }, { "safe_lut", 0x64 }, { "sw_pix_ext_c0_lr", 0x100 },
			{ "traffic_shaper", 0x80 }, { "ubwc_static", 0x144 }, { "cdp_cntl", 0x134 }, { "multirect_opmode", 0x170 },
		};
		static const struct { const char *name; uint32_t at; } ctl_regs[] = {
			{ "layer0", 0x00 }, { "layer1", 0x04 }, { "layer2", 0x08 }, { "top", 0x14 }, { "flush", 0x18 }, { "start", 0x1c },
			{ "prepare", 0xd0 }, { "sw_reset", 0x30 }, { "layer0_ext", 0x40 }, { "layer0_ext2", 0x70 }, { "layer0_ext3", 0xa0 },
			{ "intf_active", 0xf4 }, { "cdm_active", 0xf8 }, { "fetch_pipe_active", 0xfc }, { "merge_3d_active", 0xe4 },
			{ "dsc_active", 0xe8 }, { "wb_active", 0xec }, { "intf_flush", 0x110 }, { "dsc_flush", 0x114 }, { "periph_flush", 0x128 },
		};
		announce("who reads the framebuffer: the source pipes, ctl0 and mixer 0 (0xae05000..0xae45000: NOT READ BEFORE)");
		for (int i = 0; i < 4; i++) {
			const uint32_t was = get(&mdp_top, "clk_ctrl", clk_ctrl[i]);

			get(&mdp_top, "clk_status", clk_status[i]);
			if (!(was & (1u << clk_bit[i]))) {
				put(&mdp_top, "clk_ctrl (the pipe's clock forced on)", clk_ctrl[i], was | (1u << clk_bit[i]));
				sleep_us(50);
			}
			printf("adreno: 0: %s: clock status %#x (bit %u)\n", pipes[i].name, get(&mdp_top, "clk_status", clk_status[i]), status_bit[i]);
			for (unsigned r = 0; r < sizeof(pipe_regs) / sizeof(pipe_regs[0]); r++) {
				get(&pipes[i], pipe_regs[r].name, pipe_regs[r].at);
			}
			if (!(was & (1u << clk_bit[i]))) {
				put(&mdp_top, "clk_ctrl (as it was)", clk_ctrl[i], was);
			}
		}
		/* (vig0's scaler, QSEED3lite at 0xa00, answers its version, 0x3000, and the word after it; the third read hung
		 * the bus: 203000-run.log -- not read) */
		for (unsigned r = 0; r < sizeof(ctl_regs) / sizeof(ctl_regs[0]); r++) {
			get(&ctl0, ctl_regs[r].name, ctl_regs[r].at);
		}
		get(&lm0, "op_mode", 0x00);
		get(&lm0, "out_size", 0x04);
		get(&lm0, "border_color_0", 0x08);
		for (int stage = 0; stage < 3; stage++) {
			get(&lm0, "stage_op", 0x20 + 0x18 * stage);
			get(&lm0, "stage_fg_alpha", 0x24 + 0x18 * stage);
			get(&lm0, "stage_bg_alpha", 0x28 + 0x18 * stage);
		}
	} else if (display->intf_page == 0x0998f000u) {
		/*
		 * SM8850 (kaanapali) DPU 13.0 read-only topology probe (verified against phone.dts and upstream Linux
		 * dpu_13_0_kaanapali.h, dpu_hw_ctl.c, dpu_hw_lm.c, dpu_hw_sspp_v13.c, dpu_hw_intf.c, dpu_hw_interrupts.c).
		 * Reads ctl0 first and only touches layer mixers and SSPP pipes already reported active by ctl0 so
		 * idle/clock-gated pipes are never read. Zero writes.
		 */
		static struct block ctl0 = { "ctl0", 0x09820000, 0x1000 };
		static struct block lms[2] = { { "lm0", 0x09904000, 0x1000 }, { "lm1", 0x0990c000, 0x1000 } };
		static struct { struct block blk; uint32_t bit; bool has_scaler; } sspps[10] = {
			{ { "sspp_vig0", 0x0982c000, 0x4000 }, 16, true },
			{ { "sspp_vig1", 0x09835000, 0x4000 }, 17, true },
			{ { "sspp_vig2", 0x0983e000, 0x4000 }, 18, true },
			{ { "sspp_vig3", 0x09847000, 0x4000 }, 19, true },
			{ { "sspp_dma0", 0x09898000, 0x4000 }, 0, false },
			{ { "sspp_dma1", 0x098a1000, 0x4000 }, 1, false },
			{ { "sspp_dma2", 0x098aa000, 0x4000 }, 2, false },
			{ { "sspp_dma3", 0x098b3000, 0x4000 }, 3, false },
			{ { "sspp_dma4", 0x098bc000, 0x4000 }, 4, false },
			{ { "sspp_dma5", 0x098c5000, 0x4000 }, 5, false },
		};
		static const struct { const char *name; uint32_t at; } ctl_regs[] = {
			{ "top", 0x014 }, { "flush", 0x018 }, { "start", 0x01c }, { "prepare", 0x0d0 },
			{ "merge_3d_active", 0x0e4 }, { "dsc_active", 0x0e8 }, { "intf_active", 0x0f4 },
			{ "fetch_pipe_active", 0x0fc }, { "intf_flush", 0x110 }, { "pipe_active", 0x12c },
			{ "layer_active", 0x130 }, { "intf_master", 0x134 },
		};
		static const struct { const char *name; uint32_t at; } rec0_regs[] = {
			{ "rec0_src_format", 0x1000 }, { "rec0_src_unpack", 0x1004 }, { "rec0_src_op_mode", 0x1008 },
			{ "rec0_src_img_size", 0x1010 }, { "rec0_src_size", 0x1014 }, { "rec0_src_xy", 0x1018 },
			{ "rec0_out_size", 0x101c }, { "rec0_out_xy", 0x1020 }, { "rec0_sw_pix_ext_lr", 0x1024 },
			{ "rec0_sw_pix_ext_tb", 0x1028 }, { "rec0_src0_addr", 0x104c }, { "rec0_src_ystride0", 0x105c },
			{ "rec0_current_src0_addr", 0x1064 }, { "rec0_fetch_pipe_active", 0x10c8 },
		};
		uint32_t fetch_active = 0, pipe_active = 0, layer_active = 0;

		announce("SM8850 DPU 13.0 read-only probe: intf1 tear/intr, ctl0, active mixers and active SSPPs");
		get(&probe_intf, "intr_status", 0x1c4);
		get(&probe_intf, "tear_check_en", 0x284);
		get(&probe_intf, "autorefresh_config", 0x2b4);
		for (unsigned r = 0; r < sizeof(ctl_regs) / sizeof(ctl_regs[0]); r++) {
			uint32_t val = get(&ctl0, ctl_regs[r].name, ctl_regs[r].at);

			if (ctl_regs[r].at == 0x0fc) {
				fetch_active = val;
			} else if (ctl_regs[r].at == 0x12c) {
				pipe_active = val;
			} else if (ctl_regs[r].at == 0x130) {
				layer_active = val;
			}
		}
		for (unsigned i = 0; i < 2; i++) {
			if ((layer_active & (1u << i)) == 0) {
				continue;
			}
			get(&lms[i], "op_mode", 0x00);
			get(&lms[i], "out_size", 0x04);
			get(&lms[i], "bg_src_sel_v12", 0x14);
			get(&lms[i], "border_color_0_v12", 0x1c);
			for (unsigned stage = 0; stage < 2; stage++) {
				get(&lms[i], "stage_op", 0x40 + 0x30 * stage);
				get(&lms[i], "stage_fg_src_sel_v12", 0x44 + 0x30 * stage);
			}
		}
		const uint32_t active_pipes = fetch_active | pipe_active;
		for (unsigned i = 0; i < sizeof(sspps) / sizeof(sspps[0]); i++) {
			if ((active_pipes & (1u << sspps[i].bit)) == 0) {
				continue;
			}
			get(&sspps[i].blk, "cmn_clk_ctrl", 0x0000);
			get(&sspps[i].blk, "cmn_clk_status", 0x0004);
			uint32_t multi = get(&sspps[i].blk, "cmn_multi_rec_op_mode", 0x0010);
			get(&sspps[i].blk, "cmn_status", 0x0044);
			for (unsigned r = 0; r < sizeof(rec0_regs) / sizeof(rec0_regs[0]); r++) {
				get(&sspps[i].blk, rec0_regs[r].name, rec0_regs[r].at);
			}
			if (multi != 0) {
				get(&sspps[i].blk, "rec1_src_size", 0x3014);
				get(&sspps[i].blk, "rec1_src_xy", 0x3018);
				get(&sspps[i].blk, "rec1_out_size", 0x301c);
				get(&sspps[i].blk, "rec1_out_xy", 0x3020);
				get(&sspps[i].blk, "rec1_src0_addr", 0x304c);
				get(&sspps[i].blk, "rec1_src_ystride0", 0x305c);
				get(&sspps[i].blk, "rec1_current_src0_addr", 0x3064);
			}
			if (sspps[i].has_scaler) {
				get(&sspps[i].blk, "qseed_version", 0x2000);
				get(&sspps[i].blk, "qseed_op_mode", 0x2004);
			}
		}
	}
out:
	fine = saved_fine;
	newest_step = 0;
}

/*
 * Where the panel's own refresh is, for the display driver (iokit/Kernel/MiniIOMobileFramebuffer.cpp,
 * boot-arg fb_scan). Renoir's panel is a command-mode one (redwood's a video one: hakios_display_scan_video() below) (display_probe() there, 30 October: intf1's
 * timing engine off, its frame counter counting 60.0 a second): at every tearing-effect edge of the
 * panel the display controller reads the framebuffer out to it, about 8.6 ms, its line counter going
 * 1 to 2400, and stands still at line 1 in between. The same chain of checks as display_probe() comes
 * first, quietly: the clock controller's bus clock (GCC), the display block's power switch, the bus
 * clock of its registers -- turned on where off, exactly the two writes display_probe() makes, nothing
 * else written -- and every read after that looks again that the last of them still runs.
 */
static bool scan_ready, scan_video;

/*
 * A video panel (redwood's, display_probe() there: intf1's timing engine on, 476 clocks a line, 2432 lines a refresh at
 * 119.93 Hz, the picture's rows on lines 12 to 2411) is read out without pause: the line counter goes 0 to 2431 and
 * round again, a row read 12 lines after its number. What follows is the same -- a band of rows written between two
 * readouts of it -- with the readouts back to back.
 */
bool
hakios_display_scan_video(void)
{
	return scan_ready && scan_video;
}

bool
hakios_display_scan_start(void)
{
	uint32_t clock;

	if (scan_ready) {
		return true;
	}
	if (!hakios_board_has(HAKIOS_HAS_DISPLAY_SCAN) || !display_layout_known()) {
		return false;                   /* (the board does not say where) */
	}
	need(&gcc);
	need(&dispcc);
	if (gcc.base == 0 || dispcc.base == 0) {
		return false;
	}
	clock = rd(gcc.base + GCC_DISP_AHB_CBCR);
	if (!(clock & CBCR_ENABLE)) {
		wr(gcc.base + GCC_DISP_AHB_CBCR, clock | CBCR_ENABLE);
		sleep_ms(10);
		if (!(rd(gcc.base + GCC_DISP_AHB_CBCR) & CBCR_ENABLE)) {
			return false;
		}
	}
	if (!(rd(dispcc.base + DISPCC_MDSS_CORE_GDSCR) & GDSC_POWER_ON)) {
		return false;
	}
	clock = rd(dispcc.base + DISPCC_MDSS_AHB_CBCR);
	if (clock & CBCR_OFF) {
		wr(dispcc.base + DISPCC_MDSS_AHB_CBCR, clock | CBCR_ENABLE);
		sleep_ms(10);
		if (rd(dispcc.base + DISPCC_MDSS_AHB_CBCR) & CBCR_OFF) {
			return false;
		}
	}
	disp_intf = (struct block){ "intf1", display->intf_page, 0x1000 };
	need(&disp_intf);
	scan_ready = disp_intf.base != 0;
	scan_video = scan_ready && rd(disp_intf.base + INTF_TIMING_ENGINE_EN) != 0;   /* (its own timing: a video panel) */
	return scan_ready;
}

/* The panel interface's frame counter and the line it is reading out now (1 between frames). */
bool
hakios_display_scan(uint32_t *frame, uint32_t *line)
{
	if (!scan_ready || disp_intf.base == 0) {
		return false;
	}
	if (dispcc.base == 0 || (rd(dispcc.base + DISPCC_MDSS_AHB_CBCR) & CBCR_OFF)) {
		scan_ready = false;             /* somebody took the registers' clock: never read them again */
		return false;
	}
	*line = rd(disp_intf.base + INTF_LINE_COUNT);
	*frame = rd(disp_intf.base + INTF_FRAME_COUNT);
	return true;
}

/*
 * Boot-arg gpu=1: is this the phone, and is its GPU's firmware in the small image? Then the
 * GPU is started and kept for the system to draw with, which is what
 * "adreno=21 adreno_skip=0x1c00 adreno_pause=0 adreno_keep=1" asks for at length: the steps
 * that only look (10 to 12) left out, no pauses, no watch. On a board without a GPU profile -- QEMU,
 * a phone whose board file lists no "gpu-a660" -- this is not reached, and not one register of the
 * above is touched.
 */
static bool
start_by_itself(void)
{
	static const char *const a660_files[] = { "a660_gmu.bin", "a660_sqe.fw", "a660_zap.mdt", "a660_zap.b02" };
	static const char *const gen8_files[] = { "gen80200_gmu.bin", "gen80200_sqe.fw", "gen80200_zap.mbn" };
	const char *const *files = is_gen8() ? gen8_files : a660_files;
	const unsigned count = is_gen8() ? (unsigned)(sizeof(gen8_files) / sizeof(gen8_files[0])) :
	    (unsigned)(sizeof(a660_files) / sizeof(a660_files[0]));
	/* where the steps read it from: the profile's firmware directory (gpu { } firmware) */
	const char *directory = gpu_profile ? gpu_profile->firmware_directory : "fw";
	const char *missing = NULL;
	uint64_t size;

	if (gpu_profile == NULL) {
		printf("adreno: THE GPU IS NOT STARTED: this board has no GPU profile\n");
		return false;
	}
	image_asked_quietly = true;
	for (unsigned i = 0; i < count && missing == NULL; i++) {
		if (image_file(directory, files[i], &size) == NULL) {
			missing = files[i];
		}
	}
	image_asked_quietly = false;
	if (missing != NULL) {
		printf("adreno: THE GPU IS NOT STARTED: the small image has no %s/%s (the phone's /vendor/firmware/%s goes into "
		    "fw-gpu/); the system draws with its software renderer\n", directory, missing, missing);
		return false;
	}
	return true;
}

/*
 * Called while the system starts, before there is a root file system, and the start waits: for
 * as long as the steps and the watch after them last, nothing else writes to the log, so that
 * its end -- all that the loader's notes keep -- is about what is being done here.
 */
/*
 * Where the blocks are: the SoC file's adreno { } (and clocks { } for the global clock controller, rpmh { }
 * for the command database), of the board this kernel runs on. False when one is not given: nothing of
 * the GPU is touched at an address somebody guessed.
 */
static bool
blocks_of_board(void)
{
	const struct hakios_board *board = hakios_board();

	if (board == NULL || board->adreno.gpu == 0 || board->adreno.gmu == 0 || board->adreno.gpucc == 0 ||
	    board->adreno.cx_misc == 0 || board->adreno.rscc == 0 || board->adreno.smmu == 0 ||
	    (!is_gen8() && board->adreno.pdc == 0) ||
	    board->adreno.qfprom == 0 || board->clocks.gcc == 0 || board->rpmh.cmd_db == 0 || board->rpmh.cmd_db_size == 0) {
		return false;
	}
	gcc.phys = board->clocks.gcc;
	dispcc.phys = board->clocks.dispcc;     /* (0 without a display block described: display_layout_known() says) */
	qfprom.phys = board->adreno.qfprom;
	gpucc.phys = board->adreno.gpucc;
	gmu.phys = board->adreno.gmu;
	gpu.phys = board->adreno.gpu;
	gbif.phys = board->adreno.gpu + 4 * 0x3c00;
	cx_misc.phys = board->adreno.cx_misc;
	rscc.phys = board->adreno.rscc;
	smmu.phys = board->adreno.smmu;
	pdc.phys = board->adreno.pdc;
	tsens.phys = board->adreno.tsens;
	if (is_gen8()) {
		gmu.size = 0x68000;
		gpucc.size = 0xa000;
		cx_misc.size = 0x2000;
		rscc.size = 0x10000;
		smmu.size = 0x40000;
		qfprom.size = 0x1000;
	} else {
		gmu.size = 0x34000;
		gpucc.size = 0x9000;
		cx_misc.size = 0x1000;
		rscc.size = 0x2000;
		smmu.size = 0x20000;
		qfprom.size = 0x7000;
	}
	return true;
}

void
hakios_adreno_init(void)
{
	static const char *const what[] = {
		"", "the clocks outside", "the fuses", "the clock controller", "the CX half's power", "the clocks", "the first words",
		"the GMU's RPMh sequencer", "the SMMU", "an SMMU context", "the GMU's memory", "TrustZone", "the zap shader's header",
		"the GMU's address space", "the GMU's firmware", "the GMU's start", "the GMU's message queues", "the 3D core's power",
		"the 3D core's address space", "the zap shader", "the 3D core's start", "the 3D core's first commands", "a frame"
	};
	uint32_t only = 0, done = 0, failed = 0, keep = 0;
	bool by_itself = false;

	if (!hakios_board_has(HAKIOS_HAS_GPU_A660) && !hakios_board_has(HAKIOS_HAS_GPU_GEN8)) {
		return;                 /* no Adreno on this board: nothing to say */
	}
	gpu_profile = adreno_profile_for_board();
	if (gpu_profile == NULL) {
		printf("adreno: disabled: the board lists a GPU feature but its board.dts has no usable gpu { } section\n");
		return;
	}
	if (!blocks_of_board()) {
		printf("adreno: disabled: the SoC file does not say where the GPU's blocks are (adreno { }, clocks { }, rpmh { })\n");
		gpu_profile = NULL;
		return;
	}
	printf("adreno: %s: %s (chip %#x), %u speeds up to %u MHz, default %u MHz\n", gpu_profile->board, gpu_profile->model,
	    gpu_profile->chip_id, gpu_profile->speed_count - 1, gpu_profile->speeds[gpu_profile->speed_count - 1].khz / 1000,
	    gpu_profile->speeds[gpu_profile->default_speed].khz / 1000);

	/* display_clocks=1: an opt-in, read-only look at the display clocks' state. MDP itself is deliberately not touched. */
	uint32_t display_clock_probe = 0;
	if (PE_parse_boot_argn("display_clocks", &display_clock_probe, sizeof(display_clock_probe)) && display_clock_probe &&
	    display_layout_known()) {
		const struct hakios_board *board = hakios_board();

		need(&gcc);
		if (gcc.base) {
			uint32_t cfg = rd(gcc.base + board->clocks.gcc_disp_ahb_cbcr);
			printf("display-clocks: gcc display ahb %#x\n", cfg);
			if (cfg & 1) {
				vm_offset_t cc = ml_io_map(board->clocks.dispcc, 0x20000);
				if (cc) {
					uint32_t gdsc = rd(cc + board->clocks.dispcc_mdss_gdscr), ahb = rd(cc + board->clocks.dispcc_mdss_ahb_cbcr);
					printf("display-clocks: gdsc %#x mdss ahb %#x\n", gdsc, ahb);
				}
			} else printf("display-clocks: upstream clock disabled; not reading DISPCC\n");
		}
	}
	PE_parse_boot_argn("adreno_pause", &pause_ms, sizeof(pause_ms));
	if (PE_parse_boot_argn("display_probe", &only, sizeof(only)) && only) {
		if (display_layout_known()) {
			display_probe();
		} else {
			printf("adreno: display_probe=1: this board's SoC file has no display { } intf1 and clocks { }: nothing read\n");
		}
	}
	if (!PE_parse_boot_argn("adreno", &last_step, sizeof(last_step))) {
		if (!(PE_parse_boot_argn("gpu", &only, sizeof(only)) && only) || !start_by_itself()) {
			return;
		}
		by_itself = true;
		last_step = 21;
		skip_steps = 1u << 10 | 1u << 11 | 1u << 12;
		pause_ms = 0;
		watch_seconds = 0;
		keep = 1;
	}
	PE_parse_boot_argn("adreno_skip", &skip_steps, sizeof(skip_steps));
	if (PE_parse_boot_argn("adreno_only", &only, sizeof(only)) && only > 0 && only <= STEPS) {
		last_step = only;
		skip_steps = ~(1u << only);
	}
	PE_parse_boot_argn("adreno_pause", &pause_ms, sizeof(pause_ms));
	PE_parse_boot_argn("adreno_fine", &fine, sizeof(fine));
	if (last_step == 0) {
		return;                                 /* (adreno=0: the GPU is left alone) */
	}
	if (last_step > STEPS) {
		last_step = STEPS;
	}
	PE_parse_boot_argn("adreno_watch", &watch_seconds, sizeof(watch_seconds));
	for (newest_step = last_step; newest_step > 0 && (skip_steps & 1u << newest_step); newest_step--) {
	}

	printf("adreno: steps up to %u, without those in mask %#x; step %u is the new one and waits %u ms %s\n", last_step,
	    skip_steps, newest_step, pause_ms, fine ? "before every access" : "after each announcement");
	for (step = 1; step <= last_step; step++) {
		if (skip_steps & 1u << step) {
			continue;
		}
		if (!steps[step - 1]()) {
			printf("adreno: step %u: FAILED; the steps after it are not attempted\n", step);
			failed = step;
			break;
		}
		printf("adreno: step %u: done\n", step);
		done = step;
	}
	PE_parse_boot_argn("adreno_keep", &keep, sizeof(keep));
	if (keep) {
		if (done >= 21 && failed == 0 && core_runs) {        /* (step 22 asked for and failed: a core not to be kept) */
			gpu_free[0].start = GPU_ADDRESSES_START;
			gpu_free[0].size = gpu_va_size();
			gpu_free_count = 1;
			if (is_gen8()) {
				/* Preserve live CP_RB_RPTR_ADDR / BV shadow slots at +0x0..+0x7. */
				bzero((void *)(core_scratch.memory + GPU_FENCE_AT), 4096 - GPU_FENCE_AT);
				to_memory(core_scratch.memory + GPU_FENCE_AT, 4096 - GPU_FENCE_AT);
			} else {
				bzero((void *)core_scratch.memory, 4096);
				to_memory(core_scratch.memory, 4096);
			}
			PE_parse_boot_argn("gpu_exact", &gpu_exact, sizeof(gpu_exact));
			PE_parse_boot_argn("gpu_log", &gpu_log, sizeof(gpu_log));
			PE_parse_boot_argn("gpu_recover", &gpu_recover, sizeof(gpu_recover));
			PE_parse_boot_argn("gpu8_preempt", &gpu8_preempt_arg, sizeof(gpu8_preempt_arg));
			/* before any client exists: gpu_address_span() must not change under a live buffer */
			PE_parse_boot_argn("gpu_va", &gpu_va, sizeof(gpu_va));
			if (is_gen8() && gpu8_preempt_arg != 0) {
				gen8_preempt_setup();
			}
			if (is_gen8() && gpu_ifpc != 0 && gen8_boot_slumber_held) {
				g8_oob_clear(G8_OOB_BOOT_SLUMBER);
				gen8_boot_slumber_held = false;
				printf("adreno: Gen8 IFPC active (OOB_BOOT_SLUMBER released after boot self-test)\n");
			}
			gpu_kept = true;
			quiet = true;
			printf("adreno: THE GPU STAYS ON for the system to draw with: the service HakiosGPU\n");
			if (gpu_va != 0) {
				printf("adreno: the 3D core's addresses: %#llx..%#llx are the kernel's to give, "
				    "%llu KB a time%s (gpu_va=%u)\n", GPU_ADDRESSES_START,
				    GPU_ADDRESSES_START + gpu_va_size() - 1, GPU_ADDRESS_GRANULE >> 10,
				    gpu_va >= 2 ? ", with that much again left unmapped after every buffer" : "",
				    gpu_va);
			}
			HakiosGPUStart();
			gpu_gov_start();
			return;
		}
		if (!by_itself) {
			printf("adreno: not kept: the steps did not get as far as a 3D core that takes commands\n");
		}
	}
	if (by_itself) {
		/* (one line for whoever wonders why the picture is drawn slowly; the steps' own lines are above it) */
		printf("adreno: THE GPU IS NOT STARTED: step %u (%s) failed; the system draws with its software renderer\n",
		    failed != 0 ? failed : 21, what[failed != 0 && failed <= STEPS ? failed : 21]);
	}
	/*
	 * Punishment for a write may come late (a reset some 17 seconds after it has been seen):
	 * keep the end of the log saying where things stand.
	 */
	for (uint32_t second = 1; second <= watch_seconds; second++) {
		sleep_ms(1000);
		printf("adreno: alive %u s after step %u; %s\n", second, done, last_write);
	}
	/*
	 * (a run that stopped where adreno=N asked, no step failed, leaves CX and its clocks as they are for the next kernel's
	 * adreno_only=N+1; the CX of one whose step failed is switched off again, as is everything after step 13's)
	 */
	if (failed == 0) {
		cx_ours = false;
	}
	gpu_block_stop();
	if (PE_parse_boot_argn("adreno_return", &only, sizeof(only)) && only) {
		printf("adreno: over; back to the loader (adreno_return)\n");
		loader_return();
	}
	printf("adreno: over; the system goes on starting\n");
}
