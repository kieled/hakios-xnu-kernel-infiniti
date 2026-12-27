/*
 * Shared internal types, register definitions, state, and cross-module interfaces for the
 * Adreno GPU driver:
 *   - drivers/board/adreno.c       shared core, A660 bring-up/runtime, SMMU, HFI, display probe
 *   - drivers/board/adreno_gen8.c  Gen8 (Adreno 840v2 / SM8850) bring-up, IFPC, 2-ring preemption
 *   - drivers/board/adreno_gov.c   Gen8 GPU DVFS and thermal governor
 */
#ifndef HAKIOS_ADRENO_INTERNAL_H
#define HAKIOS_ADRENO_INTERNAL_H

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

/*
 * The kernel's log reaches the loader when a run is over, and a run that ends in a reset
 * without a word leaves none. The loader also reads a log of the kernel's from another core
 * while it runs (loader_return.c; bench keeps it with BENCH_FOLLOW): every line said here goes
 * there as well, before the next register is touched.
 */
extern int adreno_say(const char *format, ...) __printflike(1, 2);
#undef printf
#define printf adreno_say

/* One access is one plain load or store of a general register: board/mmio.h says why. */
#define HAKIOS_MMIO_EXACT
#include "mmio.h"

/* A stretch of registers; mapped when a step first needs it. */
struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

/*
 * What of the global clock controller step 5 turned on itself (it was off when the phone started):
 * given back by gpu_block_stop() once CX is off, so the memory interconnect is not kept from its
 * low power after the run.
 */
struct adreno_gcc_ours {
	bool pll_vote, pll_main_vote, memnoc, snoc, ddrss;
};

/* ---- shared GCC / GPUCC / GDSC / RCG constants ----------------------------------------------------- */

#define GCC_PLL_VOTE            0x52000         /* bit 15: gcc_gpu_gpll0_clk_src (600 MHz), bit 16: ..._div_clk_src (300 MHz) */
#define GCC_PLL_VOTE_GPU_MAIN   (1u << 15)
#define GCC_PLL_VOTE_GPU_DIV    (1u << 16)
#define CBCR_ENABLE             (1u << 0)       /* a clock's control register: on */
#define CBCR_HWCG               (1u << 1)
#define CBCR_OFF                (1u << 31)      /* ... and whether it is in fact off */

#define ARC_LEVELS_MAX          32

#define GDSC_SW_COLLAPSE        (1u << 0)       /* a power switch's control register (gdsc.c): off, by software */
#define GDSC_HW_CONTROL         (1u << 1)       /* something else than software operates it */
#define GDSC_POWER_ON           (1u << 31)

#define RCG_UPDATE              (1u << 0)       /* command register (clk-rcg2.c): take the new source and divider */
#define RCG_SOURCE_MASK         0x371fu         /* [4:0] 2*divider-1, [10:8] source, [13:12] mode */
#define RCG_GPLL0_DIV(twice)    (6u << 8 | ((twice) - 1))       /* source 6: the 300 MHz tap; twice the divider wanted */

/* ---- Gen8 (Adreno 840v2 / SM8850) register constants ----------------------------------------------- */

/* SM8850 GCC & GPUCC byte offsets (gcc-kaanapali.c, gpucc-kaanapali.c) */
#define G8_GCC_GPU_CFG_AHB_CBCR         0x71004
#define G8_GCC_QMIP_GPU_AHB_CBCR        0x71008
#define G8_GCC_GPU_GEMNOC_GFX_CBCR      0x71010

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

/* ---- shared GBIF / SMMU / PTE / memory types ------------------------------------------------------- */

#define GBIF_SCACHE_CNTL0       (4 * 0x01)
#define GBIF_SCACHE_CNTL1       (4 * 0x02)
#define GBIF_HALT               (4 * 0x45)
#define GBIF_HALT_ACK           (4 * 0x46)

#define PTE_TABLE               3ull
#define PTE_PAGE                3ull
#define PTE_CACHED              (1ull << 2)     /* memory attribute 1 of SMMU_MAIR0; without it 0, uncached */
#define PTE_UNPRIVILEGED        (1ull << 6)     /* the 3D core's accesses are; the GMU's are not */
#define PTE_READ_ONLY           (1ull << 7)     /* Linux gives the core its microcode so (MSM_BO_GPU_READONLY) */
#define PTE_SHARED              (2ull << 8)
#define PTE_SHARED_INNER        (3ull << 8)
#define PTE_ACCESSED            (1ull << 10)
#define PTE_NOT_GLOBAL          (1ull << 11)
#define PTE_ADDRESS             0x0000fffffffff000ull
#define PTE_GMU                 (PTE_SHARED | PTE_ACCESSED | PTE_NOT_GLOBAL)
#define PTE_CORE                (PTE_GMU | PTE_UNPRIVILEGED)

#define SMMU_S2CR_FAULT         (2u << 16)
#define SMMU_SMR_VALID          (1u << 31)
#define SMMU_STREAM_MASK        0x400           /* dt: the second cell of every "iommus" of this SMMU */
#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 12) /* on; faults recorded, no interrupt */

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

/* Memory of ours that the GPU block sees at an address of its own. */
struct gpu_block {
	uint64_t address;               /* the GPU's */
	uint32_t size;
	vm_offset_t memory;             /* ours */
};

/* ---- shared TrustZone / ELF / GMU / HFI / core / preemption types and constants -------------------- */

#define PAS_GPU                 13
/* SM8850 QTEE PIL error when PAS_SHUTDOWN(13) is called on a cold boot before any PAS_INIT_IMAGE(13). */
#define G8_TZ_PIL_NOT_INITIALIZED       (-0x300048)

struct elf32_phdr_qcom {
	uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align;
};

#define GMU_ITCM_ADDRESS        0x00000000u
#define GMU_DTCM_ADDRESS        0x10004000u     /* a6xx_gmu_fw_load: the 650 family's */
#define GMU_TCM_SIZE            0x4000u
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

struct hfi_bw_table {
	uint32_t header, levels, cnoc_commands, ddr_commands, cnoc_wait, ddr_wait;
	uint32_t cnoc_address[6], cnoc_data[2][6], ddr_address[8], ddr_data[16][8];
};
_Static_assert(sizeof(struct hfi_bw_table) == 640, "HFI_BW_TABLE must be 640 bytes");

#define GPU_WORD(n)             (4u * (n))
#define CORE_STREAM             0
#define CORE_MATCH              0
#define SECOND_MATCH            2
#define CORE_RING_ADDRESS       0x01000000u
#define CORE_RING_SIZE          0x8000u         /* Linux's; 8192 words */
#define RING_WORDS              (CORE_RING_SIZE / 4)
#define CORE_SQE_ADDRESS        0x01100000u
#define CORE_SCRATCH_ADDRESS    0x01200000u
#define CORE_PWRUP_ADDRESS      0x01300000u
#define CORE_TARGET_ADDRESS     0x10000000u
#define CORE_NOWHERE            0x7f000000u     /* never given anything */

/* commands (Mesa's adreno_pm4.xml); a packet is a header word and so many more */
#define CP_NOP                  0x10
#define CP_WAIT_FOR_IDLE        0x26
#define CP_BLIT                 0x2c
#define CP_MEM_WRITE            0x3d
#define CP_REG_TO_MEM           0x3e
#define CP_INDIRECT_BUFFER      0x3f
#define CP_EVENT_WRITE          0x46
#define CP_ME_INIT              0x48
#define CP_SET_MARKER           0x65
#define CP_SET_SECURE_MODE      0x66

#define GPU_FENCE_AT            0x40            /* in the scratch page */
#define GPU_TIMES_AT            0x400           /* ... and when the core began and ended each of its last submissions */
#define GPU_TIMES               64
#define EVENT_INVALIDATE_DEPTH  0x18
#define EVENT_INVALIDATE_COLOR  0x19
/* Gen8 CP_EVENT_WRITE7 (opcode 0x46, 4 payload dwords): WRITE_ENABLED (bit 27) | CACHE_CLEAN (0x31), optional IRQ (bit 31). */
#define G8_EVENT_CACHE_CLEAN_TS     0x08000031u
#define G8_EVENT_CACHE_CLEAN_TS_IRQ 0x88000031u

/* Gen8 kgsl_3d0_irq hardware fence completion (SM8850 phone.dts GIC SPI 0x12c = 300 -> INTID 332). */
#define G8_GPU_IRQ_INTID                (32u + 0x12cu)
#define G8_RBBM_INT_CLEAR_CMD_W         0x0061u
#define G8_RBBM_INT_0_MASK_W            0x0062u
#define G8_RBBM_INT_CACHE_FLUSH_TS      (1u << 20)
#define G8_RBBM_INT_RB_DONE_TS          (1u << 17)
#define G8_RBBM_INT_FENCE_MASK          (G8_RBBM_INT_CACHE_FLUSH_TS | G8_RBBM_INT_RB_DONE_TS)

/* Gen8 2-ring hardware preemption layout and packet constants */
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

/* ---- external thermal & timeline hooks ------------------------------------------------------------- */

extern uint32_t hakios_thermal_step(uint32_t *of);
#if defined(HAKIOS_MMIO_TEST)
static inline uint32_t hakios_thermal_guard(void) { return 0; }
#else
extern uint32_t hakios_thermal_guard(void);
#endif
extern void hakios_tl(const char *format, ...) __printflike(1, 2);

/* ---- shared state owned by adreno.c ---------------------------------------------------------------- */

extern const struct adreno_board_profile *adreno_gpu_profile;
extern uint32_t adreno_step, adreno_speed_bin, adreno_newest_step;
extern char adreno_last_write[96];
extern bool adreno_quiet;

extern struct block adreno_gcc, adreno_qfprom, adreno_gpucc, adreno_gmu, adreno_gbif;
extern struct block adreno_cx_misc, adreno_rscc, adreno_smmu, adreno_gpu;

extern bool adreno_cx_ours, adreno_cx_off;
extern struct adreno_gcc_ours adreno_gcc_ours;

extern uint32_t adreno_smmu_page, adreno_smmu_pages, adreno_smmu_contexts, adreno_smmu_matches;
extern struct gpu_space adreno_gmu_space, adreno_core_space, adreno_second_space;
extern struct gpu_block adreno_gmu_blocks[12], adreno_gmu_log, adreno_gmu_hfi, adreno_gmu_vrb;
extern unsigned adreno_gmu_block_count;
extern const uint8_t *adreno_gmu_firmware;
extern uint64_t adreno_gmu_firmware_size;
extern bool adreno_gmu_space_is_on, adreno_gmu_runs, adreno_gmu_talks, adreno_core_is_on, adreno_rsc_awake;

extern volatile struct hfi_table *adreno_hfi;
extern uint32_t adreno_hfi_number;
extern lck_mtx_t adreno_hfi_lock;
extern uint32_t adreno_core_khz;

extern bool adreno_second_space_is_on, adreno_second_stream_is_on;
extern bool adreno_core_space_is_on, adreno_core_runs, adreno_zap_is_loaded;
extern struct gpu_block adreno_core_ring, adreno_core_ring1, adreno_core_sqe, adreno_core_scratch, adreno_core_pwrup;
extern uint32_t adreno_ring_at, adreno_ring1_at, adreno_ring_sent;
extern struct gpu_block *adreno_ring_cur_block;
extern uint32_t *adreno_ring_cur_pos;

extern bool adreno_core_stuck, adreno_gpu_gx_lost, adreno_gpu_kept;
extern uint32_t adreno_gpu_fence, adreno_gpu_committed_fence, adreno_gpu_exact;
extern uint64_t adreno_gpu_ticks, adreno_gpu_total_ticks, adreno_gpu_last_submit_at;
extern uint32_t adreno_gpu_timed_count, adreno_gpu_timed_by[7], adreno_gpu_submit_seq;
extern uint32_t adreno_gpu_last_frame_us, adreno_gpu_peak_frame_us;
extern uint32_t gpu_log;

/* Hardware kgsl_3d0_irq fence completion state (owned by adreno.c, wired on Gen8 when gpu_irq=1) */
extern uint32_t gpu_irq;
extern volatile uint32_t adreno_gpu_irq_armed;
extern int adreno_gpu_fence_wake;
extern uint64_t adreno_gpu_irq_count, adreno_gpu_irq_wakes, adreno_gpu_fallback_polls;

void adreno_gpu_irq_setup(void);
void adreno_gpu_irq_teardown(bool leaving);
void adreno_gpu_irq_isr(void *context, uint32_t intid);
bool hakios_gpu_wait_fence(uint32_t fence, uint64_t timeout_us);
void hakios_gpu_irq_stats(uint64_t *irqs, uint64_t *wakes, uint64_t *fallbacks);

/* ---- shared state owned by adreno_gen8.c ----------------------------------------------------------- */

extern uint32_t gpu_ifpc;
extern bool gen8_boot_slumber_held;
extern uint32_t gen8_cpr_rev, gen8_slice_mask, gen8_first_slice, gen8_gmem_bytes;
extern uint32_t gen8_active_perf_idx, gen8_active_bw_vote;
extern bool gen8_smmu_unsafe;
extern struct block g8_llcc_or, g8_llcc_and;
extern bool gen8_llcc_active, gen8_scache_saved;
extern uint32_t gpu8_preempt_arg;
extern bool gen8_preempt_on;
extern volatile bool gen8_preempt_halted;
extern uint32_t g8_preempt_running, g8_preempt_state;
extern uint32_t g8_last_ticket[G8_PREEMPT_RINGS], g8_submit_ring;
extern struct gpu_block g8_core_record[G8_PREEMPT_RINGS];

/* ---- shared state owned by adreno_gov.c ------------------------------------------------------------ */

extern uint32_t gpu_gov, gpu_gov_max_idx;
extern volatile uint32_t gpu_gov_stop, gpu_gov_running, gpu_gov_sleeping;
extern uint32_t gpu_gov_kick;
extern int gpu_gov_wake;
extern uint64_t gpu_boost_at;

/* ---- shared core helpers (adreno.c) ---------------------------------------------------------------- */

void adreno_need(struct block *b);
void adreno_hold(bool single_access);
void adreno_announce(const char *what);
uint32_t adreno_get(struct block *b, const char *name, uint32_t offset);
void adreno_put(struct block *b, const char *name, uint32_t offset, uint32_t value);
void adreno_put64(struct block *b, const char *name, uint32_t offset, uint64_t value);
uint32_t adreno_set(struct block *b, const char *name, uint32_t offset, uint32_t bits);
bool adreno_wait_for(struct block *b, uint32_t offset, uint32_t mask, uint32_t value, uint32_t ms);

uint32_t adreno_rpmh_resource(const char *name, uint16_t *levels, unsigned *level_count);
bool adreno_rpmh_bcm(const char *name, uint32_t *address, uint32_t *unit, uint16_t *width, uint8_t *vcd);
void adreno_show_rpmh_resource(const char *name);

bool adreno_gpucc_answers(void);
bool adreno_cx_is_on(void);
bool adreno_clock_on(struct block *b, const char *name, uint32_t cbcr, bool must);
bool adreno_clock_source(const char *name, uint32_t rcgr, uint32_t source);
bool adreno_gpucc_running(uint32_t cbcr);
bool adreno_gpucc_cbcr_on(uint32_t cbcr);
bool adreno_gpucc_unhalted(uint32_t cbcr);

bool adreno_smmu_layout(void);
void adreno_to_memory(vm_offset_t start, vm_size_t size);
uint64_t *adreno_space_new_table(struct gpu_space *space);
bool adreno_block_new(struct gpu_space *space, struct gpu_block *block, uint64_t address, uint32_t size,
    uint64_t attributes);
void adreno_block_free(struct gpu_space *space, struct gpu_block *block);
uint32_t adreno_smmu_context(const struct gpu_space *space);
bool adreno_space_faulted(const struct gpu_space *space);
bool adreno_space_stream(struct gpu_space *space, uint32_t match, uint32_t stream);
bool adreno_space_on(struct gpu_space *space, uint32_t match, uint32_t stream);
void adreno_space_off(struct gpu_space *space, uint32_t match);

int32_t adreno_scm4(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second,
    uint64_t third, uint64_t fourth, uint64_t *answer);
int32_t adreno_scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second,
    uint64_t third, uint64_t *answer);
const uint8_t *adreno_image_file(const char *directory, const char *name, uint64_t *size);
bool adreno_in_tcm(uint32_t address);

bool adreno_hfi_receive_match_ex(unsigned which, uint32_t number, uint32_t sent_hdr, bool match_hdr, uint32_t *verdict,
    uint32_t *reply_out, uint32_t *reply_words_out);
bool adreno_hfi_receive_match(unsigned which, uint32_t number, uint32_t sent_hdr, bool match_hdr, uint32_t *verdict);
void adreno_gmu_post_mortem(void);
bool adreno_hfi_send_quiet(uint32_t id, uint32_t *message, uint32_t words);
bool adreno_hfi_send(const char *what, uint32_t id, uint32_t *message, uint32_t words);

void adreno_ring(uint32_t word);
void adreno_ring_command(uint32_t command, uint32_t words);
void adreno_ring_register(uint32_t number, uint32_t value);
bool adreno_ring_run(const char *what);
void adreno_ring_time(uint32_t fence, uint32_t end);
bool adreno_zap_unload_raw(int32_t *rc_out, uint64_t *answer_out);
bool adreno_zap_unload(void);
bool adreno_core_bus_halt(bool for_good);
void adreno_gpu_times(void);

/* ---- Gen8 helpers and entry points (adreno_gen8.c) ------------------------------------------------- */

bool g8_gmu_off(uint32_t word, uint32_t *byte_off);
uint32_t g8_gmu_rd(uint32_t word);
void g8_gmu_wr(uint32_t word, uint32_t value);
uint32_t g8_gmu_get(const char *name, uint32_t word);
void g8_gmu_put(const char *name, uint32_t word, uint32_t value);
bool g8_gmu_wait(uint32_t word, uint32_t mask, uint32_t value, uint32_t ms);
bool g8_oob_set(unsigned type);
void g8_oob_clear(unsigned type);
bool g8_gx_is_on(void);
bool g8_wait_for_active_transition(void);
void g8_aperture(uint32_t slice, uint32_t pipe);
void g8_aperture_default(void);
bool g8_gx_keepalive_acquire(void);
void g8_gx_keepalive_release(void);
bool g8_fenced_write(uint32_t gpu_word_reg, uint32_t value, uint32_t fence_mask);
bool g8_qfprom_u16(const char *name, uint32_t offset, uint32_t *out);

bool gen8_step_outside(void);
bool gen8_step_fuses(void);
bool gen8_step_gpucc(void);
bool gen8_step_clocks(void);
void gen8_llcc_setup(void);
void gen8_llcc_teardown(void);
bool gen8_step_first_words(void);
bool gen8_step_rscc(void);
bool gen8_step_gmu_memory(void);
bool gen8_zap_parse(const uint8_t *file, uint64_t size, uint64_t *meta_pa_out, uint32_t *min_paddr_out,
    uint32_t *setup_size_out);
bool gen8_step_gmu_firmware(void);
bool gen8_step_gmu_start(void);
bool gen8_step_gmu_queues(void);
bool gen8_build_perf_table(uint32_t *buf, unsigned max_words, unsigned *out_words);
bool gen8_build_bw_table(struct hfi_bw_table *bw);
uint32_t gen8_bw_idx_for_khz(uint32_t khz);
bool gen8_hfi_send_ifpc_ctrl(bool enable, uint32_t data_word);
bool gen8_step_core_power(void);
bool gen8_step_core_space(uint32_t stream1, uint64_t kernels);
bool gen8_zap_load_now(void);
bool gen8_step_zap_load(void);
bool gen8_patch_pwrup_reglist(void);
bool gen8_step_core_start(void);
bool gen8_step_core_commands(void);
bool gen8_stale_stop(void);
void gen8_gmu_power_off(void);
bool g8_smmu_clock_on_quiet(void);
bool gen8_gx_on(const char *when);

bool gen8_preempt_all_done(void);
bool gen8_preempt_stop(void);
void gen8_preempt_setup(void);
void gen8_preempt_times(const uint32_t under[6]);
uint32_t gen8_submit_rings(const uint64_t *addresses, const uint32_t *words, uint32_t count);
void gen8_emit_single_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count, uint32_t fence);
void gen8_gpu_ib(uint64_t ib[2]);
void gen8_gpu_report(const char *why, uint32_t context);
void gen8_adreno_minute(const int32_t tenths[2]);

/* ---- Gen8 GPU DVFS governor (adreno_gov.c) --------------------------------------------------------- */

bool gen8_set_perf_level(uint32_t perf_idx);
uint32_t gpu_gov_idx_for_khz(const struct adreno_board_profile *p, uint32_t target_khz, uint32_t fallback_idx);
uint32_t gpu_gov_compute_cap(uint32_t min_idx, uint32_t max_idx, uint32_t th_s, uint32_t th_of, uint32_t th_g);
uint32_t gpu_gov_compute_target(uint32_t min_idx, uint32_t cap, uint32_t cur, uint32_t wake_idx, uint32_t boost_idx,
    uint32_t raw_busy, uint32_t ewma_busy, uint32_t dsub, bool active_now, bool idle_expired,
    bool boost_active, bool woke_from_idle, uint32_t *down_ticks, uint32_t *high_ticks);
uint32_t gpu_gov_compute_target_ft(uint32_t min_idx, uint32_t cap, uint32_t cur, uint32_t wake_idx, uint32_t boost_idx,
    uint32_t eff_band_max_idx, uint32_t raw_busy, uint32_t ewma_busy, uint32_t frame_us, uint32_t dsub,
    bool active_now, bool idle_expired, bool boost_active, bool woke_from_idle,
    uint32_t *down_ticks, uint32_t *high_ticks);
void gpu_gov_note_frame_us(uint32_t frame_us);
void gpu_gov_note_frame_us_at(uint32_t frame_us, uint64_t now_us);
void gpu_gov_reset_frame_bucket(void);
void hakios_gpu_note_wait_us(uint32_t wait_us);
uint32_t hakios_gpu_drain_times(void);
void gpu_gov_opp_buckets(uint32_t *eff, uint32_t *mid, uint32_t *high, uint32_t *ramps);
void gpu_gov_start(void);
bool gpu_gov_quiesce(void);
void hakios_gpu_boost(void);
uint32_t hakios_gpu_committed(void);

/* ---- shared tiny inline helpers -------------------------------------------------------------------- */

static inline bool
is_gen8(void)
{
	return adreno_gpu_profile != NULL && adreno_gpu_profile->is_gen8;
}

static inline uint64_t
adreno_pte_gmu(void)
{
	return is_gen8() ? (PTE_SHARED_INNER | PTE_ACCESSED | PTE_NOT_GLOBAL) : PTE_GMU;
}

static inline uint64_t
adreno_pte_core(void)
{
	return adreno_pte_gmu() | PTE_UNPRIVILEGED;
}

static inline uint32_t
adreno_odd_parity(uint32_t v)
{
	return 0x9669 >> (0xf & (v ^ v >> 4 ^ v >> 8 ^ v >> 12 ^ v >> 16 ^ v >> 20 ^ v >> 24 ^ v >> 28)) & 1;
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

static inline uint32_t
g8_scratch_word(uint32_t at)
{
	volatile uint32_t *word = (volatile uint32_t *)(adreno_core_scratch.memory + at);

	adreno_to_memory((vm_offset_t)word, 4);
	return *word;
}

static inline void
gpu_gov_signal(void)
{
	os_atomic_inc(&gpu_gov_kick, seq_cst);
	if (os_atomic_load(&gpu_gov_sleeping, seq_cst) != 0) {
		thread_wakeup(&gpu_gov_wake);
	}
}

#endif /* HAKIOS_ADRENO_INTERNAL_H */
