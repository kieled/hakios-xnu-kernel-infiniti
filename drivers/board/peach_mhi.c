/*
 * Qualcomm WCN7861 (17cb:110e, Peach v2) Milestone 3.2a transport driver:
 *   - apps_smmu Stage-1 39-bit / 4 KiB 3-level walk for SID 0x1401 (bank 79 blacklisted)
 *     with lazy L3 tables and scattered 4 KiB kmem_alloc() mapped into consecutive
 *     power-of-two-aligned 32-bit IOVAs [0x20000000..0x27ffffff]
 *   - 32-vector EP MSI setup (MME=5, addr = iova_msi + 0x40, INTx disabled) before BHI
 *   - WCN7861 (0x110e) BAR0 0x3278 sliding window + pre-MHI chip power-on reset
 *     (dynamic BHIOFF/BHIEOFF, GCC hot reset 0x1e65304, QFPROM VDD4BLOW clear,
 *     WLAON_WARM_SW_ENTRY=0, SOC_GLOBAL_RESET 0x3008 + window cache invalidation)
 *   - Split-ELF amss20.bin loader: BHI SBL (0..0x80000) -> MHI READY/M0 ->
 *     BHIe 14-segment AMSS (0x80000..EOF) -> EE=2 [AMSS] + DEV_WAKE (ch 127)
 *   - MHI IPCR channels 20 (UL) and 21 (DL) on ER[1] (CR/ER[0] for control)
 *   - Lock-free, sleep-free peach_mhi_quiesce_nolock() + normal-context peach_mhi_free_dma()
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <sys/sysctl.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "kernel.h"
#include "smmu.h"
#include "cache.h"
#include "time.h"
#include "peach.h"

#if !defined(HAKIOS_MMIO_TEST) && (defined(__arm64__) || defined(__aarch64__))
#define HAKIOS_MMIO_EXACT
#elif !defined(HAKIOS_MMIO_TEST)
#define HAKIOS_MMIO_SYNC
#endif
#include "mmio.h"

extern lck_mtx_t hakios_smmu_lock;
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void hakios_pcie_diag_read(uint32_t *dbg0_out, uint32_t *dbg1_out,
    uint32_t *link_sta_out, uint32_t *pm_stts_out);

bool peach_mhi_force_wake(bool enable);

/* DW PCIe LTSSM states relevant to ASPM L1/L1SS wake and health checks */
#define PEACH_LTSSM_L0              0x11u
#define PEACH_LTSSM_L0S             0x12u
#define PEACH_LTSSM_L1_IDLE         0x14u
#define PEACH_LTSSM_L1_ENTRY        0x15u
#define PEACH_LTSSM_L1_SUBSTATE     0x1bu
#define PEACH_MHI_L1_EXIT_MAX_US    5000u
#define PEACH_MHI_IDLE_RELEASE_US   300000ULL /* 300 ms idle hysteresis before releasing SOC_WAKE/DEV_WAKE */

static LCK_GRP_DECLARE(peach_wake_lck_grp, "peach-wake");
static LCK_MTX_DECLARE(peach_wake_lock, &peach_wake_lck_grp);

/* ---- constants ------------------------------------------------------------------------------------ */

/* apps_smmu register offsets (not in smmu.h) & Peach Stage-1 attributes */
#define PEACH_SMMU_TLBIALLNSNH      0x068u /* NEVER written: global TLBI disrupts shared UEFI CB0..CB5 */
#define PEACH_SMMU_STLBGSYNC        0x070u
#define PEACH_SMMU_STLBGSTATUS      0x074u
#define PEACH_SMMU_SCTLR_CFCFG      (1u << 7)  /* CBn_SCTLR.CFCFG: 0=Terminate/Abort, 1=Stall (FORBIDDEN!) */
/*
 * ARM SMMUv2 Stage-1 CBn_SCTLR = 0x00001127u:
 *   bit  0 (0x0001): M       = 1  Stage-1 translation enable
 *   bit  1 (0x0002): TRE     = 1  TEX remap enable
 *   bit  2 (0x0004): AFE     = 1  Access flag enable
 *   bit  5 (0x0020): CFRE    = 1  Context fault report enable (return abort)
 *   bit  7 (0x0080): CFCFG   = 0  MUST remain 0 (Terminate/Abort on fault, NEVER stall!)
 *   bit  8 (0x0100): HUPCF   = 1  Hit under previous context fault
 *   bit 12 (0x1000): ASIDPNE = 1  ASID-defined TLB maintenance
 */
#define PEACH_SMMU_SCTLR_ON         0x00001127u /* M|TRE|AFE|CFRE|HUPCF|ASIDPNE (CFCFG=0: Terminate, NEVER stall) */
#define PEACH_SMMU_SCTLR_REQ        0x00000127u /* M|TRE|AFE|CFRE|HUPCF (SM8850 may keep ASIDPNE=0) */
#define PEACH_SMMU_TZ_BANK          79u
#define PEACH_PT_ALLOC_BYTES        16384u /* 16 KiB kernel page size (XNU arm64 & host fakekernel) */

_Static_assert((PEACH_SMMU_SCTLR_ON & PEACH_SMMU_SCTLR_CFCFG) == 0u,
    "PEACH_SMMU_SCTLR_ON must keep CFCFG (bit 7) == 0 (Terminate/Abort, NEVER stall)");

/* 4 KiB VMSAv8-64 Stage-1 descriptors (39-bit VA, MAIR0 idx 0 = 0x44 Normal-NC Outer-Shareable) */
#define PEACH_PTE_PA_MASK           0x0000fffffffff000ULL
#define PEACH_PTE_TABLE             0x3ULL
#define PEACH_PTE_NC_OS             (0x3ULL | (0ULL << 2) | (1ULL << 6) | (2ULL << 8) | (1ULL << 10) | (1ULL << 11))

/* 32-bit IOVA arena [0x20000000..0x2fffffff] = 256 MiB -> 128 L3 tables (2 MiB each) */
#define PEACH_IOVA_START             0x20000000u
#define PEACH_IOVA_SIZE             0x10000000u
#define PEACH_IOVA_END              (PEACH_IOVA_START + PEACH_IOVA_SIZE)
#define PEACH_L2_BASE_IDX           (PEACH_IOVA_START >> 21) /* 256 */
#define PEACH_L3_SLOTS              (PEACH_IOVA_SIZE >> 21) /* 128 */
#define PEACH_MIN_DMA_ALIGN         4096u
#define PEACH_MAX_DMA_ALIGN         (2u * 1024u * 1024u)
#define PEACH_MAX_DMA_ALLOCS        512u

/* PCI config space offsets */
#define PEACH_PCI_COMMAND           0x04u
#define PEACH_PCI_CMD_MEM           (1u << 1)
#define PEACH_PCI_CMD_BME           (1u << 2)
#define PEACH_PCI_CMD_INTX_DIS      (1u << 10)
#define PEACH_MSI_CTL_EN            0x0001u
#define PEACH_MSI_CTL_MME_MASK      0x0070u
#define PEACH_MSI_CTL_64BIT         0x0080u
#define PEACH_MSI_CTL_MASK          0x0100u
#define PEACH_MSI_DATA_BASE         0x4d40u /* aligned to 32 vectors: vec 0=0x4d40, vec 1=0x4d41, vec 2=0x4d42 */
#define PEACH_MSI_SINK_FILL         0xa5a5a5a5u

/* WCN7861 (0x110e) BAR0 512 KiB sliding window & pre-MHI chip reset registers */
#define PEACH_WINDOW_REG            0x3278u
#define PEACH_WINDOW_ENABLE         0x40000000u
#define PEACH_WINDOW_SHIFT          19u
#define PEACH_WINDOW_MASK           0x3fu
#define PEACH_WINDOW_START          0x80000u
#define PEACH_WINDOW_OFFSET         0x7ffffu

#define PEACH_CHIP_PARF_LTSSM       0x01e081b0u
#define PEACH_CHIP_PARF_LTSSM_VAL   0x00000111u
#define PEACH_CHIP_GCC_HOT_RESET    0x01e65304u /* 0x110e-specific (NOT WCN7850 0x1e40304) */
#define PEACH_CHIP_GCC_HOT_BIT      0x00000010u
#define PEACH_CHIP_PCIE_INT_CLEAR   0x01e08228u
#define PEACH_CHIP_QFPROM_PWR_CTRL  0x01f8031cu
#define PEACH_CHIP_QFPROM_VDD4BLOW  0x00000004u
#define PEACH_CHIP_Q6_COOKIE        0x01f80500u
#define PEACH_CHIP_WLAON_WARM_SW    0x01f80504u
#define PEACH_CHIP_WLAON_RST_CAUSE  0x01f8060cu
#define PEACH_CHIP_TCSR_SOC_HW_VER  0x01b00000u
#define PEACH_SOC_GLOBAL_RESET      0x3008u
#define PEACH_SOC_GLOBAL_RESET_BIT  0x00000001u

/* WCN7861 (17cb:110e) 2-layer PCIE_SOC_WAKE registers (ColorOS hif_force_wake_request / hif_soc_wake_request) */
#define PCIE_SOC_WAKE_PCIE_LOCAL_REG 0x3004u     /* BAR0 + 0x3004 */
#define PCIE_SOC_WAKE_ACK_CHIP_REG   0x01e04040u /* expected value == 2 */
#define PCIE_SOC_WAKE_ACK_VAL        2u

/* MHI registers (BAR0 relative) */
#define MHI_REG_REGLEN              0x00u
#define MHI_REG_VER                 0x08u
#define MHI_REG_CFG                 0x10u
#define MHI_REG_CHDBOFF             0x18u
#define MHI_REG_ERDBOFF             0x20u
#define MHI_REG_BHIOFF              0x28u
#define MHI_REG_BHIEOFF             0x2cu
#define MHI_REG_CTRL                0x38u
#define MHI_REG_STATUS              0x48u
#define MHI_REG_CCABAP_LO           0x58u
#define MHI_REG_ECABAP_LO           0x60u
#define MHI_REG_CRCBAP_LO           0x68u
#define MHI_REG_CRDB_LO             0x70u
#define MHI_REG_CTRLBASE_LO         0x80u
#define MHI_REG_CTRLLIMIT_LO        0x88u
#define MHI_REG_DATABASE_LO         0x98u
#define MHI_REG_DATALIMIT_LO        0xa0u

#define MHI_CTRL_RESET              (1u << 1)
#define MHI_CTRL_STATE_SHIFT        8u
#define MHI_STATUS_READY            (1u << 0)
#define MHI_STATUS_SYS_ERR          (1u << 2)
#define MHI_STATUS_STATE_SHIFT      8u

/* BHI offsets (relative to BAR0 + bhioff) */
#define BHI_OFF_IMGADDR_LO          0x08u
#define BHI_OFF_IMGADDR_HI          0x0cu
#define BHI_OFF_IMGSIZE             0x10u
#define BHI_OFF_IMGTXDB             0x18u
#define BHI_OFF_INTVEC              0x20u
#define BHI_OFF_EXECENV             0x28u
#define BHI_OFF_STATUS              0x2cu
#define BHI_OFF_ERRCODE             0x30u
#define BHI_OFF_ERRDBG1             0x34u
#define BHI_OFF_ERRDBG2             0x38u
#define BHI_OFF_ERRDBG3             0x3cu

/* BHIe offsets (relative to BAR0 + bhieoff) */
#define BHIE_OFF_TXVECADDR_LO       0x2cu
#define BHIE_OFF_TXVECADDR_HI       0x30u
#define BHIE_OFF_TXVECSIZE          0x34u
#define BHIE_OFF_TXVECDB            0x3cu
#define BHIE_OFF_TXVECSTATUS        0x44u
#define BHIE_OFF_RXVECADDR_LO       0x60u
#define BHIE_OFF_RXVECADDR_HI       0x64u
#define BHIE_OFF_RXVECSIZE          0x68u
#define BHIE_OFF_RXVECDB            0x70u
#define BHIE_OFF_RXVECSTATUS        0x78u

#define MHI_SEQ_MASK                0x3fffffffu
#define MHI_XFER_SUCCESS            2u
#define MHI_XFER_ERROR              3u

/* MHI execution environments (true Qualcomm enum mhi_ee_type) */
#define MHI_EE_PBL                  0u
#define MHI_EE_SBL                  1u
#define MHI_EE_AMSS                 2u
#define MHI_EE_RDDM                 3u
#define MHI_EE_WFW                  4u
#define MHI_EE_PTHRU                5u
#define MHI_EE_EDL                  6u
#define MHI_EE_FP                   7u

/* MHI states */
#define MHI_STATE_RESET             0u
#define MHI_STATE_READY             1u
#define MHI_STATE_M0                2u
#define MHI_STATE_M1                3u
#define MHI_STATE_M2                4u
#define MHI_STATE_M3                5u
#define MHI_STATE_BHI               7u
#define MHI_STATE_SYS_ERR           0xffu

/* MHI context, ring, command, and event definitions (MHI v1.0 / WifiHw.h) */
#define MHI_HOST_LIMIT              ((1ULL << 36) - 1ULL)
#define MHI_CTX_BLOCK_SIZE          0x8000u /* 32 KiB */
#define MHI_CCABAP_OFF              0x0000u /* 128 * 44 = 5632 B */
#define MHI_ECABAP_OFF              0x2000u /*   2 * 44 =   88 B */
#define MHI_CRCBAP_OFF              0x3000u /*   1 * 44 =   44 B */
#define MHI_CR_RING_OFF             0x4000u /*   8 * 16 =  128 B (128 B aligned) */
#define MHI_ER0_RING_OFF            0x4200u /*  32 * 16 =  512 B (512 B aligned) */
#define MHI_ER1_RING_OFF            0x5000u /* 256 * 16 = 4096 B (4 KiB aligned) */
#define MHI_TR20_RING_OFF           0x6000u /*  64 * 16 = 1024 B (1 KiB aligned) */
#define MHI_TR21_RING_OFF           0x6400u /*  64 * 16 = 1024 B (1 KiB aligned) */

#define MHI_NUM_CHANNELS            128u
#define MHI_NUM_EVENT_RINGS         2u
#define MHI_CR_ELEMS                8u
#define MHI_ER0_ELEMS               32u
#define MHI_ER1_ELEMS               256u
#define MHI_IPCR_ELEMS              64u
#define MHI_IPCR_RX_BUFS            (MHI_IPCR_ELEMS - 1u) /* 63 */
#define MHI_IPCR_TX_BUFS            4u
#define MHI_IPCR_BUF_BYTES          8192u
#define MHI_ELEM_SIZE               16u
#define MHI_CTX_STRIDE              44u

#define MHI_CHAN_IPCR_OUT           20u
#define MHI_CHAN_IPCR_IN            21u
#define MHI_CHAN_DEV_WAKE           127u

#define MHI_CHAN_STATE_DISABLED     0u
#define MHI_CHAN_STATE_ENABLED      1u
#define MHI_CHAN_BURST_DISABLE      (2u << 8)
#define MHI_CHAN_TYPE_OUTBOUND      1u
#define MHI_CHAN_TYPE_INBOUND       2u
#define MHI_ER_TYPE_VALID           1u

#define MHI_PKT_TYPE_TRANSFER       2u
#define MHI_CMD_RESET_CHAN          16u
#define MHI_CMD_STOP_CHAN           17u
#define MHI_CMD_START_CHAN          18u /* MHI v1.0 spec + WifiHw.h:394 */
#define MHI_TRE_IEOT                (1u << 9)

#define MHI_EV_TYPE_STATE_CHANGE    0x20u
#define MHI_EV_TYPE_CMD_COMPLETION  0x21u
#define MHI_EV_TYPE_TX_EVENT        0x22u
#define MHI_EV_TYPE_EE_CHANGE       0x40u

#define MHI_EV_CODE_SUCCESS         1u
#define MHI_EV_CODE_EOT             2u
#define MHI_EV_CODE_OVERFLOW        3u
#define MHI_EV_CODE_EOB             4u
#define MHI_EV_CODE_OOB             5u
#define MHI_EV_CODE_DB_MODE         6u

#define PEACH_SBL_BYTES             0x80000u /* 512 KiB */
#define PEACH_BHIE_SEG_BYTES        0x80000u /* 512 KiB */
#define PEACH_BHIE_MAX_SEGS         32u
#define PEACH_FW_MAX_BYTES          (16u * 1024u * 1024u)
#define PEACH_RDDM_SEG_BYTES        (512u * 1024u)
#define PEACH_RDDM_NUM_SEGS         15u /* 0x780000 = 7.5 MiB (matches phone.dts qcom,wlan-ramdump-dynamic) */
#define PEACH_RDDM_MAX_SEGS         16u

/* ---- packed MHI specification structures ---------------------------------------------------------- */

struct __attribute__((packed)) mhi_chan_ctxt {
	uint32_t chcfg;
	uint32_t chtype;
	uint32_t erindex;
	uint64_t rbase;
	uint64_t rlen;
	uint64_t rp;
	uint64_t wp;
};

struct __attribute__((packed)) mhi_event_ctxt {
	uint32_t intmod;
	uint32_t ertype;
	uint32_t msivec;
	uint64_t rbase;
	uint64_t rlen;
	uint64_t rp;
	uint64_t wp;
};

struct __attribute__((packed)) mhi_cmd_ctxt {
	uint32_t reserved0;
	uint32_t reserved1;
	uint32_t reserved2;
	uint64_t rbase;
	uint64_t rlen;
	uint64_t rp;
	uint64_t wp;
};

struct __attribute__((packed)) mhi_ring_elem {
	uint64_t ptr;
	uint32_t dword0;
	uint32_t dword1;
};

struct __attribute__((packed)) mhi_bhie_vec {
	uint64_t addr;
	uint64_t size;
};

_Static_assert(sizeof(struct mhi_chan_ctxt) == 44, "mhi_chan_ctxt must be 44 bytes");
_Static_assert(sizeof(struct mhi_event_ctxt) == 44, "mhi_event_ctxt must be 44 bytes");
_Static_assert(sizeof(struct mhi_cmd_ctxt) == 44, "mhi_cmd_ctxt must be 44 bytes");
_Static_assert(sizeof(struct mhi_ring_elem) == 16, "mhi_ring_elem must be 16 bytes");
_Static_assert(sizeof(struct mhi_bhie_vec) == 16, "mhi_bhie_vec must be 16 bytes");

/* ---- driver state --------------------------------------------------------------------------------- */

struct peach_dma_rec {
	vm_offset_t va;
	vm_offset_t uncached_va;
	uint32_t    size;
	uint32_t    iova;
};

struct peach_chan_ring {
	uint8_t  *va;
	uint8_t  *ctx;
	uint32_t  iova;
	uint32_t  chan;
	uint32_t  elems;
	uint32_t  wp;
	uint32_t  rp;
	int8_t    slot[MHI_IPCR_ELEMS];
};

struct peach_ipcr_buf {
	uint8_t  *va;
	uint32_t  iova;
	uint32_t  cap;
	bool      busy;
};

struct peach_rx_ready {
	uint8_t   slot;
	uint16_t  len;
};

static struct {
	struct hakios_pcie_ep ep;
	volatile bool         ep_quiesced;
	volatile bool         smmu_quiesced;
	bool                  started;
	bool                  dead;
	bool                  dead_logged;
	bool                  dev_wake_on;
	bool                  soc_wake_held;
	bool                  soc_wake_acked;
	bool                  ipcr_ready;
	bool                  msi_enabled;

	/* Refcounted ASPM L1 / MHI M0/M2 wake management & telemetry */
	int32_t               wake_refcnt;
	volatile bool         wake_held;
	volatile bool         force_wake_pinned;
	uint64_t              last_activity_us;
	uint64_t              stat_l1_exits;
	uint64_t              stat_wake_cycles;
	uint64_t              stat_idle_releases;
	uint64_t              stat_l1_samples;
	uint64_t              stat_zero_mmio_polls;

	/* apps_smmu state */
	bool                  smmu_active;
	bool                  smmu_mapped;
	vm_offset_t           smmu_map_base;
	vm_size_t             smmu_map_size;
	vm_offset_t           smmu_gr0;
	vm_offset_t           smmu_gr1;
	vm_offset_t           smmu_cb_va;
	uint32_t              smmu_page_size;
	uint32_t              smmu_num_pages;
	uint32_t              smmu_pa_bits;
	uint32_t              smmu_smr_idx;
	uint32_t              smmu_cb;
	uint32_t              old_smr;
	uint32_t              old_s2cr;
	uint32_t              old_sctlr;
	uint32_t              old_cba2r;
	uint32_t              old_cbar;

	/* 3-level Stage-1 page tables */
	vm_offset_t           pt_l1_va;
	vm_offset_t           pt_l2_va;
	vm_offset_t           pt_l3_va[PEACH_L3_SLOTS];

	/* 32-bit IOVA bump allocator & tracked DMA slabs */
	uint32_t              iova_cursor;
	struct peach_dma_rec  allocs[PEACH_MAX_DMA_ALLOCS];
	uint32_t              alloc_count;

	/* BAR0 sliding window readback warning state */
	bool                  win_warned;

	/* MSI sink & MHI context/ring memory */
	void                 *msi_va;
	uint32_t              msi_iova;
	uint8_t              *mhi_va;
	uint32_t              mhi_iova;
	uint32_t              chdb_off;
	uint32_t              erdb_off;

	/* Event ring tracking */
	uint8_t              *er_va[MHI_NUM_EVENT_RINGS];
	uint32_t              er_iova[MHI_NUM_EVENT_RINGS];
	uint32_t              er_elems[MHI_NUM_EVENT_RINGS];
	uint64_t              er_acked[MHI_NUM_EVENT_RINGS];

	/* Command & IPCR rings */
	struct peach_chan_ring cmd;
	struct peach_chan_ring ch_out;
	struct peach_chan_ring ch_in;
	uint64_t              cmd_pending_iova;
	uint32_t              cmd_pending_chan;
	bool                  cmd_done;
	uint32_t              cmd_code;
	bool                  cmd_mismatch_logged;

	struct peach_ipcr_buf rx_bufs[MHI_IPCR_RX_BUFS];
	struct peach_ipcr_buf tx_bufs[MHI_IPCR_TX_BUFS];

	/* FIFO of completed RX packets (prevents ER[1] drops during ipcr_send) */
	struct peach_rx_ready rx_q[MHI_IPCR_ELEMS];
	uint32_t              rx_q_head;
	uint32_t              rx_q_tail;

	uint32_t              seq;

	/* BHIe RXVEC crash dump (RDDM) */
	uint8_t              *rddm_segs[PEACH_RDDM_MAX_SEGS];
	uint32_t              rddm_seg_iova[PEACH_RDDM_MAX_SEGS];
	void                 *rddm_vec_va;
	uint32_t              rddm_vec_iova;
	uint32_t              rddm_num_segs;
	uint32_t              rddm_seq;
	bool                  rddm_armed;
	bool                  rddm_dumped;
} g_peach;

static uint32_t
peach_sysctl_wake_held(void)
{
	return __atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE) ? 1u : 0u;
}

static int
sysctl_peach_wake_held SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	uint32_t v = peach_sysctl_wake_held();
	return SYSCTL_OUT(req, &v, sizeof(v));
}

SYSCTL_NODE(_hw, OID_AUTO, peach, CTLFLAG_RD | CTLFLAG_LOCKED, 0, "WCN7861 PCIe/MHI power management telemetry");
SYSCTL_QUAD(_hw_peach, OID_AUTO, l1_exits, CTLFLAG_RD | CTLFLAG_LOCKED, &g_peach.stat_l1_exits,
    "PCIe0 L1/L1SS to L0 exits triggered by MHI");
SYSCTL_QUAD(_hw_peach, OID_AUTO, wake_cycles, CTLFLAG_RD | CTLFLAG_LOCKED, &g_peach.stat_wake_cycles,
    "MHI M2/L1 to M0/L0 wake transitions");
SYSCTL_QUAD(_hw_peach, OID_AUTO, idle_releases, CTLFLAG_RD | CTLFLAG_LOCKED, &g_peach.stat_idle_releases,
    "MHI idle hysteresis releases to L1/M2");
SYSCTL_QUAD(_hw_peach, OID_AUTO, l1_samples, CTLFLAG_RD | CTLFLAG_LOCKED, &g_peach.stat_l1_samples,
    "PCIe0 LTSSM samples observed in L1/L1SS");
SYSCTL_QUAD(_hw_peach, OID_AUTO, zero_mmio_polls, CTLFLAG_RD | CTLFLAG_LOCKED, &g_peach.stat_zero_mmio_polls,
    "MHI idle event polls satisfied from host DRAM with zero EP MMIO");
SYSCTL_PROC(_hw_peach, OID_AUTO, wake_held, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_peach_wake_held, "IU", "1 while MHI SOC_WAKE/DEV_WAKE holds link in M0/L0");

/* ---- low-level MMIO & unaligned-safe LE helpers --------------------------------------------------- */

static inline uint32_t
mmio_rd(vm_offset_t addr)
{
	return rd(addr);
}

static inline void
mmio_wr(vm_offset_t addr, uint32_t val)
{
	wr(addr, val);
	hakios_barrier();
}

static inline uint32_t
bar0_rd32(uint32_t off)
{
	return mmio_rd((vm_offset_t)(g_peach.ep.bar0 + off));
}

static inline void
bar0_wr32(uint32_t off, uint32_t val)
{
	mmio_wr((vm_offset_t)(g_peach.ep.bar0 + off), val);
}

static inline void
bar0_wr64(uint32_t off_lo, uint64_t val)
{
	bar0_wr32(off_lo, (uint32_t)val);
	bar0_wr32(off_lo + 4u, (uint32_t)(val >> 32));
}

static bool
peach_link_is_l0(uint32_t *dbg0_out)
{
	uint32_t v;

	if (g_peach.ep.dbi_debug0 == NULL) {
		return true;
	}
	v = mmio_rd((vm_offset_t)g_peach.ep.dbi_debug0);
	if (dbg0_out != NULL) {
		*dbg0_out = v;
	}
	return (v & 0x3fu) == 0x11u;
}

static inline bool
peach_ltssm_is_l1(uint32_t state)
{
	return state == PEACH_LTSSM_L1_IDLE ||
	       state == PEACH_LTSSM_L1_ENTRY ||
	       state == PEACH_LTSSM_L1_SUBSTATE;
}

static bool
peach_ltssm_is_transient(uint32_t state)
{
	/*
	 * Transient DW PCIe LTSSM states that can recover back to L0 (0x11):
	 *   0x07..0x0c: Configuration (S_CFG_LINKWD_START..S_CFG_IDLE)
	 *   0x0d..0x10: Recovery (RCVRY_LOCK, RCVRY_SPEED, RCVRY_RCVRCFG, RCVRY_IDLE)
	 *   0x12..0x15: PM low-power states (L0s, L123_SEND_EIDLE, L1_IDLE, L1_ENTRY)
	 *   0x1b:       L1_SUBSTATE / L1_EXIT
	 *   0x20..0x23: Recovery.Equalization
	 * Hard link-down states (DETECT 0x00..0x01, POLLING 0x02..0x06, DISABLED 0x17..0x19,
	 * or 0x3f from 0xffffffff) return false immediately without spinning.
	 */
	return (state >= 0x07u && state <= 0x10u) ||
	       (state >= 0x12u && state <= 0x15u) ||
	       state == PEACH_LTSSM_L1_SUBSTATE ||
	       (state >= 0x20u && state <= 0x23u);
}

static bool
peach_wait_link_l0(uint32_t *dbg0_out, uint32_t max_us)
{
	uint32_t dbg0 = PEACH_LTSSM_L0;

	if (peach_link_is_l0(&dbg0)) {
		if (dbg0_out != NULL) {
			*dbg0_out = dbg0;
		}
		return true;
	}
	if (peach_ltssm_is_l1(dbg0 & 0x3fu)) {
		__atomic_fetch_add(&g_peach.stat_l1_samples, 1ULL, __ATOMIC_RELAXED);
		if (pcie0_aspm_mode() > 0u) {
			/*
			 * Healthy ASPM L1/L1SS (0x14/0x15/0x1b): assert PARF_PM_CTRL_REQ_NOT_ENTR_L1
			 * via pcie0_request_exit_l1() and poll DEBUG0 up to 5 ms until L0 (0x11).
			 * Perform one benign BAR0 read if still in L1 to nudge downstream L1 exit.
			 * NEVER call peach_mark_dead() on healthy L1!
			 */
			if (pcie0_request_exit_l1() || peach_link_is_l0(&dbg0)) {
				__atomic_fetch_add(&g_peach.stat_l1_exits, 1ULL, __ATOMIC_RELAXED);
				if (dbg0_out != NULL) {
					*dbg0_out = dbg0;
				}
				return true;
			}
			if (peach_ltssm_is_l1(dbg0 & 0x3fu) && g_peach.ep.bar0 != NULL) {
				(void)bar0_rd32(MHI_REG_STATUS);
				for (uint32_t waited = 0u; waited < PEACH_MHI_L1_EXIT_MAX_US; waited += 50u) {
					if (peach_link_is_l0(&dbg0)) {
						__atomic_fetch_add(&g_peach.stat_l1_exits, 1ULL, __ATOMIC_RELAXED);
						if (dbg0_out != NULL) {
							*dbg0_out = dbg0;
						}
						return true;
					}
					if (!peach_ltssm_is_transient(dbg0 & 0x3fu)) {
						break;
					}
					spin_us(50);
				}
			}
			if (dbg0_out != NULL) {
				*dbg0_out = dbg0;
			}
			return false;
		}
	}
	if (max_us == 0u || !peach_ltssm_is_transient(dbg0 & 0x3fu)) {
		if (dbg0_out != NULL) {
			*dbg0_out = dbg0;
		}
		return false;
	}
	for (uint32_t waited = 0u; waited < max_us; ) {
		uint32_t step = (max_us - waited) < 100u ? (max_us - waited) : 100u;
		spin_us(step);
		waited += step;
		if (peach_link_is_l0(&dbg0)) {
			if (dbg0_out != NULL) {
				*dbg0_out = dbg0;
			}
			return true;
		}
		if (peach_ltssm_is_l1(dbg0 & 0x3fu) && pcie0_aspm_mode() > 0u) {
			__atomic_fetch_add(&g_peach.stat_l1_samples, 1ULL, __ATOMIC_RELAXED);
			if (pcie0_request_exit_l1() || peach_link_is_l0(&dbg0)) {
				__atomic_fetch_add(&g_peach.stat_l1_exits, 1ULL, __ATOMIC_RELAXED);
				if (dbg0_out != NULL) {
					*dbg0_out = dbg0;
				}
				return true;
			}
		}
		if (!peach_ltssm_is_transient(dbg0 & 0x3fu)) {
			break;
		}
	}
	if (dbg0_out != NULL) {
		*dbg0_out = dbg0;
	}
	return false;
}

/* MHI doorbells latch on the LOW word write: always write HIGH word first! */
static inline bool
mhi_doorbell64(uint32_t off_lo, uint64_t val)
{
	uint32_t dbg0 = PEACH_LTSSM_L0;

	if (!peach_wait_link_l0(&dbg0, 25000u)) {
		if (!peach_ltssm_is_l1(dbg0 & 0x3fu)) {
			g_peach.dead = true;
		}
		return false;
	}
	bar0_wr32(off_lo + 4u, (uint32_t)(val >> 32));
	bar0_wr32(off_lo, (uint32_t)val);
	return true;
}

static inline uint32_t
cfg_rd32(uint32_t off)
{
	return mmio_rd((vm_offset_t)(g_peach.ep.cfg0 + off));
}

static inline void
cfg_wr32(uint32_t off, uint32_t val)
{
	mmio_wr((vm_offset_t)(g_peach.ep.cfg0 + off), val);
}

static inline uint32_t
le32_get(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void
le32_put(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
	p[2] = (uint8_t)((v >> 16) & 0xffu);
	p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static inline uint64_t
le64_get(const uint8_t *p)
{
	return (uint64_t)le32_get(p) | ((uint64_t)le32_get(p + 4) << 32);
}

static inline void
le64_put(uint8_t *p, uint64_t v)
{
	le32_put(p, (uint32_t)(v & 0xffffffffu));
	le32_put(p + 4, (uint32_t)(v >> 32));
}

/* ---- pure testable helpers ------------------------------------------------------------------------ */

static uint32_t
peach_pow2_align(uint32_t size)
{
	uint32_t a = PEACH_MIN_DMA_ALIGN;

	while (a < size && a < PEACH_MAX_DMA_ALIGN) {
		a <<= 1;
	}
	return a;
}

static uint32_t
peach_smmu_pick_free_cb(const bool *used, uint32_t num_cb)
{
	uint32_t tz_bank = num_cb >= 2u ? num_cb - 2u : ~0u;

	for (uint32_t cb = 0; cb < num_cb; cb++) {
		if (cb == PEACH_SMMU_TZ_BANK || cb == tz_bank) {
			continue;
		}
		if (!used[cb]) {
			return cb;
		}
	}
	return ~0u;
}

static inline uint64_t
peach_smmu_pte_table(uint64_t pa)
{
	return (pa & PEACH_PTE_PA_MASK) | PEACH_PTE_TABLE;
}

static inline uint64_t
peach_smmu_pte_leaf(uint64_t pa)
{
	return (pa & PEACH_PTE_PA_MASK) | PEACH_PTE_NC_OS;
}

static __unused uint64_t
peach_smmu_translate(uint32_t iova)
{
	uint64_t *l1, *l2, *l3;
	uint32_t l1_idx, l2_idx, l3_idx;

	if (g_peach.pt_l1_va == 0 || g_peach.pt_l2_va == 0) {
		return 0;
	}
	if (iova < PEACH_IOVA_START || iova >= PEACH_IOVA_END) {
		return 0;
	}
	l1 = (uint64_t *)g_peach.pt_l1_va;
	l1_idx = (iova >> 30) & 0x1ffu;
	if ((l1[l1_idx] & 3ULL) != PEACH_PTE_TABLE) {
		return 0;
	}
	l2 = (uint64_t *)g_peach.pt_l2_va;
	l2_idx = (iova >> 21) & 0x1ffu;
	if ((l2[l2_idx] & 3ULL) != PEACH_PTE_TABLE) {
		return 0;
	}
	uint32_t slot = l2_idx - PEACH_L2_BASE_IDX;
	if (slot >= PEACH_L3_SLOTS || g_peach.pt_l3_va[slot] == 0) {
		return 0;
	}
	l3 = (uint64_t *)g_peach.pt_l3_va[slot];
	l3_idx = (iova >> 12) & 0x1ffu;
	if ((l3[l3_idx] & 3ULL) != 0x3ULL) {
		return 0;
	}
	return (l3[l3_idx] & PEACH_PTE_PA_MASK) | (uint64_t)(iova & 0xfffu);
}

static bool
peach_split_elf_check(const uint8_t *fw, uint64_t fw_size,
    uint32_t *sbl_bytes_out, uint32_t *amss_off_out, uint32_t *amss_bytes_out, uint32_t *num_segs_out)
{
	uint32_t amss_bytes, segs;

	if (fw == NULL || fw_size <= PEACH_SBL_BYTES || fw_size > PEACH_FW_MAX_BYTES) {
		return false;
	}
	if (memcmp(fw, "\x7f" "ELF", 4) != 0) {
		return false;
	}
	if (memcmp(fw + PEACH_SBL_BYTES, "\x7f" "ELF", 4) != 0) {
		return false;
	}
	amss_bytes = (uint32_t)(fw_size - PEACH_SBL_BYTES);
	segs = (amss_bytes + PEACH_BHIE_SEG_BYTES - 1u) / PEACH_BHIE_SEG_BYTES;
	if (segs == 0u || segs > PEACH_BHIE_MAX_SEGS) {
		return false;
	}
	if (sbl_bytes_out != NULL) {
		*sbl_bytes_out = PEACH_SBL_BYTES;
	}
	if (amss_off_out != NULL) {
		*amss_off_out = PEACH_SBL_BYTES;
	}
	if (amss_bytes_out != NULL) {
		*amss_bytes_out = amss_bytes;
	}
	if (num_segs_out != NULL) {
		*num_segs_out = segs;
	}
	return true;
}

static const char *
peach_ee_name(uint32_t ee)
{
	switch (ee) {
	case MHI_EE_PBL:   return "PBL";
	case MHI_EE_SBL:   return "SBL";
	case MHI_EE_AMSS:  return "AMSS";
	case MHI_EE_RDDM:  return "RDDM";
	case MHI_EE_WFW:   return "WFW";
	case MHI_EE_PTHRU: return "PTHRU";
	case MHI_EE_EDL:   return "EDL";
	case MHI_EE_FP:    return "FP";
	default:           return "UNKNOWN";
	}
}

static const char *
peach_state_name(uint32_t st)
{
	switch (st) {
	case MHI_STATE_RESET:   return "RESET";
	case MHI_STATE_READY:   return "READY";
	case MHI_STATE_M0:      return "M0";
	case MHI_STATE_M1:      return "M1";
	case MHI_STATE_M2:      return "M2";
	case MHI_STATE_M3:      return "M3";
	case MHI_STATE_BHI:     return "BHI";
	case MHI_STATE_SYS_ERR: return "SYS_ERR";
	default:                return "UNKNOWN";
	}
}

/* ---- WCN7861 (0x110e) BAR0 sliding window (0x3278) ------------------------------------------------ */

static void
peach_window_invalidate(void)
{
	g_peach.win_warned = false;
}

static uint32_t
peach_window_select(uint32_t off)
{
	uint32_t win, want, got;

	if (off < PEACH_WINDOW_START) {
		return off;
	}
	win = (off >> PEACH_WINDOW_SHIFT) & PEACH_WINDOW_MASK;
	want = PEACH_WINDOW_ENABLE | win;
	bar0_wr32(PEACH_WINDOW_REG, want);
	got = bar0_rd32(PEACH_WINDOW_REG); /* posted-write flush + readback verify */
	if (got != want) {
		uint32_t first = got;
		bar0_wr32(PEACH_WINDOW_REG, want);
		got = bar0_rd32(PEACH_WINDOW_REG);
		if (!g_peach.win_warned) {
			g_peach.win_warned = true;
			hakios_pcie_say("peach_mhi: BAR0 0x3278 window readback mismatch (want=%#x got=%#x retry=%#x off=%#x)\n",
			    want, first, got, off);
		}
	}
	return PEACH_WINDOW_START + (off & PEACH_WINDOW_OFFSET);
}

static uint32_t
peach_chip_rd32(uint32_t off)
{
	return bar0_rd32(peach_window_select(off));
}

static void
peach_chip_wr32(uint32_t off, uint32_t val)
{
	bar0_wr32(peach_window_select(off), val);
}

uint32_t
peach_mhi_bar0_rd32(uint32_t off)
{
	uint32_t val;

	if (g_peach.ep.bar0 == NULL || g_peach.dead) {
		return 0xffffffffu;
	}
	if (pcie0_aspm_mode() > 0u) {
		if (!peach_mhi_wake_sync()) {
			return 0xffffffffu;
		}
		val = bar0_rd32(off);
		peach_mhi_wake_put();
		return val;
	}
	if (!peach_wait_link_l0(NULL, 5000u)) {
		return 0xffffffffu;
	}
	return bar0_rd32(off);
}

void
peach_mhi_bar0_wr32(uint32_t off, uint32_t val)
{
	if (g_peach.ep.bar0 == NULL || g_peach.dead) {
		return;
	}
	if (pcie0_aspm_mode() > 0u) {
		if (!peach_mhi_wake_sync()) {
			return;
		}
		bar0_wr32(off, val);
		peach_mhi_wake_put();
		return;
	}
	if (!peach_wait_link_l0(NULL, 5000u)) {
		return;
	}
	bar0_wr32(off, val);
}

uint32_t
peach_mhi_chip_rd32(uint32_t off)
{
	uint32_t val;

	if (g_peach.ep.bar0 == NULL || g_peach.dead) {
		return 0xffffffffu;
	}
	if (pcie0_aspm_mode() > 0u) {
		if (!peach_mhi_wake_sync()) {
			return 0xffffffffu;
		}
		val = peach_chip_rd32(off);
		peach_mhi_wake_put();
		return val;
	}
	if (!peach_wait_link_l0(NULL, 25000u)) {
		return 0xffffffffu;
	}
	return peach_chip_rd32(off);
}

void
peach_mhi_chip_wr32(uint32_t off, uint32_t val)
{
	if (g_peach.ep.bar0 == NULL || g_peach.dead) {
		return;
	}
	if (pcie0_aspm_mode() > 0u) {
		if (!peach_mhi_wake_sync()) {
			return;
		}
		peach_chip_wr32(off, val);
		peach_mhi_wake_put();
		return;
	}
	if (!peach_wait_link_l0(NULL, 25000u)) {
		return;
	}
	peach_chip_wr32(off, val);
}

/* ---- apps_smmu Stage-1 management & scattered 4 KiB IOVA allocator -------------------------------- */

static bool
peach_smmu_cb_tlbi(bool spin_only)
{
	if (g_peach.smmu_cb_va == 0) {
		return false;
	}
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TLBIASID, g_peach.smmu_cb);
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TLBSYNC, 1u);
	for (unsigned i = 0; i < 1000u; i++) {
		if ((mmio_rd(g_peach.smmu_cb_va + SMMU_CB_TLBSTATUS) & 1u) == 0u) {
			return true;
		}
		if (spin_only) {
			spin_us(10);
		} else {
			sleep_us(10);
		}
	}
	return (mmio_rd(g_peach.smmu_cb_va + SMMU_CB_TLBSTATUS) & 1u) == 0u;
}

static uint32_t
peach_smmu_dump_faults(const char *tag)
{
	uint32_t fsr, far_lo, far_hi, fsynr0, gfsr, gfsynr1;

	if (!g_peach.smmu_active || g_peach.smmu_cb_va == 0 || g_peach.smmu_gr0 == 0) {
		return 0u;
	}
	fsr = mmio_rd(g_peach.smmu_cb_va + SMMU_CB_FSR);
	far_lo = mmio_rd(g_peach.smmu_cb_va + SMMU_CB_FAR);
	far_hi = mmio_rd(g_peach.smmu_cb_va + SMMU_CB_FAR + 4u);
	fsynr0 = mmio_rd(g_peach.smmu_cb_va + SMMU_CB_FSYNR0);
	gfsr = mmio_rd(g_peach.smmu_gr0 + SMMU_SGFSR);
	gfsynr1 = mmio_rd(g_peach.smmu_gr0 + SMMU_SGFSYNR1);
	if ((fsr & SMMU_FSR_ALL) != 0u || gfsr != 0u) {
		hakios_pcie_say("peach_mhi: SMMU FAULT (%s): cb=%u FSR=%#x FAR=%#llx FSYNR0=%#x SGFSR=%#x SGFSYNR1=%#x\n",
		    tag, g_peach.smmu_cb, fsr, ((uint64_t)far_hi << 32) | far_lo, fsynr0, gfsr, gfsynr1);
	}
	return fsr;
}

static bool
peach_smmu_init(const struct hakios_pcie_ep *ep)
{
	static const uint32_t pa_bits_table[6] = { 32u, 36u, 40u, 42u, 44u, 48u };
	vm_offset_t probe_va;
	vm_size_t total_size;
	uint32_t scr0, idr0, idr1, idr2, num_smr, num_cb, oas;
	bool used_cb[128] = { false };
	uint32_t smr_idx = ~0u, chosen_cb = ~0u;
	uint32_t tz_bank;
	uint64_t l1_pa, l2_pa, ttbr0;
	uint32_t sctlr_rd, smr_val;
	bool cb_programmed = false;
	bool ok = false;

	lck_mtx_lock(&hakios_smmu_lock);

	/* 16 KiB-aligned probe window to read GR0 ID registers before mapping full SMMU once. */
	probe_va = ml_io_map_unmappable(ep->smmu_phys, 0x4000u, VM_WIMG_IO);
	if (probe_va == 0) {
		hakios_pcie_say("peach_mhi: failed to map apps_smmu probe (%#x)\n", ep->smmu_phys);
		goto out;
	}
	scr0 = mmio_rd(probe_va + SMMU_SCR0);
	idr0 = mmio_rd(probe_va + SMMU_IDR0);
	idr1 = mmio_rd(probe_va + SMMU_IDR1);
	idr2 = mmio_rd(probe_va + SMMU_IDR2);
	ml_io_unmap(probe_va, 0x4000u);

	if ((scr0 & (1u << 3)) != 0u) {
		hakios_pcie_say("peach_mhi: unsupported 16-bit EXID SMMU (SCR0=%#x)\n", scr0);
		goto out;
	}
	if ((idr0 & (1u << 30)) == 0u || (idr2 & (1u << 12)) == 0u) {
		hakios_pcie_say("peach_mhi: SMMU lacks AArch64 Stage-1 4K support (IDR0=%#x IDR2=%#x)\n", idr0, idr2);
		goto out;
	}
	num_smr = idr0 & 0xffu;
	if (num_smr > 128u) {
		num_smr = 128u;
	}
	num_cb = idr1 & 0xffu;
	if (num_cb > 128u) {
		num_cb = 128u;
	}
	g_peach.smmu_page_size = (idr1 >> 31) ? 0x10000u : 0x1000u;
	g_peach.smmu_num_pages = 1u << (((idr1 >> 28) & 7u) + 1u);
	oas = (idr2 >> 4) & 7u;
	if (oas == 0u) {
		oas = idr2 & 7u;
	}
	if (oas == 0u) {
		oas = 1u;
	}
	if (oas > 5u) {
		oas = 5u;
	}
	g_peach.smmu_pa_bits = pa_bits_table[oas];

	/* Map the entire apps_smmu ONCE with 16 KiB-aligned base and size (XNU arm64 PAGE_SIZE = 16 KiB). */
	total_size = (vm_size_t)(g_peach.smmu_num_pages + num_cb) * g_peach.smmu_page_size;
	g_peach.smmu_map_size = (total_size + 0x3fffu) & ~(vm_size_t)0x3fffu;
	g_peach.smmu_map_base = ml_io_map_unmappable(ep->smmu_phys, g_peach.smmu_map_size, VM_WIMG_IO);
	if (g_peach.smmu_map_base == 0) {
		hakios_pcie_say("peach_mhi: failed to map apps_smmu (%#x size %#lx)\n",
		    ep->smmu_phys, (unsigned long)g_peach.smmu_map_size);
		g_peach.smmu_map_size = 0;
		goto out;
	}
	g_peach.smmu_mapped = true;
	g_peach.smmu_gr0 = g_peach.smmu_map_base;
	g_peach.smmu_gr1 = g_peach.smmu_map_base + g_peach.smmu_page_size;

	/* Bottom-up SMR scan: verify no collision for ep->sid and pick first free SMR. */
	for (uint32_t i = 0; i < num_smr; i++) {
		uint32_t smr = mmio_rd(g_peach.smmu_gr0 + SMMU_SMR(i));
		uint32_t s2cr = mmio_rd(g_peach.smmu_gr0 + SMMU_S2CR(i));

		if ((smr & (1u << 31)) != 0u) {
			uint32_t mask = (smr >> 16) & 0x7fffu;

			if (((smr ^ ep->sid) & 0x7fffu & ~mask) == 0u) {
				hakios_pcie_say("peach_mhi: SMR[%u]=%#x already matches SID %#x (S2CR=%#x); refusing collision\n",
				    i, smr, ep->sid, s2cr);
				goto out;
			}
			if (((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) < 128u) {
				used_cb[s2cr & 0xffu] = true;
			}
		} else if (smr_idx == ~0u) {
			smr_idx = i;
			g_peach.old_smr = smr;
			g_peach.old_s2cr = s2cr;
		}
	}
	if (smr_idx == ~0u) {
		hakios_pcie_say("peach_mhi: no free apps_smmu SMR\n");
		goto out;
	}

	/* Bottom-up CB scan: explicitly skip TZ-reserved bank 79 and (num_cb - 2), and any active CB. */
	tz_bank = num_cb >= 2u ? num_cb - 2u : ~0u;
	for (;;) {
		uint32_t cand = peach_smmu_pick_free_cb(used_cb, num_cb);
		vm_offset_t cb_va;
		uint32_t sctlr;

		if (cand == ~0u || cand == PEACH_SMMU_TZ_BANK || cand == tz_bank) {
			break;
		}
		cb_va = g_peach.smmu_map_base + (vm_offset_t)(g_peach.smmu_num_pages + cand) * g_peach.smmu_page_size;
		sctlr = mmio_rd(cb_va + SMMU_CB_SCTLR);
		if ((sctlr & 1u) != 0u) {
			used_cb[cand] = true;
			continue;
		}
		chosen_cb = cand;
		g_peach.smmu_cb_va = cb_va;
		g_peach.old_sctlr = sctlr;
		g_peach.old_cba2r = mmio_rd(g_peach.smmu_gr1 + SMMU_CBA2R(cand));
		g_peach.old_cbar = mmio_rd(g_peach.smmu_gr1 + SMMU_CBAR(cand));
		break;
	}
	if (chosen_cb == ~0u || g_peach.smmu_cb_va == 0) {
		hakios_pcie_say("peach_mhi: no free apps_smmu CB (bank 79 skipped)\n");
		goto out;
	}
	g_peach.smmu_smr_idx = smr_idx;
	g_peach.smmu_cb = chosen_cb;

	/* Allocate L1 and L2 page tables (PEACH_PT_ALLOC_BYTES each; 4 KiB SMMU table at offset 0; L3 allocated lazily). */
	if (kmem_alloc(kernel_map, &g_peach.pt_l1_va, PEACH_PT_ALLOC_BYTES, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS ||
	    kmem_alloc(kernel_map, &g_peach.pt_l2_va, PEACH_PT_ALLOC_BYTES, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		hakios_pcie_say("peach_mhi: failed to allocate L1/L2 page tables\n");
		goto out;
	}
	l1_pa = kvtophys(g_peach.pt_l1_va);
	l2_pa = kvtophys(g_peach.pt_l2_va);
	if (l1_pa == 0 || (l1_pa & 0xfffULL) != 0 || (l1_pa >> g_peach.smmu_pa_bits) != 0 ||
	    l2_pa == 0 || (l2_pa & 0xfffULL) != 0 || (l2_pa >> g_peach.smmu_pa_bits) != 0) {
		hakios_pcie_say("peach_mhi: invalid L1/L2 PA (%#llx, %#llx, pa_bits=%u)\n",
		    (unsigned long long)l1_pa, (unsigned long long)l2_pa, g_peach.smmu_pa_bits);
		goto out;
	}
	((uint64_t *)g_peach.pt_l1_va)[0] = peach_smmu_pte_table(l2_pa);
	hakios_cache_flush(g_peach.pt_l1_va, g_peach.pt_l1_va + 4096u);
	hakios_cache_flush(g_peach.pt_l2_va, g_peach.pt_l2_va + 4096u);

	/* Program AArch64 Stage-1 39-bit / 4 KiB context bank (matching sound.c / fastrpc.c). */
	ttbr0 = (l1_pa & PEACH_PTE_PA_MASK) | ((uint64_t)chosen_cb << 48);
	cb_programmed = true;
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_SCTLR, 0u);
	mmio_wr(g_peach.smmu_gr1 + SMMU_CBA2R(chosen_cb), SMMU_CBA2R_64_BIT);
	mmio_wr(g_peach.smmu_gr1 + SMMU_CBAR(chosen_cb), SMMU_CBAR_STAGE_1);
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TCR2, SMMU_TCR2_PA(oas));
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TCR, SMMU_TCR_39_BITS);
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TTBR0, (uint32_t)ttbr0);
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TTBR0 + 4u, (uint32_t)(ttbr0 >> 32));
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TTBR1, 0u);
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TTBR1 + 4u, 0u);
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_MAIR0, SMMU_MAIR0);
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_MAIR1, 0u);
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_FSR, SMMU_FSR_ALL);

	if (!peach_smmu_cb_tlbi(false)) {
		hakios_pcie_say("peach_mhi: CB %u TLB sync timeout\n", chosen_cb);
		goto out;
	}
	mmio_wr(g_peach.smmu_cb_va + SMMU_CB_SCTLR, PEACH_SMMU_SCTLR_ON);
	sctlr_rd = mmio_rd(g_peach.smmu_cb_va + SMMU_CB_SCTLR);
	if ((sctlr_rd & PEACH_SMMU_SCTLR_REQ) != PEACH_SMMU_SCTLR_REQ ||
	    mmio_rd(g_peach.smmu_cb_va + SMMU_CB_TTBR0) != (uint32_t)ttbr0) {
		hakios_pcie_say("peach_mhi: CB %u readback failed (SCTLR=%#x TTBR0_LO=%#x)\n",
		    chosen_cb, sctlr_rd, mmio_rd(g_peach.smmu_cb_va + SMMU_CB_TTBR0));
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_SCTLR, 0u);
		goto out;
	}

	/* Bind SID -> CB and flush ONLY our CB's ASID (NEVER global TLBIALLNSNH across shared CB0..CB5). */
	smr_val = (1u << 31) | (ep->sid & 0x7fffu);
	mmio_wr(g_peach.smmu_gr0 + SMMU_S2CR(smr_idx), chosen_cb & 0xffu);
	mmio_wr(g_peach.smmu_gr0 + SMMU_SMR(smr_idx), smr_val);
	if (mmio_rd(g_peach.smmu_gr0 + SMMU_SMR(smr_idx)) != smr_val ||
	    (mmio_rd(g_peach.smmu_gr0 + SMMU_S2CR(smr_idx)) & 0x300ffu) != (chosen_cb & 0xffu)) {
		hakios_pcie_say("peach_mhi: SMR[%u]/S2CR readback mismatch\n", smr_idx);
		mmio_wr(g_peach.smmu_gr0 + SMMU_SMR(smr_idx), g_peach.old_smr);
		mmio_wr(g_peach.smmu_gr0 + SMMU_S2CR(smr_idx), g_peach.old_s2cr);
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_SCTLR, 0u);
		goto out;
	}
	if (!peach_smmu_cb_tlbi(false)) {
		hakios_pcie_say("peach_mhi: CB %u post-bind TLB sync timeout\n", chosen_cb);
		mmio_wr(g_peach.smmu_gr0 + SMMU_SMR(smr_idx), g_peach.old_smr);
		mmio_wr(g_peach.smmu_gr0 + SMMU_S2CR(smr_idx), g_peach.old_s2cr);
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_SCTLR, 0u);
		goto out;
	}

	g_peach.smmu_active = true;
	g_peach.iova_cursor = PEACH_IOVA_START;
	ok = true;
	hakios_pcie_say("peach_mhi: apps_smmu active (SMR[%u]=%#x CB=%u OAS=%u/%ub SCTLR=%#x L1=%#llx)\n",
	    smr_idx, smr_val, chosen_cb, oas, g_peach.smmu_pa_bits, sctlr_rd, (unsigned long long)l1_pa);

out:
	if (!ok && cb_programmed) {
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_SCTLR, 0u);
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TTBR0, 0u);
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TTBR0 + 4u, 0u);
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_SCTLR, g_peach.old_sctlr & ~1u);
		mmio_wr(g_peach.smmu_gr1 + SMMU_CBA2R(chosen_cb), g_peach.old_cba2r);
		if (((g_peach.old_cbar >> 16) & 3u) != 0u) {
			mmio_wr(g_peach.smmu_gr1 + SMMU_CBAR(chosen_cb), g_peach.old_cbar);
		}
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	return ok;
}

static bool
peach_smmu_map_range(uint32_t iova, vm_offset_t va, uint32_t map_size)
{
	uint64_t *l2 = (uint64_t *)g_peach.pt_l2_va;
	bool l2_dirty = false;
	uint32_t first_slot = PEACH_L3_SLOTS, last_slot = 0;

	if (l2 == NULL || (iova & 0xfffu) != 0u || (map_size & 0xfffu) != 0u ||
	    iova < PEACH_IOVA_START || map_size > PEACH_IOVA_END - iova) {
		return false;
	}

	for (uint32_t off = 0; off < map_size; off += 4096u) {
		uint32_t cur_iova = iova + off;
		uint32_t l2_idx = (cur_iova >> 21) & 0x1ffu;
		uint32_t l3_idx = (cur_iova >> 12) & 0x1ffu;
		uint32_t slot = l2_idx - PEACH_L2_BASE_IDX;
		uint64_t pa;
		uint64_t *l3;

		if (slot >= PEACH_L3_SLOTS) {
			return false;
		}
		if (g_peach.pt_l3_va[slot] == 0) {
			vm_offset_t l3_va = 0;
			uint64_t l3_pa;

			if (kmem_alloc(kernel_map, &l3_va, PEACH_PT_ALLOC_BYTES, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
			    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
				hakios_pcie_say("peach_mhi: failed to allocate L3 table for slot %u\n", slot);
				return false;
			}
			l3_pa = kvtophys(l3_va);
			if (l3_pa == 0 || (l3_pa & 0xfffULL) != 0 || (l3_pa >> g_peach.smmu_pa_bits) != 0) {
				hakios_pcie_say("peach_mhi: invalid L3 PA %#llx\n", (unsigned long long)l3_pa);
				kmem_free(kernel_map, l3_va, PEACH_PT_ALLOC_BYTES);
				return false;
			}
			g_peach.pt_l3_va[slot] = l3_va;
			l2[l2_idx] = peach_smmu_pte_table(l3_pa);
			l2_dirty = true;
		}
		pa = kvtophys(va + off);
		if (pa == 0 || (pa & 0xfffULL) != 0 || (pa >> g_peach.smmu_pa_bits) != 0) {
			hakios_pcie_say("peach_mhi: invalid page PA %#llx at iova %#x\n",
			    (unsigned long long)pa, cur_iova);
			return false;
		}
		l3 = (uint64_t *)g_peach.pt_l3_va[slot];
		l3[l3_idx] = peach_smmu_pte_leaf(pa);
		if (slot < first_slot) {
			first_slot = slot;
		}
		if (slot > last_slot) {
			last_slot = slot;
		}
	}

	/* Flush leaf L3 pages BEFORE parent L2 page, with dsb sy before TLBI. */
	if (first_slot <= last_slot) {
		for (uint32_t s = first_slot; s <= last_slot; s++) {
			if (g_peach.pt_l3_va[s] != 0) {
				hakios_cache_flush(g_peach.pt_l3_va[s], g_peach.pt_l3_va[s] + 4096u);
			}
		}
	}
	if (l2_dirty) {
		hakios_cache_flush(g_peach.pt_l2_va, g_peach.pt_l2_va + 4096u);
	}
	hakios_barrier();
	if (g_peach.smmu_active) {
		lck_mtx_lock(&hakios_smmu_lock);
		(void)peach_smmu_cb_tlbi(false);
		lck_mtx_unlock(&hakios_smmu_lock);
	}
	return true;
}

bool
peach_mhi_dma_alloc(uint32_t size, uint32_t align, uint32_t *iova_out, void **va_out)
{
	uint32_t eff_align, map_size, alloc_size, aligned_iova;
	vm_offset_t va = 0;

	if (!g_peach.smmu_active || size == 0u || iova_out == NULL || va_out == NULL) {
		return false;
	}
	if (g_peach.alloc_count >= PEACH_MAX_DMA_ALLOCS) {
		hakios_pcie_say("peach_mhi: DMA tracking table full (%u)\n", g_peach.alloc_count);
		return false;
	}

	/* Enforce power-of-two alignment >= max(4 KiB, pow2(size), requested align), capped at 2 MiB. */
	eff_align = peach_pow2_align(size);
	if (align > eff_align && (align & (align - 1u)) == 0u) {
		eff_align = align <= PEACH_MAX_DMA_ALIGN ? align : PEACH_MAX_DMA_ALIGN;
	}
	map_size = (size + 4095u) & ~4095u;
	if (map_size < size) {
		return false;
	}
	alloc_size = (map_size + 0x3fffu) & ~0x3fffu;
	if (alloc_size < map_size) {
		return false;
	}

	aligned_iova = (g_peach.iova_cursor + eff_align - 1u) & ~(eff_align - 1u);
	if (aligned_iova < g_peach.iova_cursor || map_size > PEACH_IOVA_END - aligned_iova) {
		hakios_pcie_say("peach_mhi: 32-bit IOVA arena exhausted (req=%#x align=%#x cursor=%#x)\n",
		    size, eff_align, g_peach.iova_cursor);
		return false;
	}

	if (kmem_alloc(kernel_map, &va, alloc_size, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		hakios_pcie_say("peach_mhi: kmem_alloc(%#x) failed\n", alloc_size);
		return false;
	}
	/* Flush zeroed DMA buffer BEFORE publishing SMMU PTEs. */
	hakios_cache_flush(va, va + map_size);
	if (!peach_smmu_map_range(aligned_iova, va, map_size)) {
		kmem_free(kernel_map, va, alloc_size);
		return false;
	}

	g_peach.allocs[g_peach.alloc_count].va = va;
	g_peach.allocs[g_peach.alloc_count].uncached_va = 0;
	g_peach.allocs[g_peach.alloc_count].size = alloc_size;
	g_peach.allocs[g_peach.alloc_count].iova = aligned_iova;
	g_peach.alloc_count++;
	g_peach.iova_cursor = aligned_iova + map_size;

	*iova_out = aligned_iova;
	*va_out = (void *)va;
	return true;
}

bool
peach_mhi_dma_alloc_nc(uint32_t size, uint32_t align, uint32_t *iova_out, void **va_out)
{
	uint32_t alloc_size, eff_align, aligned_iova;
	vm_offset_t va = 0, uncached = 0;
	uint64_t pa;

	if (!g_peach.smmu_active || size == 0u || iova_out == NULL || va_out == NULL) {
		return false;
	}
	if (g_peach.alloc_count >= PEACH_MAX_DMA_ALLOCS) {
		hakios_pcie_say("peach_mhi: DMA tracking table full (%u)\n", g_peach.alloc_count);
		return false;
	}

	alloc_size = (size + 0x3fffu) & ~0x3fffu;
	if (alloc_size < size) {
		return false;
	}
	eff_align = peach_pow2_align(alloc_size);
	if (align > eff_align && (align & (align - 1u)) == 0u) {
		eff_align = align <= PEACH_MAX_DMA_ALIGN ? align : PEACH_MAX_DMA_ALIGN;
	}
	aligned_iova = (g_peach.iova_cursor + eff_align - 1u) & ~(eff_align - 1u);
	if (aligned_iova < g_peach.iova_cursor || alloc_size > PEACH_IOVA_END - aligned_iova) {
		hakios_pcie_say("peach_mhi: 32-bit IOVA arena exhausted (req=%#x align=%#x cursor=%#x)\n",
		    alloc_size, eff_align, g_peach.iova_cursor);
		return false;
	}

	if (kmem_alloc_contig(kernel_map, &va, alloc_size, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		hakios_pcie_say("peach_mhi: kmem_alloc_contig(%#x) failed\n", alloc_size);
		return false;
	}
	pa = kvtophys(va);
	if (pa == 0 || (pa & 0xfffULL) != 0 || (pa >> g_peach.smmu_pa_bits) != 0) {
		hakios_pcie_say("peach_mhi: invalid contig PA %#llx\n", (unsigned long long)pa);
		kmem_free(kernel_map, va, alloc_size);
		return false;
	}
	hakios_cache_flush(va, va + alloc_size);

	uncached = ml_io_map_unmappable((vm_offset_t)pa, alloc_size, VM_WIMG_WCOMB);
	if (uncached == 0) {
		hakios_pcie_say("peach_mhi: ml_io_map_unmappable(%#llx, %#x) failed\n",
		    (unsigned long long)pa, alloc_size);
		kmem_free(kernel_map, va, alloc_size);
		return false;
	}
	if (!peach_smmu_map_range(aligned_iova, va, alloc_size)) {
		ml_io_unmap(uncached, alloc_size);
#if !defined(HAKIOS_MMIO_TEST)
		hakios_cache_flush(va, va + alloc_size);
#endif
		kmem_free(kernel_map, va, alloc_size);
		return false;
	}

	g_peach.allocs[g_peach.alloc_count].va = va;
	g_peach.allocs[g_peach.alloc_count].uncached_va = uncached;
	g_peach.allocs[g_peach.alloc_count].size = alloc_size;
	g_peach.allocs[g_peach.alloc_count].iova = aligned_iova;
	g_peach.alloc_count++;
	g_peach.iova_cursor = aligned_iova + alloc_size;

	*iova_out = aligned_iova;
	*va_out = (void *)uncached;
	return true;
}

static bool
peach_is_nc_va(const void *va)
{
	uintptr_t p = (uintptr_t)va;

	if (g_peach.mhi_va != NULL &&
	    p >= (uintptr_t)g_peach.mhi_va &&
	    p < (uintptr_t)g_peach.mhi_va + MHI_CTX_BLOCK_SIZE) {
		return true;
	}
	if (g_peach.msi_va != NULL &&
	    p >= (uintptr_t)g_peach.msi_va &&
	    p < (uintptr_t)g_peach.msi_va + 0x4000u) {
		return true;
	}
	for (uint32_t i = 0; i < g_peach.alloc_count; i++) {
		if (g_peach.allocs[i].uncached_va != 0 &&
		    p >= (uintptr_t)g_peach.allocs[i].uncached_va &&
		    p < (uintptr_t)g_peach.allocs[i].uncached_va + g_peach.allocs[i].size) {
			return true;
		}
	}
	return false;
}

void
peach_mhi_dma_clean(const void *va, size_t len)
{
	if (va == NULL || len == 0) {
		return;
	}
	if (peach_is_nc_va(va)) {
		hakios_barrier();
		return;
	}
	hakios_cache_clean((uintptr_t)va, (uintptr_t)va + len);
}

void
peach_mhi_dma_inval(void *va, size_t len)
{
	if (va == NULL || len == 0) {
		return;
	}
	if (peach_is_nc_va(va)) {
		hakios_barrier();
		return;
	}
	/* Use DC CIVAC + dsb sy: safe even on non-64B-aligned partial sub-buffers. */
	hakios_cache_flush((uintptr_t)va, (uintptr_t)va + len);
}

/* ---- 32-vector EP MSI setup (MUST run BEFORE BHI doorbell) ---------------------------------------- */

static bool
peach_msi_setup(const struct hakios_pcie_ep *ep, uint32_t msi_iova)
{
	uint32_t cap = ep->msi_cap;
	uint32_t head, cmd, addr_lo, addr_hi, data_rd;
	uint16_t ctl, ctl_dis, ctl_en, ctl_rd;
	uint32_t mmc, mme;
	bool is64, has_mask;
	uint64_t msi_addr = (uint64_t)msi_iova + 0x40ULL;

	if (cap < 0x40u || cap > 0xf0u || (cap & 3u) != 0u) {
		hakios_pcie_say("peach_mhi: invalid EP MSI capability offset %#x\n", cap);
		return false;
	}
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: PCIe link not L0 before EP MSI setup\n");
		return false;
	}
	head = cfg_rd32(cap);
	if ((head & 0xffu) != 0x05u) {
		hakios_pcie_say("peach_mhi: CFG0+%#x is not MSI cap (%#x)\n", cap, head);
		return false;
	}
	ctl = (uint16_t)(head >> 16);
	is64 = (ctl & PEACH_MSI_CTL_64BIT) != 0u;
	has_mask = (ctl & PEACH_MSI_CTL_MASK) != 0u;
	mmc = (ctl >> 1) & 0x7u;
	mme = mmc >= 5u ? 5u : mmc; /* 5 -> 32 vectors */

	/* 1. Disable MSI while programming address/data. */
	ctl_dis = (uint16_t)(ctl & ~(PEACH_MSI_CTL_EN | PEACH_MSI_CTL_MME_MASK));
	cfg_wr32(cap, (head & 0xffffu) | ((uint32_t)ctl_dis << 16));

	/* 2. Program 64-bit MSI address = iova_msi + 0x40, data = PEACH_MSI_DATA_BASE, unmask all vectors. */
	cfg_wr32(cap + 0x04u, (uint32_t)(msi_addr & 0xffffffffu));
	if (is64) {
		cfg_wr32(cap + 0x08u, (uint32_t)(msi_addr >> 32));
		cfg_wr32(cap + 0x0cu, PEACH_MSI_DATA_BASE);
		if (has_mask) {
			cfg_wr32(cap + 0x10u, 0u);
		}
	} else {
		cfg_wr32(cap + 0x08u, PEACH_MSI_DATA_BASE);
		if (has_mask) {
			cfg_wr32(cap + 0x0cu, 0u);
		}
	}

	/* 3. Disable legacy INTx (bit 10) while preserving MEM + BME (status high half written 0). */
	cmd = cfg_rd32(PEACH_PCI_COMMAND);
	cfg_wr32(PEACH_PCI_COMMAND, (cmd & 0xffffu) | PEACH_PCI_CMD_INTX_DIS | PEACH_PCI_CMD_BME | PEACH_PCI_CMD_MEM);

	/* 4. Enable MSI with MME = 5 (32 vectors). */
	ctl_en = (uint16_t)((ctl & ~PEACH_MSI_CTL_MME_MASK) | (mme << 4) | PEACH_MSI_CTL_EN);
	cfg_wr32(cap, (head & 0xffffu) | ((uint32_t)ctl_en << 16));

	/* 5. Verify readback. */
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: PCIe link lost during EP MSI setup\n");
		return false;
	}
	ctl_rd = (uint16_t)(cfg_rd32(cap) >> 16);
	addr_lo = cfg_rd32(cap + 0x04u);
	addr_hi = is64 ? cfg_rd32(cap + 0x08u) : 0u;
	data_rd = cfg_rd32(cap + (is64 ? 0x0cu : 0x08u)) & 0xffffu;
	if ((ctl_rd & PEACH_MSI_CTL_EN) == 0u || addr_lo != (uint32_t)msi_addr ||
	    addr_hi != (uint32_t)(msi_addr >> 32) || data_rd != PEACH_MSI_DATA_BASE) {
		hakios_pcie_say("peach_mhi: EP MSI readback failed (ctl=%#x addr=%#x:%#x data=%#x)\n",
		    ctl_rd, addr_hi, addr_lo, data_rd);
		return false;
	}
	g_peach.msi_enabled = true;
	hakios_pcie_say("peach_mhi: EP MSI enabled (cap=%#x mmc=%u mme=%u vecs=%u addr=%#llx ctl=%#x)\n",
	    cap, mmc, mme, 1u << mme, (unsigned long long)msi_addr, ctl_rd);
	return true;
}

/* ---- WCN7861 (0x110e) pre-MHI chip power-on reset ------------------------------------------------- */

static bool
peach_chip_reset(const struct hakios_pcie_ep *ep)
{
	uint32_t ltssm, hot_rst, qfprom, cookie, warm, warm_after, cause;
	uint32_t greset, greset_after, soc_hw_ver, mhiver, mhistatus, ee;
	uint32_t bhioff = ep->bhioff, bhieoff = ep->bhieoff;

	peach_window_invalidate();
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: PCIe link not L0 before chip reset\n");
		return false;
	}

	/* 1. Chip PARF LTSSM = 0x111 (retry up to 5x on 0xffffffff). */
	ltssm = peach_chip_rd32(PEACH_CHIP_PARF_LTSSM);
	for (unsigned i = 0; ltssm != PEACH_CHIP_PARF_LTSSM_VAL && i < 5u; i++) {
		if (ltssm == 0xffffffffu) {
			sleep_ms(5);
		}
		if (!peach_link_is_l0(NULL)) {
			hakios_pcie_say("peach_mhi: link lost during PARF LTSSM setup\n");
			return false;
		}
		peach_chip_wr32(PEACH_CHIP_PARF_LTSSM, PEACH_CHIP_PARF_LTSSM_VAL);
		ltssm = peach_chip_rd32(PEACH_CHIP_PARF_LTSSM);
	}

	/* 2. Chip GCC hot reset (0x110e-specific 0x1e65304 |= 0x10, 5 ms). */
	hot_rst = peach_chip_rd32(PEACH_CHIP_GCC_HOT_RESET);
	peach_chip_wr32(PEACH_CHIP_GCC_HOT_RESET, hot_rst | PEACH_CHIP_GCC_HOT_BIT);
	(void)peach_chip_rd32(PEACH_CHIP_GCC_HOT_RESET);
	sleep_ms(5);
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost after GCC hot reset\n");
		return false;
	}

	/* 3. Clear chip PCIe interrupts. */
	peach_chip_wr32(PEACH_CHIP_PCIE_INT_CLEAR, 0xffffffffu);

	/* 4. Clear QFPROM VDD4BLOW supply bit. */
	qfprom = peach_chip_rd32(PEACH_CHIP_QFPROM_PWR_CTRL);
	peach_chip_wr32(PEACH_CHIP_QFPROM_PWR_CTRL, qfprom & ~PEACH_CHIP_QFPROM_VDD4BLOW);

	/* 5. Clear BHIe TX/RX vector registers using dynamic BAR0 + ep->bhieoff (NEVER hardcoded 0x360). */
	if (bhieoff >= 0x100u && (bhieoff & 3u) == 0u && bhieoff + BHIE_OFF_RXVECSTATUS + 4u <= ep->bar0_size) {
		bar0_wr32(bhieoff + BHIE_OFF_TXVECDB, 0u);
		bar0_wr32(bhieoff + BHIE_OFF_TXVECSTATUS, 0u);
		for (uint32_t off = BHIE_OFF_RXVECADDR_LO; off <= BHIE_OFF_RXVECSTATUS; off += 4u) {
			bar0_wr32(bhieoff + off, 0u);
		}
	}

	/* 6-8. Q6 cookie, WLAON warm SW entry = 0, and WLAON reset cause (clear-on-read). */
	cookie = peach_chip_rd32(PEACH_CHIP_Q6_COOKIE);
	warm = peach_chip_rd32(PEACH_CHIP_WLAON_WARM_SW);
	sleep_ms(10);
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost before WLAON warm SW clear\n");
		return false;
	}
	peach_chip_wr32(PEACH_CHIP_WLAON_WARM_SW, 0u);
	sleep_ms(10);
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost after WLAON warm SW clear\n");
		return false;
	}
	warm_after = peach_chip_rd32(PEACH_CHIP_WLAON_WARM_SW);
	cause = peach_chip_rd32(PEACH_CHIP_WLAON_RST_CAUSE);

	/* 9. Pulse SOC_GLOBAL_RESET (BAR0 + 0x3008 bit 0) and INVALIDATE 0x3278 window cache! */
	greset = bar0_rd32(PEACH_SOC_GLOBAL_RESET);
	bar0_wr32(PEACH_SOC_GLOBAL_RESET, greset | PEACH_SOC_GLOBAL_RESET_BIT);
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost asserting SOC_GLOBAL_RESET\n");
		return false;
	}
	(void)bar0_rd32(PEACH_SOC_GLOBAL_RESET);
	sleep_ms(10);
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost during SOC_GLOBAL_RESET\n");
		return false;
	}
	bar0_wr32(PEACH_SOC_GLOBAL_RESET, greset & ~PEACH_SOC_GLOBAL_RESET_BIT);
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost deasserting SOC_GLOBAL_RESET\n");
		return false;
	}
	(void)bar0_rd32(PEACH_SOC_GLOBAL_RESET);
	sleep_ms(10);
	peach_window_invalidate();
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost after SOC_GLOBAL_RESET (not L0)\n");
		return false;
	}
	greset_after = bar0_rd32(PEACH_SOC_GLOBAL_RESET);
	if (greset_after == 0xffffffffu) {
		hakios_pcie_say("peach_mhi: link lost after SOC_GLOBAL_RESET (0x3008=0xffffffff)\n");
		return false;
	}

	/* 10. Pulse MHICTRL RESET and wait for self-clear (up to 200 ms). */
	bar0_wr32(MHI_REG_CTRL, MHI_CTRL_RESET);
	sleep_ms(10);
	for (unsigned ms = 0; ms < 200u; ms++) {
		if (!peach_link_is_l0(NULL)) {
			hakios_pcie_say("peach_mhi: link lost during MHICTRL RESET poll\n");
			return false;
		}
		if ((bar0_rd32(MHI_REG_CTRL) & MHI_CTRL_RESET) == 0u) {
			break;
		}
		sleep_ms(1);
	}

	/* 11. Re-read dynamic BHI/BHIe offsets, TCSR_SOC_HW_VER, and verify EE == 0 [PBL]. */
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost after MHICTRL RESET\n");
		return false;
	}
	{
		uint32_t new_bhi = bar0_rd32(MHI_REG_BHIOFF);
		uint32_t new_bhie = bar0_rd32(MHI_REG_BHIEOFF);

		if (new_bhi >= 0x100u && (new_bhi & 3u) == 0u && new_bhi + 0x40u <= ep->bar0_size) {
			bhioff = new_bhi;
			g_peach.ep.bhioff = new_bhi;
		}
		if (new_bhie >= 0x100u && (new_bhie & 3u) == 0u && new_bhie + 0x7cu <= ep->bar0_size) {
			bhieoff = new_bhie;
			g_peach.ep.bhieoff = new_bhie;
		}
	}
	soc_hw_ver = peach_chip_rd32(PEACH_CHIP_TCSR_SOC_HW_VER);
	mhiver = bar0_rd32(MHI_REG_VER);
	mhistatus = bar0_rd32(MHI_REG_STATUS);
	ee = bar0_rd32(bhioff + BHI_OFF_EXECENV);

	hakios_pcie_say("peach_mhi: chip reset ok: TCSR_SOC_HW_VER=%#x ltssm=%#x cookie=%#x warm=%#x->%#x cause=%#x bhioff=%#x bhieoff=%#x MHIVER=%#x STATUS=%#x EE=%u [%s]\n",
	    soc_hw_ver, ltssm, cookie, warm, warm_after, cause, bhioff, bhieoff,
	    mhiver, mhistatus, ee, peach_ee_name(ee));
	if (ee != MHI_EE_PBL) {
		hakios_pcie_say("peach_mhi: expected EE=0 [PBL] after reset, got EE=%u [%s]\n",
		    ee, peach_ee_name(ee));
		return false;
	}
	return true;
}

/* ---- MHI Context Setup, BHI SBL, BHIe AMSS, and DEV_WAKE ------------------------------------------ */

static uint8_t *
peach_chan_ctx(uint32_t chan)
{
	return g_peach.mhi_va + MHI_CCABAP_OFF + chan * MHI_CTX_STRIDE;
}

static uint8_t *
peach_event_ctx(uint32_t ring)
{
	return g_peach.mhi_va + MHI_ECABAP_OFF + ring * MHI_CTX_STRIDE;
}

static uint8_t *
peach_cmd_ctx(void)
{
	return g_peach.mhi_va + MHI_CRCBAP_OFF;
}

static void
peach_elem_write(uint8_t *at, uint64_t ptr, uint32_t dword0, uint32_t dword1)
{
	le64_put(at + 0, ptr);
	le32_put(at + 8, dword0);
	le32_put(at + 12, dword1);
}

static void
peach_mhi_set_state(uint32_t state)
{
	uint32_t ctrl, dbg0 = PEACH_LTSSM_L0;

	if (!peach_wait_link_l0(&dbg0, 5000u)) {
		if (!peach_ltssm_is_l1(dbg0 & 0x3fu)) {
			g_peach.dead = true;
		}
		return;
	}
	ctrl = bar0_rd32(MHI_REG_CTRL);
	ctrl = (ctrl & ~(0xffu << MHI_CTRL_STATE_SHIFT) & ~MHI_CTRL_RESET) | ((state & 0xffu) << MHI_CTRL_STATE_SHIFT);
	bar0_wr32(MHI_REG_CTRL, ctrl);
}

static bool
peach_mhi_dev_wake(bool on)
{
	uint32_t off;

	if (g_peach.chdb_off < 0x100u || (g_peach.chdb_off & 3u) != 0u) {
		return false;
	}
	off = g_peach.chdb_off + 8u * MHI_CHAN_DEV_WAKE;
	if (off + 8u > g_peach.ep.bar0_size) {
		return false;
	}
	if (!mhi_doorbell64(off, on ? 1ULL : 0ULL)) {
		return false;
	}
	g_peach.dev_wake_on = on;
	return true;
}

static void
peach_mhi_contexts_init(void)
{
	uint8_t *ctx;

	memset(g_peach.mhi_va, 0, MHI_CTX_BLOCK_SIZE);

	/* Pre-populate IPCR ch 20 (UL) & ch 21 (DL) fixed context fields (state=DISABLED until CMD_START). */
	ctx = peach_chan_ctx(MHI_CHAN_IPCR_OUT);
	le32_put(ctx + 0, MHI_CHAN_STATE_DISABLED | MHI_CHAN_BURST_DISABLE);
	le32_put(ctx + 4, MHI_CHAN_TYPE_OUTBOUND);
	le32_put(ctx + 8, 1u); /* ER[1] */

	ctx = peach_chan_ctx(MHI_CHAN_IPCR_IN);
	le32_put(ctx + 0, MHI_CHAN_STATE_DISABLED | MHI_CHAN_BURST_DISABLE);
	le32_put(ctx + 4, MHI_CHAN_TYPE_INBOUND);
	le32_put(ctx + 8, 1u); /* ER[1] */

	/* Event Ring 0: Control/Command/State (32 elems, MSI vector 1, intmod=0). */
	g_peach.er_va[0] = g_peach.mhi_va + MHI_ER0_RING_OFF;
	g_peach.er_iova[0] = g_peach.mhi_iova + MHI_ER0_RING_OFF;
	g_peach.er_elems[0] = MHI_ER0_ELEMS;
	g_peach.er_acked[0] = g_peach.er_iova[0];

	ctx = peach_event_ctx(0);
	le32_put(ctx + 0, 0u);
	le32_put(ctx + 4, MHI_ER_TYPE_VALID);
	le32_put(ctx + 8, 1u); /* MSI vec 1 */
	le64_put(ctx + 12, g_peach.er_iova[0]);
	le64_put(ctx + 20, (uint64_t)MHI_ER0_ELEMS * MHI_ELEM_SIZE);
	le64_put(ctx + 28, g_peach.er_iova[0]);
	le64_put(ctx + 36, g_peach.er_iova[0] + (uint64_t)(MHI_ER0_ELEMS - 1u) * MHI_ELEM_SIZE);

	/* Event Ring 1: IPCR Ch 20/21 transfers (256 elems, MSI vector 2, 1 ms intmod). */
	g_peach.er_va[1] = g_peach.mhi_va + MHI_ER1_RING_OFF;
	g_peach.er_iova[1] = g_peach.mhi_iova + MHI_ER1_RING_OFF;
	g_peach.er_elems[1] = MHI_ER1_ELEMS;
	g_peach.er_acked[1] = g_peach.er_iova[1];

	ctx = peach_event_ctx(1);
	le32_put(ctx + 0, 1u << 16); /* 1 ms interrupt moderation */
	le32_put(ctx + 4, MHI_ER_TYPE_VALID);
	le32_put(ctx + 8, 2u); /* MSI vec 2 */
	le64_put(ctx + 12, g_peach.er_iova[1]);
	le64_put(ctx + 20, (uint64_t)MHI_ER1_ELEMS * MHI_ELEM_SIZE);
	le64_put(ctx + 28, g_peach.er_iova[1]);
	le64_put(ctx + 36, g_peach.er_iova[1] + (uint64_t)(MHI_ER1_ELEMS - 1u) * MHI_ELEM_SIZE);

	/* Primary Command Ring (8 elems). */
	g_peach.cmd.va = g_peach.mhi_va + MHI_CR_RING_OFF;
	g_peach.cmd.ctx = peach_cmd_ctx();
	g_peach.cmd.iova = g_peach.mhi_iova + MHI_CR_RING_OFF;
	g_peach.cmd.elems = MHI_CR_ELEMS;
	g_peach.cmd.wp = 0;
	g_peach.cmd.rp = 0;

	ctx = g_peach.cmd.ctx;
	le64_put(ctx + 12, g_peach.cmd.iova);
	le64_put(ctx + 20, (uint64_t)MHI_CR_ELEMS * MHI_ELEM_SIZE);
	le64_put(ctx + 28, g_peach.cmd.iova);
	le64_put(ctx + 36, g_peach.cmd.iova);

	/* IPCR Ch 20 (UL) and Ch 21 (DL) transfer ring descriptors (installed into CCABAP at CMD_START). */
	g_peach.ch_out.va = g_peach.mhi_va + MHI_TR20_RING_OFF;
	g_peach.ch_out.ctx = peach_chan_ctx(MHI_CHAN_IPCR_OUT);
	g_peach.ch_out.iova = g_peach.mhi_iova + MHI_TR20_RING_OFF;
	g_peach.ch_out.chan = MHI_CHAN_IPCR_OUT;
	g_peach.ch_out.elems = MHI_IPCR_ELEMS;
	g_peach.ch_out.wp = 0;
	g_peach.ch_out.rp = 0;
	memset(g_peach.ch_out.slot, -1, sizeof(g_peach.ch_out.slot));

	g_peach.ch_in.va = g_peach.mhi_va + MHI_TR21_RING_OFF;
	g_peach.ch_in.ctx = peach_chan_ctx(MHI_CHAN_IPCR_IN);
	g_peach.ch_in.iova = g_peach.mhi_iova + MHI_TR21_RING_OFF;
	g_peach.ch_in.chan = MHI_CHAN_IPCR_IN;
	g_peach.ch_in.elems = MHI_IPCR_ELEMS;
	g_peach.ch_in.wp = 0;
	g_peach.ch_in.rp = 0;
	memset(g_peach.ch_in.slot, -1, sizeof(g_peach.ch_in.slot));

	peach_mhi_dma_clean(g_peach.mhi_va, MHI_CTX_BLOCK_SIZE);
}

static bool
peach_mhi_contexts_program(void)
{
	uint32_t cfg_before, cfg;

	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: PCIe link not L0 before programming MHI contexts\n");
		return false;
	}
	g_peach.chdb_off = bar0_rd32(MHI_REG_CHDBOFF);
	g_peach.erdb_off = bar0_rd32(MHI_REG_ERDBOFF);
	if (g_peach.chdb_off < 0x100u || (g_peach.chdb_off & 3u) != 0u ||
	    g_peach.chdb_off + 8u * (MHI_CHAN_IPCR_IN + 1u) > g_peach.ep.bar0_size ||
	    g_peach.erdb_off < 0x100u || (g_peach.erdb_off & 3u) != 0u ||
	    g_peach.erdb_off + 8u * MHI_NUM_EVENT_RINGS > g_peach.ep.bar0_size) {
		hakios_pcie_say("peach_mhi: invalid doorbell offsets CHDBOFF=%#x ERDBOFF=%#x\n",
		    g_peach.chdb_off, g_peach.erdb_off);
		return false;
	}

	bar0_wr64(MHI_REG_CCABAP_LO, (uint64_t)g_peach.mhi_iova + MHI_CCABAP_OFF);
	bar0_wr64(MHI_REG_ECABAP_LO, (uint64_t)g_peach.mhi_iova + MHI_ECABAP_OFF);
	bar0_wr64(MHI_REG_CRCBAP_LO, (uint64_t)g_peach.mhi_iova + MHI_CRCBAP_OFF);
	bar0_wr64(MHI_REG_CTRLBASE_LO, 0ULL);
	bar0_wr64(MHI_REG_CTRLLIMIT_LO, MHI_HOST_LIMIT);
	bar0_wr64(MHI_REG_DATABASE_LO, 0ULL);
	bar0_wr64(MHI_REG_DATALIMIT_LO, MHI_HOST_LIMIT);

	cfg_before = bar0_rd32(MHI_REG_CFG);
	cfg = (cfg_before & ~0xffff0000u) | (MHI_NUM_EVENT_RINGS << 16); /* preserve NHWCH/NCH [15:0]; set NER=2, NHWER=0 */
	bar0_wr32(MHI_REG_CFG, cfg);
	hakios_pcie_say("peach_mhi: contexts programmed (MHICFG=%#x->%#x CHDBOFF=%#x ERDBOFF=%#x)\n",
	    cfg_before, bar0_rd32(MHI_REG_CFG), g_peach.chdb_off, g_peach.erdb_off);

	/* Ring ER[0] and ER[1] doorbells (HIGH word first, LOW word latches). */
	for (uint32_t r = 0; r < MHI_NUM_EVENT_RINGS; r++) {
		uint64_t init_wp = (uint64_t)g_peach.er_iova[r] + (uint64_t)(g_peach.er_elems[r] - 1u) * MHI_ELEM_SIZE;
		if (!mhi_doorbell64(g_peach.erdb_off + 8u * r, init_wp)) {
			return false;
		}
	}
	return true;
}

/* ---- BHIe RXVEC crash dump (RDDM) arming, collection & decoding ----------------------------------- */

struct peach_rddm_info {
	uint32_t segs_nonzero;
	uint32_t header_version;
	uint32_t header_size;
	uint32_t num_files;
	uint32_t fallback_strings;
	bool     header_valid;
	bool     sfr_found;
	char     sfr[257];
};

static char
peach_ascii_tolower(char c)
{
	if (c >= 'A' && c <= 'Z') {
		return (char)(c + ('a' - 'A'));
	}
	return c;
}

static bool
peach_strcasestr_has(const char *hay, const char *needle)
{
	if (hay == NULL || needle == NULL || needle[0] == '\0') {
		return false;
	}
	for (size_t i = 0; hay[i] != '\0'; i++) {
		size_t j = 0;
		while (needle[j] != '\0' && hay[i + j] != '\0' &&
		    peach_ascii_tolower(hay[i + j]) == peach_ascii_tolower(needle[j])) {
			j++;
		}
		if (needle[j] == '\0') {
			return true;
		}
	}
	return false;
}

static void
peach_rddm_sanitise_field(const uint8_t *src, uint32_t src_len, char *dst, size_t dst_cap)
{
	size_t out = 0;

	if (dst == NULL || dst_cap == 0) {
		return;
	}
	for (uint32_t i = 0; i < src_len && out + 1 < dst_cap; i++) {
		uint8_t c = src[i];
		if (c == 0u) {
			break;
		}
		if (c >= 0x20u && c <= 0x7eu) {
			dst[out++] = (char)c;
		} else if (out > 0 && dst[out - 1] != ' ') {
			dst[out++] = ' ';
		}
	}
	while (out > 0 && dst[out - 1] == ' ') {
		out--;
	}
	dst[out] = '\0';
}

static void
peach_rddm_sanitise_text(const uint8_t *src, uint32_t src_len, char *dst, size_t dst_cap)
{
	size_t out = 0;
	bool prev_space = true;

	if (dst == NULL || dst_cap == 0) {
		return;
	}
	for (uint32_t i = 0; i < src_len && out + 1 < dst_cap; i++) {
		uint8_t c = src[i];
		if (c == 0u) {
			break;
		}
		if (c >= 0x20u && c <= 0x7eu) {
			dst[out++] = (char)c;
			prev_space = (c == ' ');
		} else if (!prev_space) {
			dst[out++] = ' ';
			prev_space = true;
		}
	}
	while (out > 0 && dst[out - 1] == ' ') {
		out--;
	}
	dst[out] = '\0';
}

static void
peach_rddm_arm_regs(uint32_t seq)
{
	uint32_t e = g_peach.ep.bhieoff;
	uint32_t s = seq & MHI_SEQ_MASK;
	uint32_t db;

	if (!peach_link_is_l0(NULL)) {
		return;
	}
	if (s == 0u) {
		s = 1u;
	}
	bar0_wr32(e + BHIE_OFF_RXVECADDR_HI, 0u);
	bar0_wr32(e + BHIE_OFF_RXVECADDR_LO, g_peach.rddm_vec_iova);
	bar0_wr32(e + BHIE_OFF_RXVECSIZE, g_peach.rddm_num_segs * (uint32_t)sizeof(struct mhi_bhie_vec));
	hakios_barrier();
	db = (bar0_rd32(e + BHIE_OFF_RXVECDB) & ~MHI_SEQ_MASK) | s;
	bar0_wr32(e + BHIE_OFF_RXVECDB, db);
	g_peach.rddm_seq = s;
}

static void
peach_rddm_setup(void)
{
	uint32_t e = g_peach.ep.bhieoff;
	uint32_t seg_count, rxst;

	if (g_peach.ep.rddm_mode == 0u) {
		hakios_pcie_say("peach_mhi: RDDM disabled (pcie_rddm=0)\n");
		return;
	}
	seg_count = (g_peach.ep.rddm_segs >= 1u && g_peach.ep.rddm_segs <= PEACH_RDDM_MAX_SEGS) ?
	    g_peach.ep.rddm_segs : PEACH_RDDM_NUM_SEGS;

	if (e < 0x100u || (e & 3u) != 0u || e + BHIE_OFF_RXVECSTATUS + 4u > g_peach.ep.bar0_size) {
		hakios_pcie_say("peach_mhi: RDDM setup skipped (bhieoff=%#x)\n", e);
		return;
	}
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: RDDM setup skipped (link not L0)\n");
		return;
	}
	/* Clear post-SOC_GLOBAL_RESET undefined RXVEC registers before arming. */
	for (uint32_t off = BHIE_OFF_RXVECADDR_LO; off <= BHIE_OFF_RXVECSTATUS; off += 4u) {
		bar0_wr32(e + off, 0u);
	}
	if (!peach_mhi_dma_alloc(4096u, 4096u, &g_peach.rddm_vec_iova, &g_peach.rddm_vec_va)) {
		hakios_pcie_say("peach_mhi: RDDM vec table alloc failed (continuing without RDDM)\n");
		return;
	}
	for (uint32_t i = 0; i < seg_count; i++) {
		uint32_t seg_iova = 0u;
		void *seg_va = NULL;
		uint8_t *ve = (uint8_t *)g_peach.rddm_vec_va + i * sizeof(struct mhi_bhie_vec);

		if (!peach_mhi_dma_alloc(PEACH_RDDM_SEG_BYTES, PEACH_RDDM_SEG_BYTES, &seg_iova, &seg_va)) {
			hakios_pcie_say("peach_mhi: RDDM seg %u/%u alloc failed (continuing without RDDM)\n",
			    i, seg_count);
			g_peach.rddm_num_segs = 0u;
			g_peach.rddm_armed = false;
			return;
		}
		g_peach.rddm_segs[i] = (uint8_t *)seg_va;
		g_peach.rddm_seg_iova[i] = seg_iova;
		le64_put(ve + 0, (uint64_t)seg_iova);
		le64_put(ve + 8, (uint64_t)PEACH_RDDM_SEG_BYTES);
	}
	g_peach.rddm_num_segs = seg_count;
	peach_mhi_dma_clean(g_peach.rddm_vec_va, (size_t)seg_count * sizeof(struct mhi_bhie_vec));
	peach_rddm_arm_regs(0x13572469u);
	if (!peach_link_is_l0(NULL)) {
		return;
	}
	g_peach.rddm_armed = true;
	rxst = bar0_rd32(e + BHIE_OFF_RXVECSTATUS);
	hakios_pcie_say("peach_mhi: RDDM armed (%u segs x %u KiB, vec=%#x seq=%#x rxst=%#x)\n",
	    g_peach.rddm_num_segs, PEACH_RDDM_SEG_BYTES / 1024u, g_peach.rddm_vec_iova, g_peach.rddm_seq, rxst);
}

static void
peach_rddm_read_bytes(uint64_t off, uint8_t *dst, uint32_t len)
{
	uint64_t total = (uint64_t)g_peach.rddm_num_segs * (uint64_t)PEACH_RDDM_SEG_BYTES;
	uint32_t avail, done = 0u;

	if (dst == NULL || len == 0u) {
		return;
	}
	if (g_peach.rddm_num_segs == 0u || off >= total) {
		memset(dst, 0, len);
		return;
	}
	avail = (uint64_t)len <= (total - off) ? len : (uint32_t)(total - off);
	while (done < avail) {
		uint64_t at = off + done;
		uint32_t s = (uint32_t)(at / PEACH_RDDM_SEG_BYTES);
		uint32_t within = (uint32_t)(at % PEACH_RDDM_SEG_BYTES);
		uint32_t chunk = PEACH_RDDM_SEG_BYTES - within;

		if (chunk > avail - done) {
			chunk = avail - done;
		}
		if (s < g_peach.rddm_num_segs && g_peach.rddm_segs[s] != NULL) {
			memcpy(dst + done, g_peach.rddm_segs[s] + within, chunk);
		} else {
			memset(dst + done, 0, chunk);
		}
		done += chunk;
	}
	if (avail < len) {
		memset(dst + avail, 0, len - avail);
	}
}

static bool
peach_rddm_hdr_size_ok(uint32_t h, uint64_t total)
{
	return h >= 8u + 64u && h <= 8u + 64u * 64u &&
	       ((h - 8u) % 64u) == 0u && (uint64_t)h <= total;
}

#define PEACH_RDDM_MAX_FALLBACK     24u
#define PEACH_RDDM_STR_CAP          161u

struct peach_rddm_seen {
	uint64_t h1;
	uint64_t h2;
	uint32_t len;
};

static void
peach_rddm_hash_str(const char *s, uint32_t len, uint64_t *h1_out, uint64_t *h2_out)
{
	uint64_t h1 = 14695981039346656037ULL;
	uint64_t h2 = 0x9e3779b97f4a7c15ULL;

	for (uint32_t i = 0u; i < len; i++) {
		uint8_t c = (uint8_t)s[i];
		h1 ^= (uint64_t)c;
		h1 *= 1099511628211ULL;
		h2 = (h2 * 1315423911ULL) ^ (uint64_t)c ^ (h2 >> 17);
	}
	*h1_out = h1;
	*h2_out = h2;
}

static void
peach_rddm_try_emit_fallback(const char *raw, uint32_t raw_len,
    const char *const *keywords, size_t num_keywords,
    struct peach_rddm_seen *seen, uint32_t *seen_count,
    struct peach_rddm_info *info)
{
	const char *start = raw;
	uint32_t len = raw_len;
	uint64_t h1 = 0ULL, h2 = 0ULL;
	bool matched = false;
	char buf[PEACH_RDDM_STR_CAP];

	if (info->fallback_strings >= PEACH_RDDM_MAX_FALLBACK) {
		return;
	}
	while (len > 0u && *start == ' ') {
		start++;
		len--;
	}
	while (len > 0u && start[len - 1u] == ' ') {
		len--;
	}
	if (len < 12u) {
		return;
	}
	if (len >= sizeof(buf)) {
		len = (uint32_t)(sizeof(buf) - 1u);
	}
	memcpy(buf, start, len);
	buf[len] = '\0';

	for (size_t k = 0; k < num_keywords; k++) {
		if (peach_strcasestr_has(buf, keywords[k])) {
			matched = true;
			break;
		}
	}
	if (!matched) {
		return;
	}

	peach_rddm_hash_str(buf, len, &h1, &h2);
	for (uint32_t i = 0u; i < *seen_count; i++) {
		if (seen[i].len == len && seen[i].h1 == h1 && seen[i].h2 == h2) {
			return;
		}
	}
	if (*seen_count < PEACH_RDDM_MAX_FALLBACK) {
		seen[*seen_count].h1 = h1;
		seen[*seen_count].h2 = h2;
		seen[*seen_count].len = len;
		(*seen_count)++;
	}
	hakios_pcie_say("peach_mhi: RDDM str: \"%s\"\n", buf);
	info->fallback_strings++;
}

static void
peach_rddm_scan_fallback_pass(const bool *seg_nonzero, uint32_t nsegs,
    const char *const *keywords, size_t num_keywords,
    struct peach_rddm_seen *seen, uint32_t *seen_count,
    struct peach_rddm_info *info)
{
	char run[PEACH_RDDM_STR_CAP];
	uint32_t run_kept = 0u;

	for (uint32_t s = 0u; s < nsegs && info->fallback_strings < PEACH_RDDM_MAX_FALLBACK; s++) {
		const uint8_t *seg = g_peach.rddm_segs[s];
		if (seg == NULL || !seg_nonzero[s]) {
			if (run_kept >= 12u) {
				peach_rddm_try_emit_fallback(run, run_kept, keywords, num_keywords,
				    seen, seen_count, info);
			}
			run_kept = 0u;
			continue;
		}
		for (uint32_t k = 0u; k < PEACH_RDDM_SEG_BYTES &&
		    info->fallback_strings < PEACH_RDDM_MAX_FALLBACK; k++) {
			uint8_t c = seg[k];
			if (c >= 0x20u && c <= 0x7eu) {
				if (run_kept + 1u < sizeof(run)) {
					run[run_kept++] = (char)c;
				}
			} else {
				if (run_kept >= 12u) {
					peach_rddm_try_emit_fallback(run, run_kept, keywords, num_keywords,
					    seen, seen_count, info);
				}
				run_kept = 0u;
			}
		}
	}
	if (run_kept >= 12u && info->fallback_strings < PEACH_RDDM_MAX_FALLBACK) {
		peach_rddm_try_emit_fallback(run, run_kept, keywords, num_keywords,
		    seen, seen_count, info);
	}
}

static void
peach_rddm_decode_buf(struct peach_rddm_info *info_out)
{
	/* Pass 1: high-signal crash/assert keywords; Pass 2: broader WLAN/PCIe diagnostic context. */
	static const char *const k_keywords_hi[] = {
		"assert", "fatal", "err_fatal", "sfr", "crash", "panic", "exception", ".c:",
	};
	static const char *const k_keywords_lo[] = {
		"line", "wlan", "tcl", "tqm", "wbm", "reo", "hal", "dp_",
		"peer", "vdev", "key", "htt", "wmi", "error", "fail",
		"mhi", "pcie", "pmu", "xo", "clk", "sol", "wlaon",
	};
	struct peach_rddm_info info;
	uint32_t nsegs = g_peach.rddm_num_segs <= PEACH_RDDM_MAX_SEGS ?
	    g_peach.rddm_num_segs : PEACH_RDDM_MAX_SEGS;
	uint64_t total = (uint64_t)nsegs * (uint64_t)PEACH_RDDM_SEG_BYTES;
	bool seg_nonzero[PEACH_RDDM_MAX_SEGS];
	uint8_t hdr8[8];
	uint32_t w0, w1, version = 0u, hdr_size = 0u;

	memset(&info, 0, sizeof(info));
	memset(seg_nonzero, 0, sizeof(seg_nonzero));
	for (uint32_t s = 0u; s < nsegs; s++) {
		const uint8_t *seg = g_peach.rddm_segs[s];
		if (seg == NULL) {
			continue;
		}
		for (uint32_t k = 0u; k < PEACH_RDDM_SEG_BYTES; k++) {
			if (seg[k] != 0u) {
				seg_nonzero[s] = true;
				info.segs_nonzero++;
				break;
			}
		}
	}
	if (info.segs_nonzero == 0u) {
		if (info_out != NULL) {
			*info_out = info;
		}
		return;
	}

	peach_rddm_read_bytes(0ULL, hdr8, sizeof(hdr8));
	w0 = le32_get(hdr8 + 0);
	w1 = le32_get(hdr8 + 4);
	if (peach_rddm_hdr_size_ok(w1, total)) {
		version = w0;
		hdr_size = w1;
	} else if (peach_rddm_hdr_size_ok(w0, total)) {
		version = w1;
		hdr_size = w0;
	}

	if (hdr_size != 0u) {
		uint32_t entries = (hdr_size - 8u) / 64u;
		uint32_t named = 0u;

		for (uint32_t i = 0u; i < entries; i++) {
			uint8_t name_raw[20];
			char name[21];
			peach_rddm_read_bytes(8ULL + (uint64_t)i * 64ULL + 44ULL, name_raw, sizeof(name_raw));
			peach_rddm_sanitise_field(name_raw, sizeof(name_raw), name, sizeof(name));
			if (name[0] != '\0') {
				named++;
			}
		}
		if (named > 0u) {
			uint64_t file_off = (uint64_t)hdr_size;

			info.header_valid = true;
			info.header_version = version;
			info.header_size = hdr_size;
			info.num_files = entries;
			for (uint32_t i = 0u; i < entries; i++) {
				uint8_t ent[64];
				uint64_t base, size;
				char desc[21], name[21];

				peach_rddm_read_bytes(8ULL + (uint64_t)i * 64ULL, ent, sizeof(ent));
				base = le64_get(ent + 0);
				size = le64_get(ent + 16);
				peach_rddm_sanitise_field(ent + 24, 20u, desc, sizeof(desc));
				peach_rddm_sanitise_field(ent + 44, 20u, name, sizeof(name));
				if (i < 16u) {
					hakios_pcie_say("peach_mhi: RDDM file[%u]: \"%s\" (\"%s\") size=%llu off=%#llx base=%#llx\n",
					    i, name, desc, (unsigned long long)size,
					    (unsigned long long)file_off, (unsigned long long)base);
				}
				if ((peach_strcasestr_has(name, "sfr") || peach_strcasestr_has(desc, "sfr")) &&
				    file_off < total && size > 0ULL) {
					uint8_t raw[256];
					char sfr_buf[257];
					uint32_t want = size < sizeof(raw) ? (uint32_t)size : (uint32_t)sizeof(raw);

					if ((uint64_t)want > total - file_off) {
						want = (uint32_t)(total - file_off);
					}
					peach_rddm_read_bytes(file_off, raw, want);
					peach_rddm_sanitise_text(raw, want, sfr_buf, sizeof(sfr_buf));
					if (sfr_buf[0] != '\0') {
						hakios_pcie_say("peach_mhi: RDDM SFR: \"%s\"\n", sfr_buf);
						if (!info.sfr_found) {
							info.sfr_found = true;
							memcpy(info.sfr, sfr_buf, sizeof(info.sfr));
						}
					}
				}
				file_off = (size > total || file_off > total - size) ? (total + 1ULL) : (file_off + size);
			}
		}
	}

	if (!info.sfr_found) {
		struct peach_rddm_seen seen[PEACH_RDDM_MAX_FALLBACK];
		uint32_t seen_count = 0u;

		memset(seen, 0, sizeof(seen));
		peach_rddm_scan_fallback_pass(seg_nonzero, nsegs,
		    k_keywords_hi, sizeof(k_keywords_hi) / sizeof(k_keywords_hi[0]),
		    seen, &seen_count, &info);
		if (info.fallback_strings < PEACH_RDDM_MAX_FALLBACK) {
			peach_rddm_scan_fallback_pass(seg_nonzero, nsegs,
			    k_keywords_lo, sizeof(k_keywords_lo) / sizeof(k_keywords_lo[0]),
			    seen, &seen_count, &info);
		}
	}

	if (info_out != NULL) {
		*info_out = info;
	}
}

static void
peach_rddm_collect_and_decode(void)
{
	uint32_t b = g_peach.ep.bhioff;
	uint32_t e = g_peach.ep.bhieoff;
	uint32_t nsegs = g_peach.rddm_num_segs <= PEACH_RDDM_MAX_SEGS ?
	    g_peach.rddm_num_segs : PEACH_RDDM_MAX_SEGS;
	uint32_t rxst = 0u, elapsed_ms = 0u, segs_nonzero = 0u, dbg0 = 0u;
	bool rearmed = false;
	bool link_ok = true;
	bool can_bhie = (g_peach.ep.bar0 != NULL && e >= 0x100u && (e & 3u) == 0u &&
	    e + BHIE_OFF_RXVECSTATUS + 4u <= g_peach.ep.bar0_size);
	bool can_bhi = (g_peach.ep.bar0 != NULL && b >= 0x100u && (b & 3u) == 0u &&
	    b + BHI_OFF_EXECENV + 4u <= g_peach.ep.bar0_size);

	g_peach.rddm_dumped = true;
	if (nsegs == 0u) {
		return;
	}

	if (!can_bhie) {
		link_ok = false;
	} else {
		for (elapsed_ms = 0u; elapsed_ms < 2500u; elapsed_ms += 5u) {
			if (!peach_link_is_l0(&dbg0)) {
				link_ok = false;
				hakios_pcie_say("peach_mhi: RDDM poll stopped: PCIe link not L0 (DEBUG0=%#x elapsed=%ums)\n",
				    dbg0, elapsed_ms);
				break;
			}
			rxst = bar0_rd32(e + BHIE_OFF_RXVECSTATUS);
			if (rxst != 0xffffffffu) {
				uint32_t xfer = rxst >> 30;
				if (xfer == MHI_XFER_SUCCESS || xfer == MHI_XFER_ERROR) {
					break;
				}
			}
			if (elapsed_ms == 1500u && !rearmed && can_bhi && peach_link_is_l0(&dbg0)) {
				uint32_t ee_now = bar0_rd32(b + BHI_OFF_EXECENV);
				if (ee_now == MHI_EE_RDDM && g_peach.rddm_segs[0] != NULL) {
					bool seg0_zero = true;
					peach_mhi_dma_inval(g_peach.rddm_segs[0], PEACH_RDDM_SEG_BYTES);
					for (uint32_t k = 0u; k < PEACH_RDDM_SEG_BYTES; k++) {
						if (g_peach.rddm_segs[0][k] != 0u) {
							seg0_zero = false;
							break;
						}
					}
					if (seg0_zero) {
						peach_rddm_arm_regs(g_peach.rddm_seq + 0x101u);
						rearmed = true;
						hakios_pcie_say("peach_mhi: RDDM RXVECDB re-armed at %ums (seq=%#x)\n",
						    elapsed_ms, g_peach.rddm_seq);
					}
				}
			}
			sleep_ms(5);
		}
		if (link_ok && peach_link_is_l0(&dbg0)) {
			rxst = bar0_rd32(e + BHIE_OFF_RXVECSTATUS);
		} else {
			link_ok = false;
		}
	}

	for (uint32_t s = 0u; s < nsegs; s++) {
		if (g_peach.rddm_segs[s] == NULL) {
			continue;
		}
		peach_mhi_dma_inval(g_peach.rddm_segs[s], PEACH_RDDM_SEG_BYTES);
		for (uint32_t k = 0u; k < PEACH_RDDM_SEG_BYTES; k++) {
			if (g_peach.rddm_segs[s][k] != 0u) {
				segs_nonzero++;
				break;
			}
		}
	}
	hakios_pcie_say("peach_mhi: RDDM collected (rxst=%#x elapsed=%ums link_ok=%u segs_nonzero=%u/%u)\n",
	    rxst, elapsed_ms, link_ok ? 1u : 0u, segs_nonzero, nsegs);

	if (segs_nonzero > 0u) {
		peach_rddm_decode_buf(NULL);
	}
}

static void
peach_dump_bhi_error(const char *phase)
{
	uint32_t b = g_peach.ep.bhioff;
	uint32_t dbg0 = 0u;
	uint32_t err, dbg1, dbg2, dbg3, ee, st, mhist;

	if (!peach_link_is_l0(&dbg0)) {
		hakios_pcie_say("peach_mhi: %s ERROR: PCIe link not L0 (DEBUG0=%#x); skipping BAR0 reads\n",
		    phase, dbg0);
		peach_smmu_dump_faults(phase);
		if (g_peach.rddm_armed && !g_peach.rddm_dumped) {
			peach_rddm_collect_and_decode();
		}
		return;
	}

	err = bar0_rd32(b + BHI_OFF_ERRCODE);
	dbg1 = bar0_rd32(b + BHI_OFF_ERRDBG1);
	dbg2 = bar0_rd32(b + BHI_OFF_ERRDBG2);
	dbg3 = bar0_rd32(b + BHI_OFF_ERRDBG3);
	ee = bar0_rd32(b + BHI_OFF_EXECENV);
	st = bar0_rd32(b + BHI_OFF_STATUS);
	mhist = bar0_rd32(MHI_REG_STATUS);

	hakios_pcie_say("peach_mhi: %s ERROR: BHI_STATUS=%#x ERRCODE=%#x DBG=%#x/%#x/%#x EE=%u [%s] MHISTATUS=%#x\n",
	    phase, st, err, dbg1, dbg2, dbg3, ee, peach_ee_name(ee), mhist);
	peach_smmu_dump_faults(phase);
	if (g_peach.rddm_armed && !g_peach.rddm_dumped &&
	    (ee == MHI_EE_RDDM || (mhist & MHI_STATUS_SYS_ERR) != 0u)) {
		peach_rddm_collect_and_decode();
	}
}

/* ---- Event Ring Polling & IPCR Ch 20/21 Transport ------------------------------------------------- */

static uint32_t
peach_ring_outstanding(const struct peach_chan_ring *r)
{
	return r->elems ? (r->wp + r->elems - r->rp) % r->elems : 0u;
}

static int
peach_ring_slot_of(const struct peach_chan_ring *r, uint64_t ptr)
{
	uint64_t bytes = (uint64_t)r->elems * MHI_ELEM_SIZE;

	if (r->elems == 0u || ptr < r->iova || ptr >= (uint64_t)r->iova + bytes ||
	    ((ptr - r->iova) % MHI_ELEM_SIZE) != 0ULL) {
		return -1;
	}
	return (int)((ptr - r->iova) / MHI_ELEM_SIZE);
}

static void
peach_ring_all_doorbells(void)
{
	uint32_t dbg0 = PEACH_LTSSM_L0;
	bool took_wake = false;

	if (pcie0_aspm_mode() > 0u && !__atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE)) {
		if (!peach_mhi_wake_sync()) {
			return;
		}
		took_wake = true;
	}
	if (!peach_wait_link_l0(&dbg0, 5000u)) {
		if (!peach_ltssm_is_l1(dbg0 & 0x3fu)) {
			g_peach.dead = true;
		}
		if (took_wake) {
			peach_mhi_wake_put();
		}
		return;
	}
	for (uint32_t r = 0; r < MHI_NUM_EVENT_RINGS; r++) {
		uint8_t *ctx = peach_event_ctx(r);
		peach_mhi_dma_inval(ctx, MHI_CTX_STRIDE);
		if (!mhi_doorbell64(g_peach.erdb_off + 8u * r, le64_get(ctx + 36))) {
			if (took_wake) {
				peach_mhi_wake_put();
			}
			return;
		}
	}
	if (g_peach.cmd_pending_iova != 0ULL) {
		if (!mhi_doorbell64(MHI_REG_CRDB_LO, le64_get(g_peach.cmd.ctx + 36))) {
			if (took_wake) {
				peach_mhi_wake_put();
			}
			return;
		}
	}
	if (g_peach.ipcr_ready) {
		if (!mhi_doorbell64(g_peach.chdb_off + 8u * MHI_CHAN_IPCR_OUT, le64_get(g_peach.ch_out.ctx + 36))) {
			if (took_wake) {
				peach_mhi_wake_put();
			}
			return;
		}
		(void)mhi_doorbell64(g_peach.chdb_off + 8u * MHI_CHAN_IPCR_IN, le64_get(g_peach.ch_in.ctx + 36));
	}
	if (took_wake) {
		peach_mhi_wake_put();
	}
}

static uint32_t
peach_ipcr_post_rx(void)
{
	uint32_t posted = 0u;
	bool has_free = false;
	bool took_wake = false;

	if (!g_peach.ipcr_ready || g_peach.dead) {
		return 0u;
	}
	for (uint32_t i = 0; i < MHI_IPCR_RX_BUFS; i++) {
		if (!g_peach.rx_bufs[i].busy && g_peach.rx_bufs[i].va != NULL) {
			has_free = true;
			break;
		}
	}
	if (!has_free) {
		return 0u;
	}
	if (pcie0_aspm_mode() > 0u) {
		if (!peach_mhi_wake_sync()) {
			return 0u;
		}
		took_wake = true;
	} else if (!peach_wait_link_l0(NULL, 5000u)) {
		return 0u;
	}
	for (uint32_t i = 0; i < MHI_IPCR_RX_BUFS; i++) {
		struct peach_ipcr_buf *b = &g_peach.rx_bufs[i];
		uint32_t slot, next;
		uint8_t *elem;

		if (b->busy || b->va == NULL) {
			continue;
		}
		slot = g_peach.ch_in.wp;
		next = (slot + 1u) % g_peach.ch_in.elems;
		if (next == g_peach.ch_in.rp) {
			break; /* keep one slot free so ring never looks empty */
		}
		peach_mhi_dma_inval(b->va, b->cap);
		elem = g_peach.ch_in.va + slot * MHI_ELEM_SIZE;
		peach_elem_write(elem, b->iova, b->cap & 0xffffu, (MHI_PKT_TYPE_TRANSFER << 16) | MHI_TRE_IEOT);
		peach_mhi_dma_clean(elem, MHI_ELEM_SIZE);
		g_peach.ch_in.slot[slot] = (int8_t)i;
		b->busy = true;
		g_peach.ch_in.wp = next;
		posted++;
	}
	if (posted > 0u) {
		uint64_t wp = (uint64_t)g_peach.ch_in.iova + (uint64_t)g_peach.ch_in.wp * MHI_ELEM_SIZE;
		le64_put(g_peach.ch_in.ctx + 36, wp);
		peach_mhi_dma_clean(g_peach.ch_in.ctx, MHI_CTX_STRIDE);
		if (!mhi_doorbell64(g_peach.chdb_off + 8u * MHI_CHAN_IPCR_IN, wp)) {
			posted = 0u;
		}
	}
	if (took_wake) {
		peach_mhi_wake_put();
	}
	return posted;
}

/* Zero-MMIO host-DRAM check: true if ER[0] or ER[1] has unconsumed events written by EP DMA. */
static bool
peach_er_has_pending(void)
{
	if (g_peach.mhi_va == NULL || g_peach.erdb_off == 0u) {
		return false;
	}
	for (uint32_t ring = 0; ring < MHI_NUM_EVENT_RINGS; ring++) {
		uint8_t *ctx = peach_event_ctx(ring);
		uint64_t base, length, rp, at;

		peach_mhi_dma_inval(ctx, MHI_CTX_STRIDE);
		base = le64_get(ctx + 12);
		length = le64_get(ctx + 20);
		rp = le64_get(ctx + 28);
		if (length == 0ULL || rp < base || rp >= base + length ||
		    ((rp - base) % MHI_ELEM_SIZE) != 0ULL) {
			continue;
		}
		at = g_peach.er_acked[ring];
		if (at < base || at >= base + length) {
			at = base;
		}
		if (at != rp) {
			return true;
		}
	}
	return false;
}

static unsigned
peach_poll_event_ring(uint32_t ring)
{
	uint8_t *ctx;
	uint64_t base, length, rp, at;
	unsigned seen = 0u;

	if (ring >= MHI_NUM_EVENT_RINGS || g_peach.mhi_va == NULL || g_peach.erdb_off == 0u) {
		return 0u;
	}
	ctx = peach_event_ctx(ring);
	peach_mhi_dma_inval(ctx, MHI_CTX_STRIDE);
	base = le64_get(ctx + 12);
	length = le64_get(ctx + 20);
	rp = le64_get(ctx + 28);
	if (length == 0ULL || rp < base || rp >= base + length || ((rp - base) % MHI_ELEM_SIZE) != 0ULL) {
		return 0u;
	}

	at = g_peach.er_acked[ring];
	if (at < base || at >= base + length) {
		at = base;
	}

	while (at != rp && seen < g_peach.er_elems[ring]) {
		uint8_t *e = g_peach.er_va[ring] + (uint32_t)(at - base);
		uint64_t ptr;
		uint32_t w0, w1, type, chan, code, len;

		peach_mhi_dma_inval(e, MHI_ELEM_SIZE);
		ptr = le64_get(e + 0);
		w0 = le32_get(e + 8);
		w1 = le32_get(e + 12);
		code = (w0 >> 24) & 0xffu;
		len = w0 & 0xffffu;
		type = (w1 >> 16) & 0xffu;
		chan = (w1 >> 24) & 0xffu;

		if (type == MHI_EV_TYPE_CMD_COMPLETION) {
			if (g_peach.cmd_pending_iova != 0ULL && ptr == g_peach.cmd_pending_iova) {
				g_peach.cmd_pending_iova = 0ULL;
				g_peach.cmd_code = code;
				g_peach.cmd_done = true;
			} else if (!g_peach.cmd_mismatch_logged) {
				g_peach.cmd_mismatch_logged = true;
				hakios_pcie_say("peach_mhi: ER[%u] unexpected CMD_COMPLETION "
				    "(ptr=%#llx pending=%#llx chan=%u code=%u)\n",
				    ring, (unsigned long long)ptr,
				    (unsigned long long)g_peach.cmd_pending_iova,
				    chan, code);
			}
		} else if (type == MHI_EV_TYPE_TX_EVENT) {
			struct peach_chan_ring *r = (chan == MHI_CHAN_IPCR_IN) ? &g_peach.ch_in :
			    (chan == MHI_CHAN_IPCR_OUT) ? &g_peach.ch_out : NULL;

			if (r != NULL) {
				if (code == MHI_EV_CODE_OOB || code == MHI_EV_CODE_DB_MODE) {
					if (r->wp != r->rp) {
						uint64_t wp = (uint64_t)r->iova + (uint64_t)r->wp * MHI_ELEM_SIZE;
						(void)mhi_doorbell64(g_peach.chdb_off + 8u * r->chan, wp);
					}
				} else {
					int slot = peach_ring_slot_of(r, ptr);
					uint32_t out = peach_ring_outstanding(r);

					if (slot >= 0 && ((uint32_t)slot + r->elems - r->rp) % r->elems < out) {
						bool good = (code == MHI_EV_CODE_EOT || code == MHI_EV_CODE_EOB ||
						    code == MHI_EV_CODE_SUCCESS);

						for (;;) {
							uint32_t done_slot = r->rp;
							int8_t idx = r->slot[done_slot];
							bool named = (done_slot == (uint32_t)slot);

							r->slot[done_slot] = -1;
							r->rp = (done_slot + 1u) % r->elems;
							if (r == &g_peach.ch_in) {
								if (idx >= 0 && (uint32_t)idx < MHI_IPCR_RX_BUFS) {
									uint32_t q_next = (g_peach.rx_q_tail + 1u) % MHI_IPCR_ELEMS;

									if (named && good && len > 0u && len <= MHI_IPCR_BUF_BYTES &&
									    q_next != g_peach.rx_q_head) {
										/* Keep rx_bufs[idx].busy = true until ipcr_recv consumes it. */
										g_peach.rx_q[g_peach.rx_q_tail].slot = (uint8_t)idx;
										g_peach.rx_q[g_peach.rx_q_tail].len = (uint16_t)len;
										g_peach.rx_q_tail = q_next;
									} else {
										g_peach.rx_bufs[idx].busy = false;
									}
								}
							} else {
								if (idx >= 0 && (uint32_t)idx < MHI_IPCR_TX_BUFS) {
									g_peach.tx_bufs[idx].busy = false;
								}
							}
							if (named) {
								break;
							}
						}
					}
				}
			}
		} else if (type == MHI_EV_TYPE_STATE_CHANGE) {
			hakios_pcie_say("peach_mhi: ER[%u] STATE_CHANGE -> %u [%s]\n",
			    ring, code, peach_state_name(code));
			if (code == MHI_STATE_M1) {
				peach_mhi_set_state(MHI_STATE_M2);
				if (pcie0_aspm_mode() > 0u &&
				    !__atomic_load_n(&g_peach.force_wake_pinned, __ATOMIC_ACQUIRE) &&
				    __atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE) == 0) {
					(void)peach_mhi_dev_wake(false);
				} else {
					(void)peach_mhi_dev_wake(false);
					(void)peach_mhi_dev_wake(true);
				}
			} else if (code == MHI_STATE_M0) {
				peach_ring_all_doorbells();
			} else if (code == MHI_STATE_SYS_ERR) {
				g_peach.dead = true;
				peach_dump_bhi_error("EV_SYS_ERR");
				break;
			}
		} else if (type == MHI_EV_TYPE_EE_CHANGE) {
			hakios_pcie_say("peach_mhi: ER[%u] EE_CHANGE -> %u [%s]\n",
			    ring, code, peach_ee_name(code));
			if (code == MHI_EE_RDDM) {
				g_peach.dead = true;
				peach_dump_bhi_error("EV_RDDM");
				break;
			}
		}

		seen++;
		at += MHI_ELEM_SIZE;
		if (at >= base + length) {
			at = base;
		}
	}

	if (seen > 0u && !g_peach.dead) {
		uint64_t give = (at == base) ? (base + length - MHI_ELEM_SIZE) : (at - MHI_ELEM_SIZE);
		g_peach.er_acked[ring] = at;
		le64_put(ctx + 36, give);
		peach_mhi_dma_clean(ctx, MHI_CTX_STRIDE);
		(void)mhi_doorbell64(g_peach.erdb_off + 8u * ring, give);
	}
	return seen;
}

static unsigned
peach_poll_events(void)
{
	unsigned n = peach_poll_event_ring(0u);
	n += peach_poll_event_ring(1u);
	return n;
}

static bool
peach_ipcr_start_channel(struct peach_chan_ring *r)
{
	uint32_t slot;
	uint64_t cmd_iova, new_wp;
	uint8_t *elem;
	uint32_t chcfg;

	if (!peach_link_is_l0(NULL)) {
		g_peach.dead = true;
		hakios_pcie_say("peach_mhi: PCIe link not L0 before CMD_START ch %u\n", r->chan);
		return false;
	}

	/* Prepare channel context: install TR ring & set state=ENABLED (keeping BRSTMODE=disabled). */
	r->wp = 0;
	r->rp = 0;
	memset(r->slot, -1, sizeof(r->slot));

	le64_put(r->ctx + 12, r->iova);
	le64_put(r->ctx + 20, (uint64_t)r->elems * MHI_ELEM_SIZE);
	le64_put(r->ctx + 28, r->iova);
	le64_put(r->ctx + 36, r->iova);
	chcfg = (le32_get(r->ctx + 0) & ~0xffu) | MHI_CHAN_STATE_ENABLED;
	le32_put(r->ctx + 0, chcfg);
	peach_mhi_dma_clean(r->ctx, MHI_CTX_STRIDE);

	/* Enqueue MHI_CMD_START_CHAN (18) on Command Ring and ring CRDB. */
	slot = g_peach.cmd.wp;
	cmd_iova = (uint64_t)g_peach.cmd.iova + (uint64_t)slot * MHI_ELEM_SIZE;
	elem = g_peach.cmd.va + slot * MHI_ELEM_SIZE;
	peach_elem_write(elem, 0ULL, 0u, (r->chan << 24) | (MHI_CMD_START_CHAN << 16));
	peach_mhi_dma_clean(elem, MHI_ELEM_SIZE);

	g_peach.cmd.wp = (slot + 1u) % g_peach.cmd.elems;
	new_wp = (uint64_t)g_peach.cmd.iova + (uint64_t)g_peach.cmd.wp * MHI_ELEM_SIZE;
	le64_put(g_peach.cmd.ctx + 36, new_wp);
	peach_mhi_dma_clean(g_peach.cmd.ctx, MHI_CTX_STRIDE);

	g_peach.cmd_pending_iova = cmd_iova;
	g_peach.cmd_pending_chan = r->chan;
	g_peach.cmd_done = false;
	g_peach.cmd_code = 0u;

	if (!mhi_doorbell64(MHI_REG_CRDB_LO, new_wp)) {
		hakios_pcie_say("peach_mhi: link lost ringing CRDB for ch %u\n", r->chan);
		return false;
	}

	for (unsigned ms = 0; ms < 5000u; ms++) {
		if (!peach_link_is_l0(NULL)) {
			g_peach.dead = true;
			hakios_pcie_say("peach_mhi: link lost waiting for CMD_START ch %u\n", r->chan);
			if (!g_peach.rddm_dumped) {
				peach_dump_bhi_error("CMD_START");
			}
			return false;
		}
		(void)peach_poll_event_ring(0u);
		if (g_peach.cmd_done) {
			if (g_peach.cmd_code != MHI_EV_CODE_SUCCESS) {
				hakios_pcie_say("peach_mhi: CMD_START ch %u failed (code=%u)\n",
				    r->chan, g_peach.cmd_code);
				return false;
			}
			return true;
		}
		if (g_peach.dead) {
			uint8_t *er0 = peach_event_ctx(0u);
			uint32_t mhist = 0xffffffffu, ee_now = 0xffffffffu;
			peach_mhi_dma_inval(er0, MHI_CTX_STRIDE);
			peach_mhi_dma_inval(g_peach.cmd.ctx, MHI_CTX_STRIDE);
			if (peach_link_is_l0(NULL)) {
				mhist = bar0_rd32(MHI_REG_STATUS);
				ee_now = bar0_rd32(g_peach.ep.bhioff + BHI_OFF_EXECENV);
			}
			hakios_pcie_say("peach_mhi: device died waiting for CMD_START ch %u "
			    "(MHISTATUS=%#x EE=%u ER0 rp=%#llx wp=%#llx acked=%#llx CR rp=%#llx wp=%#llx)\n",
			    r->chan, mhist, ee_now,
			    (unsigned long long)le64_get(er0 + 28), (unsigned long long)le64_get(er0 + 36),
			    (unsigned long long)g_peach.er_acked[0],
			    (unsigned long long)le64_get(g_peach.cmd.ctx + 28),
			    (unsigned long long)le64_get(g_peach.cmd.ctx + 36));
			if (!g_peach.rddm_dumped) {
				peach_dump_bhi_error("CMD_START");
			}
			return false;
		}
		if (ms == 250u || ms == 1000u || ms == 2500u) {
			(void)peach_mhi_dev_wake(true);
			for (uint32_t er = 0u; er < MHI_NUM_EVENT_RINGS; er++) {
				uint8_t *ectx = peach_event_ctx(er);
				peach_mhi_dma_inval(ectx, MHI_CTX_STRIDE);
				if (!mhi_doorbell64(g_peach.erdb_off + 8u * er, le64_get(ectx + 36))) {
					return false;
				}
			}
			if (!mhi_doorbell64(MHI_REG_CRDB_LO, new_wp)) {
				return false;
			}
		}
		sleep_ms(1);
	}
	{
		uint8_t *er0 = peach_event_ctx(0u);
		uint32_t mhist = 0xffffffffu, mhictrl = 0xffffffffu, ee_now = 0xffffffffu;
		peach_mhi_dma_inval(er0, MHI_CTX_STRIDE);
		peach_mhi_dma_inval(g_peach.cmd.ctx, MHI_CTX_STRIDE);
		if (peach_link_is_l0(NULL)) {
			mhist = bar0_rd32(MHI_REG_STATUS);
			mhictrl = bar0_rd32(MHI_REG_CTRL);
			ee_now = bar0_rd32(g_peach.ep.bhioff + BHI_OFF_EXECENV);
		}
		hakios_pcie_say("peach_mhi: CMD_START ch %u timed out "
		    "(MHISTATUS=%#x MHICTRL=%#x EE=%u ER0 rp=%#llx wp=%#llx acked=%#llx CR rp=%#llx wp=%#llx)\n",
		    r->chan, mhist, mhictrl, ee_now,
		    (unsigned long long)le64_get(er0 + 28), (unsigned long long)le64_get(er0 + 36),
		    (unsigned long long)g_peach.er_acked[0],
		    (unsigned long long)le64_get(g_peach.cmd.ctx + 28),
		    (unsigned long long)le64_get(g_peach.cmd.ctx + 36));
	}
	peach_dump_bhi_error("CMD_START");
	return false;
}

/* ---- public MHI lifecycle & IPCR API -------------------------------------------------------------- */

bool
peach_mhi_start(const struct hakios_pcie_ep *ep)
{
	const uint8_t *fw;
	uint64_t fw_size = 0;
	uint32_t sbl_bytes = 0, amss_off = 0, amss_bytes = 0, num_segs = 0;
	uint32_t ipcr_iova = 0, sbl_iova = 0, vec_iova = 0;
	void *ipcr_va = NULL, *sbl_va = NULL, *vec_va = NULL;
	uint64_t t0_us, sbl_ms = 0, amss_ms = 0;
	uint32_t b, e, status_before, status_cleared, st, mhistatus, ee, mhiver;
	bool clear_took;

	if (ep == NULL || ep->bar0 == NULL || ep->bar0_size < 0x1000u ||
	    ep->cfg0 == NULL || ep->smmu_phys == 0u) {
		hakios_pcie_say("peach_mhi: invalid endpoint descriptor\n");
		return false;
	}

	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = *ep;
	peach_window_invalidate();

	/* 1. Configure apps_smmu Stage-1 context bank & SMR for SID 0x1401 (skipping bank 79). */
	if (!peach_smmu_init(ep)) {
		return false;
	}

	/* 2. Allocate uncached MSI sink (16 KiB NC) and arm 32-vector EP MSI BEFORE BHI doorbell. */
	if (!peach_mhi_dma_alloc_nc(4096u, 4096u, &g_peach.msi_iova, &g_peach.msi_va)) {
		return false;
	}
	for (uint32_t off = 0u; off < 4096u; off += 4u) {
		le32_put((uint8_t *)g_peach.msi_va + off, PEACH_MSI_SINK_FILL);
	}
	peach_mhi_dma_clean(g_peach.msi_va, 4096u);
	if (!peach_msi_setup(ep, g_peach.msi_iova)) {
		return false;
	}

	/* 3. WCN7861 (0x110e) pre-MHI chip reset and verify EE == 0 [PBL]. */
	if (!peach_chip_reset(ep)) {
		return false;
	}

	/* 4. Load & validate split-ELF amss20.bin from fw/peach/. */
	fw = hakios_image_file("fw/peach", "amss20.bin", &fw_size, NULL);
	if (fw == NULL) {
		hakios_pcie_say("peach_mhi: fw/peach/amss20.bin not found in RAM disk\n");
		return false;
	}
	if (!peach_split_elf_check(fw, fw_size, &sbl_bytes, &amss_off, &amss_bytes, &num_segs)) {
		hakios_pcie_say("peach_mhi: invalid split-ELF amss20.bin (size=%llu)\n",
		    (unsigned long long)fw_size);
		return false;
	}
	hakios_pcie_say("peach_mhi: loaded fw/peach/amss20.bin (%llu B: SBL=%u B, AMSS=%u B in %u segs)\n",
	    (unsigned long long)fw_size, sbl_bytes, amss_bytes, num_segs);

	/* 5. Allocate MHI contexts/rings (32 KiB NC), IPCR RX/TX buffers, BHI SBL, BHIe vec table & 14 AMSS segments. */
	if (!peach_mhi_dma_alloc_nc(MHI_CTX_BLOCK_SIZE, 65536u, &g_peach.mhi_iova, (void **)&g_peach.mhi_va)) {
		return false;
	}
	if (!peach_mhi_dma_alloc((MHI_IPCR_RX_BUFS + MHI_IPCR_TX_BUFS) * MHI_IPCR_BUF_BYTES,
	    PEACH_SBL_BYTES, &ipcr_iova, &ipcr_va)) {
		return false;
	}
	for (uint32_t i = 0; i < MHI_IPCR_RX_BUFS; i++) {
		uint32_t off = i * MHI_IPCR_BUF_BYTES;
		g_peach.rx_bufs[i].va = (uint8_t *)ipcr_va + off;
		g_peach.rx_bufs[i].iova = ipcr_iova + off;
		g_peach.rx_bufs[i].cap = MHI_IPCR_BUF_BYTES;
		g_peach.rx_bufs[i].busy = false;
	}
	for (uint32_t i = 0; i < MHI_IPCR_TX_BUFS; i++) {
		uint32_t off = (MHI_IPCR_RX_BUFS + i) * MHI_IPCR_BUF_BYTES;
		g_peach.tx_bufs[i].va = (uint8_t *)ipcr_va + off;
		g_peach.tx_bufs[i].iova = ipcr_iova + off;
		g_peach.tx_bufs[i].cap = MHI_IPCR_BUF_BYTES;
		g_peach.tx_bufs[i].busy = false;
	}

	if (!peach_mhi_dma_alloc(sbl_bytes, PEACH_SBL_BYTES, &sbl_iova, &sbl_va)) {
		return false;
	}
	memcpy(sbl_va, fw, sbl_bytes);
	peach_mhi_dma_clean(sbl_va, sbl_bytes);

	if (!peach_mhi_dma_alloc(4096u, 4096u, &vec_iova, &vec_va)) {
		return false;
	}
	for (uint32_t i = 0; i < num_segs; i++) {
		uint32_t rem = amss_bytes - i * PEACH_BHIE_SEG_BYTES;
		uint32_t seg_len = rem < PEACH_BHIE_SEG_BYTES ? rem : PEACH_BHIE_SEG_BYTES;
		uint32_t seg_iova = 0;
		void *seg_va = NULL;
		uint8_t *ve = (uint8_t *)vec_va + i * sizeof(struct mhi_bhie_vec);

		if (!peach_mhi_dma_alloc(seg_len, PEACH_BHIE_SEG_BYTES, &seg_iova, &seg_va)) {
			return false;
		}
		memcpy(seg_va, fw + amss_off + (size_t)i * PEACH_BHIE_SEG_BYTES, seg_len);
		peach_mhi_dma_clean(seg_va, seg_len);
		le64_put(ve + 0, (uint64_t)seg_iova);
		le64_put(ve + 8, (uint64_t)seg_len);
	}
	peach_mhi_dma_clean(vec_va, (size_t)num_segs * sizeof(struct mhi_bhie_vec));

	/* 5b. Arm BHIe RXVEC crash dump (RDDM) BEFORE Phase A BHI SBL doorbell. */
	peach_rddm_setup();

	/* 6. Phase A: BHI SBL download (first 512 KiB). */
	b = g_peach.ep.bhioff;
	e = g_peach.ep.bhieoff;
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: PCIe link not L0 before BHI SBL\n");
		return false;
	}
	bar0_wr32(b + BHI_OFF_INTVEC, 0u);
	status_before = bar0_rd32(b + BHI_OFF_STATUS);
	bar0_wr32(b + BHI_OFF_STATUS, 0u);
	status_cleared = bar0_rd32(b + BHI_OFF_STATUS);
	clear_took = (status_cleared >> 30) != MHI_XFER_ERROR;

	bar0_wr32(b + BHI_OFF_IMGADDR_HI, 0u);
	bar0_wr32(b + BHI_OFF_IMGADDR_LO, sbl_iova);
	bar0_wr32(b + BHI_OFF_IMGSIZE, sbl_bytes);
	hakios_barrier();
	g_peach.seq = 1u;
	t0_us = now_us();
	bar0_wr32(b + BHI_OFF_IMGTXDB, g_peach.seq);

	{
		bool sbl_ok = false;

		for (unsigned ms = 0; ms < 5000u; ms++) {
			if (!peach_link_is_l0(NULL)) {
				hakios_pcie_say("peach_mhi: link lost during BHI SBL poll\n");
				peach_dump_bhi_error("BHI_SBL");
				return false;
			}
			mhistatus = bar0_rd32(MHI_REG_STATUS);
			if (mhistatus == 0xffffffffu) {
				sleep_ms(1);
				continue;
			}
			ee = bar0_rd32(b + BHI_OFF_EXECENV);
			if (ee == MHI_EE_RDDM || (mhistatus & MHI_STATUS_SYS_ERR) != 0u ||
			    ((mhistatus >> MHI_STATUS_STATE_SHIFT) & 0xffu) == MHI_STATE_SYS_ERR) {
				peach_dump_bhi_error("BHI_SBL");
				return false;
			}
			st = bar0_rd32(b + BHI_OFF_STATUS);
			if ((st >> 30) == MHI_XFER_SUCCESS) {
				sbl_ok = true;
				break;
			}
			if ((st >> 30) == MHI_XFER_ERROR) {
				if (st == 0xffffffffu && bar0_rd32(MHI_REG_STATUS) == 0xffffffffu) {
					sleep_ms(1);
					continue;
				}
				if (!clear_took && st == status_before) {
					sleep_ms(1);
					continue;
				}
				peach_dump_bhi_error("BHI_SBL");
				return false;
			}
			sleep_ms(1);
		}
		if (!sbl_ok) {
			hakios_pcie_say("peach_mhi: BHI SBL timeout (5000 ms)\n");
			peach_dump_bhi_error("BHI_SBL_TIMEOUT");
			return false;
		}
		sbl_ms = (now_us() - t0_us) / 1000ULL;
		hakios_pcie_say("peach_mhi: BHI SBL ok in %llu ms (BHI_STATUS=%#x)\n",
		    (unsigned long long)sbl_ms, st);
	}

	/* 7. Phase B: Wait MHI READY (READY==1, RESET==0), program contexts, transition to M0. */
	{
		bool ready = false;

		for (unsigned ms = 0; ms < 5000u; ms++) {
			if (!peach_link_is_l0(NULL)) {
				hakios_pcie_say("peach_mhi: link lost waiting for MHI READY\n");
				peach_smmu_dump_faults("MHI_READY");
				return false;
			}
			mhistatus = bar0_rd32(MHI_REG_STATUS);
			if (mhistatus != 0xffffffffu && (mhistatus & MHI_STATUS_READY) != 0u &&
			    (bar0_rd32(MHI_REG_CTRL) & MHI_CTRL_RESET) == 0u) {
				ready = true;
				break;
			}
			sleep_ms(1);
		}
		if (!ready) {
			uint32_t ctrl_now = 0xffffffffu, st_now = 0xffffffffu;
			if (peach_link_is_l0(NULL)) {
				ctrl_now = bar0_rd32(MHI_REG_CTRL);
				st_now = bar0_rd32(MHI_REG_STATUS);
			}
			hakios_pcie_say("peach_mhi: MHI READY timeout (CTRL=%#x STATUS=%#x)\n",
			    ctrl_now, st_now);
			peach_smmu_dump_faults("MHI_READY");
			return false;
		}
	}
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost after MHI READY\n");
		return false;
	}
	mhiver = bar0_rd32(MHI_REG_VER);
	hakios_pcie_say("peach_mhi: MHI READY (MHIVER=%#x STATUS=%#x)\n", mhiver, bar0_rd32(MHI_REG_STATUS));

	peach_mhi_contexts_init();
	if (!peach_mhi_contexts_program()) {
		return false;
	}
	peach_mhi_set_state(MHI_STATE_M0);

	/* 8. Phase C: Wait EE == SBL (1), then BHIe 14-segment AMSS download -> EE == AMSS (2) + M0. */
	{
		bool in_sbl = false, already_amss = false;

		for (unsigned ms = 0; ms < 5000u; ms++) {
			if (!peach_link_is_l0(NULL)) {
				hakios_pcie_say("peach_mhi: link lost waiting for EE=1 [SBL]\n");
				peach_dump_bhi_error("WAIT_SBL");
				return false;
			}
			mhistatus = bar0_rd32(MHI_REG_STATUS);
			if (mhistatus == 0xffffffffu) {
				sleep_ms(1);
				continue;
			}
			ee = bar0_rd32(b + BHI_OFF_EXECENV);
			if (ee == MHI_EE_RDDM || (mhistatus & MHI_STATUS_SYS_ERR) != 0u ||
			    ((mhistatus >> MHI_STATUS_STATE_SHIFT) & 0xffu) == MHI_STATE_SYS_ERR) {
				peach_dump_bhi_error("WAIT_SBL");
				return false;
			}
			if (ee == MHI_EE_AMSS || ee == MHI_EE_WFW) {
				already_amss = true;
				break;
			}
			if (ee == MHI_EE_SBL) {
				in_sbl = true;
				break;
			}
			sleep_ms(1);
		}
		if (!in_sbl && !already_amss) {
			hakios_pcie_say("peach_mhi: wait for EE=1 [SBL] timed out (EE=%u [%s])\n",
			    ee, peach_ee_name(ee));
			peach_smmu_dump_faults("WAIT_SBL");
			return false;
		}

		if (!already_amss) {
			bool bhie_ok = false;

			if (!peach_link_is_l0(NULL)) {
				hakios_pcie_say("peach_mhi: link lost before BHIe AMSS\n");
				peach_dump_bhi_error("BHIE_AMSS");
				return false;
			}
			g_peach.seq = (g_peach.seq + 1u) & MHI_SEQ_MASK;
			if (g_peach.seq == 0u) {
				g_peach.seq = 1u;
			}
			bar0_wr32(e + BHIE_OFF_TXVECADDR_HI, 0u);
			bar0_wr32(e + BHIE_OFF_TXVECADDR_LO, vec_iova);
			bar0_wr32(e + BHIE_OFF_TXVECSIZE, num_segs * (uint32_t)sizeof(struct mhi_bhie_vec));
			hakios_barrier();
			t0_us = now_us();
			bar0_wr32(e + BHIE_OFF_TXVECDB, g_peach.seq);

			for (unsigned ms = 0; ms < 10000u; ms++) {
				if (!peach_link_is_l0(NULL)) {
					hakios_pcie_say("peach_mhi: link lost during BHIe AMSS poll\n");
					peach_dump_bhi_error("BHIE_AMSS");
					return false;
				}
				mhistatus = bar0_rd32(MHI_REG_STATUS);
				if (mhistatus == 0xffffffffu) {
					sleep_ms(1);
					continue;
				}
				ee = bar0_rd32(b + BHI_OFF_EXECENV);
				if (ee == MHI_EE_RDDM || (mhistatus & MHI_STATUS_SYS_ERR) != 0u ||
				    ((mhistatus >> MHI_STATUS_STATE_SHIFT) & 0xffu) == MHI_STATE_SYS_ERR) {
					peach_dump_bhi_error("BHIE_AMSS");
					return false;
				}
				st = bar0_rd32(e + BHIE_OFF_TXVECSTATUS);
				if ((st & MHI_SEQ_MASK) == g_peach.seq) {
					if ((st >> 30) == MHI_XFER_SUCCESS) {
						bhie_ok = true;
						break;
					}
					if ((st >> 30) == MHI_XFER_ERROR) {
						hakios_pcie_say("peach_mhi: BHIe TXVECSTATUS error %#x\n", st);
						peach_dump_bhi_error("BHIE_AMSS");
						return false;
					}
				}
				sleep_ms(1);
			}
			if (!bhie_ok) {
				uint32_t txst = peach_link_is_l0(NULL) ? bar0_rd32(e + BHIE_OFF_TXVECSTATUS) : 0xffffffffu;
				hakios_pcie_say("peach_mhi: BHIe AMSS timeout (TXVECSTATUS=%#x)\n", txst);
				peach_dump_bhi_error("BHIE_TIMEOUT");
				return false;
			}
			amss_ms = (now_us() - t0_us) / 1000ULL;
		}
	}

	/* Wait for Mission Mode: EE == 2 [AMSS] AND MHI_STATE == 2 [M0]. */
	{
		bool amss_ok = false;
		uint32_t mhi_state = 0;

		for (unsigned ms = 0; ms < 10000u; ms++) {
			if (!peach_link_is_l0(NULL)) {
				hakios_pcie_say("peach_mhi: link lost waiting for AMSS/M0\n");
				peach_dump_bhi_error("WAIT_AMSS");
				return false;
			}
			mhistatus = bar0_rd32(MHI_REG_STATUS);
			if (mhistatus == 0xffffffffu) {
				sleep_ms(1);
				continue;
			}
			mhi_state = (mhistatus >> MHI_STATUS_STATE_SHIFT) & 0xffu;
			ee = bar0_rd32(b + BHI_OFF_EXECENV);
			if (ee == MHI_EE_RDDM || (mhistatus & MHI_STATUS_SYS_ERR) != 0u ||
			    mhi_state == MHI_STATE_SYS_ERR) {
				peach_dump_bhi_error("WAIT_AMSS");
				return false;
			}
			if ((ee == MHI_EE_AMSS || ee == MHI_EE_WFW) && mhi_state == MHI_STATE_M0) {
				amss_ok = true;
				break;
			}
			(void)peach_poll_event_ring(0u);
			sleep_ms(1);
		}
		if (!amss_ok) {
			hakios_pcie_say("peach_mhi: AMSS/M0 timeout (EE=%u [%s] STATE=%u [%s])\n",
			    ee, peach_ee_name(ee), mhi_state, peach_state_name(mhi_state));
			peach_smmu_dump_faults("WAIT_AMSS");
			return false;
		}
	}

	/* Assert DEV_WAKE (ch 127 = 1) to pin WCN7861 in M0. */
	if (!peach_link_is_l0(NULL)) {
		hakios_pcie_say("peach_mhi: link lost after AMSS/M0\n");
		return false;
	}
	if (!peach_mhi_dev_wake(true)) {
		hakios_pcie_say("peach_mhi: warning: DEV_WAKE doorbell out of BAR0 bounds\n");
	}
	/*
	 * Defer PCIE_SOC_WAKE (BAR0+0x3004 -> ack 0x01e04040==2) until after WLFW
	 * FW_READY_IND (peach_sta.c calls peach_mhi_force_wake(true) right after
	 * FW_READY_IND, where 0x01e04040 acks on poll #1; before FW_READY_IND it
	 * reads 0x0 and wastes 10 ms polling before timing out).
	 */
	peach_mhi_dma_inval(g_peach.msi_va, 4096u);
	{
		uint32_t msi_sink_word = le32_get((const uint8_t *)g_peach.msi_va + 0x40u);
		uint32_t ver_now = peach_link_is_l0(NULL) ? bar0_rd32(MHI_REG_VER) : 0xffffffffu;
		hakios_pcie_say("peach_mhi: AMSS UP (MHIVER=%#x EE=%u [%s] MHI_STATE=%u [%s] segs=%u sbl_ms=%llu amss_ms=%llu msi_sink=%#x)\n",
		    ver_now, ee, peach_ee_name(ee), MHI_STATE_M0, peach_state_name(MHI_STATE_M0),
		    num_segs, (unsigned long long)sbl_ms, (unsigned long long)amss_ms, msi_sink_word);
	}

	/*
	 * 9. Settle briefly after AMSS/M0 so WCN7861 finishes arming its MHI command-ring handler
	 *    after emitting EE_CHANGE -> AMSS (prevents intermittent CMD_START ch 20 timeout),
	 *    drain ER[0], start IPCR ch 20 (UL) then ch 21 (DL), then pre-queue 63 DL RX buffers.
	 */
	(void)peach_poll_event_ring(0u);
	sleep_ms(20);
	(void)peach_poll_event_ring(0u);
	if (!peach_ipcr_start_channel(&g_peach.ch_out)) {
		return false;
	}
	if (!peach_ipcr_start_channel(&g_peach.ch_in)) {
		return false;
	}
	g_peach.ipcr_ready = true;
	g_peach.started = true;
	__atomic_store_n(&g_peach.wake_held, true, __ATOMIC_RELEASE);
	__atomic_store_n(&g_peach.force_wake_pinned, false, __ATOMIC_RELEASE);
	__atomic_store_n(&g_peach.wake_refcnt, 0, __ATOMIC_RELEASE);
	g_peach.last_activity_us = now_us();
	{
		uint32_t posted = peach_ipcr_post_rx();
		hakios_pcie_say("peach_mhi: IPCR ch 20/21 started (%u DL RX buffers posted)\n", posted);
	}
	return true;
}

bool
peach_mhi_ipcr_send(const void *buf, uint32_t len, uint32_t timeout_ms)
{
	int tx_idx = -1;
	uint32_t slot, next;
	uint8_t *elem;
	uint64_t new_wp;
	uint64_t deadline_us;
	bool took_wake = false;
	bool ok = false;

	if (!g_peach.ipcr_ready || g_peach.dead || buf == NULL || len == 0u || len > MHI_IPCR_BUF_BYTES) {
		return false;
	}
	if (pcie0_aspm_mode() > 0u) {
		if (!peach_mhi_wake_sync()) {
			return false;
		}
		took_wake = true;
	} else if (!peach_wait_link_l0(NULL, 25000u)) {
		return false;
	}
	deadline_us = now_us() + (uint64_t)timeout_ms * 1000ULL;

	/* Find a free TX buffer (polling ER[0]/ER[1] if all 4 are in flight). */
	for (;;) {
		for (uint32_t i = 0; i < MHI_IPCR_TX_BUFS; i++) {
			if (!g_peach.tx_bufs[i].busy) {
				tx_idx = (int)i;
				break;
			}
		}
		if (tx_idx >= 0) {
			break;
		}
		(void)peach_poll_events();
		if (g_peach.dead || now_us() >= deadline_us) {
			goto out;
		}
		sleep_us(200);
	}

	slot = g_peach.ch_out.wp;
	next = (slot + 1u) % g_peach.ch_out.elems;
	if (next == g_peach.ch_out.rp) {
		(void)peach_poll_events();
		if (next == g_peach.ch_out.rp) {
			goto out;
		}
	}

	memcpy(g_peach.tx_bufs[tx_idx].va, buf, len);
	peach_mhi_dma_clean(g_peach.tx_bufs[tx_idx].va, len);
	g_peach.tx_bufs[tx_idx].busy = true;

	elem = g_peach.ch_out.va + slot * MHI_ELEM_SIZE;
	peach_elem_write(elem, g_peach.tx_bufs[tx_idx].iova, len & 0xffffu,
	    (MHI_PKT_TYPE_TRANSFER << 16) | MHI_TRE_IEOT);
	peach_mhi_dma_clean(elem, MHI_ELEM_SIZE);

	g_peach.ch_out.slot[slot] = (int8_t)tx_idx;
	g_peach.ch_out.wp = next;
	new_wp = (uint64_t)g_peach.ch_out.iova + (uint64_t)next * MHI_ELEM_SIZE;
	le64_put(g_peach.ch_out.ctx + 36, new_wp);
	peach_mhi_dma_clean(g_peach.ch_out.ctx, MHI_CTX_STRIDE);
	if (!mhi_doorbell64(g_peach.chdb_off + 8u * MHI_CHAN_IPCR_OUT, new_wp)) {
		goto out;
	}

	if (timeout_ms == 0u) {
		ok = true;
		goto out;
	}
	/* Wait for TX completion while preserving any Ch 21 RX packets in rx_q. */
	while (g_peach.tx_bufs[tx_idx].busy) {
		(void)peach_poll_events();
		if (!g_peach.tx_bufs[tx_idx].busy) {
			break;
		}
		if (g_peach.dead || now_us() >= deadline_us) {
			goto out;
		}
		sleep_us(200);
	}
	ok = true;
out:
	if (took_wake) {
		peach_mhi_wake_put();
	}
	return ok;
}

int
peach_mhi_ipcr_recv(void *buf, uint32_t cap, uint32_t timeout_ms)
{
	uint64_t deadline_us;

	if (!g_peach.ipcr_ready || buf == NULL || cap == 0u) {
		return -1;
	}
	if (g_peach.dead) {
		return -1;
	}
	deadline_us = now_us() + (uint64_t)timeout_ms * 1000ULL;

	for (;;) {
		if (pcie0_aspm_mode() == 0u || __atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE)) {
			(void)peach_poll_events();
		} else if (peach_er_has_pending()) {
			if (peach_mhi_wake_sync()) {
				(void)peach_poll_events();
				peach_mhi_wake_put();
			}
		}
		if (g_peach.rx_q_head != g_peach.rx_q_tail) {
			struct peach_rx_ready item = g_peach.rx_q[g_peach.rx_q_head];
			struct peach_ipcr_buf *rb = &g_peach.rx_bufs[item.slot];
			uint32_t copy_len = item.len < cap ? item.len : cap;

			g_peach.rx_q_head = (g_peach.rx_q_head + 1u) % MHI_IPCR_ELEMS;
			peach_mhi_dma_inval(rb->va, item.len);
			memcpy(buf, rb->va, copy_len);
			rb->busy = false;
			(void)peach_ipcr_post_rx();
			return (int)copy_len;
		}
		if (g_peach.dead) {
			return -1;
		}
		if (timeout_ms == 0u || now_us() >= deadline_us) {
			return 0;
		}
		sleep_us(200);
	}
}

static void
peach_mark_dead(const char *tag, uint32_t dbg0_hint, bool have_mhist, uint32_t mhist_val,
    bool have_ee, uint32_t ee_val)
{
	uint32_t dbg0 = dbg0_hint;
	uint32_t dbg1 = 0xffffffffu, link_sta = 0xffffffffu, pm_stts = 0xffffffffu;
	uint32_t mhist = have_mhist ? mhist_val : 0xffffffffu;
	uint32_t ee = have_ee ? ee_val : 0xffffffffu;
	bool link_l0;

	g_peach.dead = true;
	if (g_peach.dead_logged) {
		return;
	}
	g_peach.dead_logged = true;

	hakios_pcie_diag_read(&dbg0, &dbg1, &link_sta, &pm_stts);
	if (dbg0 == 0xffffffffu && g_peach.ep.dbi_debug0 != NULL) {
		dbg0 = dbg0_hint;
	}
	link_l0 = peach_link_is_l0(NULL);
	if (link_l0 && g_peach.ep.bar0 != NULL) {
		if (!have_mhist) {
			mhist = bar0_rd32(MHI_REG_STATUS);
		}
		if (!have_ee && g_peach.ep.bhioff >= 0x100u && (g_peach.ep.bhioff & 3u) == 0u &&
		    g_peach.ep.bhioff + BHI_OFF_EXECENV + 4u <= g_peach.ep.bar0_size) {
			ee = bar0_rd32(g_peach.ep.bhioff + BHI_OFF_EXECENV);
		}
	}
	hakios_pcie_say("peach_mhi: DEAD (%s): LTSSM dbg0=%#x (st=%#x) dbg1=%#x LINK_STA=%#x PARF_PM_STTS=%#x "
	    "MHISTATUS=%#x EE=%#x [%s] L0=%u\n",
	    tag, dbg0, dbg0 & 0x3fu, dbg1, link_sta, pm_stts, mhist, ee,
	    (ee != 0xffffffffu) ? peach_ee_name(ee) : "N/A", link_l0 ? 1u : 0u);
	peach_smmu_dump_faults(tag);
	if (link_l0 && (ee == MHI_EE_RDDM || (mhist != 0xffffffffu && (mhist & MHI_STATUS_SYS_ERR) != 0u))) {
		uint32_t b = g_peach.ep.bhioff;
		if (g_peach.ep.bar0 != NULL && b >= 0x100u && (b & 3u) == 0u &&
		    b + BHI_OFF_ERRDBG3 + 4u <= g_peach.ep.bar0_size) {
			uint32_t bhi_st = bar0_rd32(b + BHI_OFF_STATUS);
			uint32_t bhi_err = bar0_rd32(b + BHI_OFF_ERRCODE);
			uint32_t bhi_dbg1 = bar0_rd32(b + BHI_OFF_ERRDBG1);
			uint32_t bhi_dbg2 = bar0_rd32(b + BHI_OFF_ERRDBG2);
			uint32_t bhi_dbg3 = bar0_rd32(b + BHI_OFF_ERRDBG3);
			hakios_pcie_say("peach_mhi: DEAD (%s) BHI: STATUS=%#x ERRCODE=%#x DBG=%#x/%#x/%#x\n",
			    tag, bhi_st, bhi_err, bhi_dbg1, bhi_dbg2, bhi_dbg3);
		}
		if (g_peach.rddm_armed && !g_peach.rddm_dumped) {
			g_peach.rddm_dumped = true;
			peach_rddm_collect_and_decode();
		}
	}
}

static bool
peach_mhi_soc_wake_assert_locked(bool verbose)
{
	if (g_peach.dead || g_peach.ep.bar0 == NULL ||
	    !peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US)) {
		return false;
	}
	if (g_peach.soc_wake_held && g_peach.soc_wake_acked) {
		return true;
	}
	if (!g_peach.dev_wake_on) {
		if (!peach_mhi_dev_wake(true)) {
			if (verbose) {
				hakios_pcie_say("peach_mhi: soc_wake on failed (DEV_WAKE doorbell)\n");
			}
			return false;
		}
	}

	bar0_wr32(PCIE_SOC_WAKE_PCIE_LOCAL_REG, 1u);
	(void)bar0_rd32(PCIE_SOC_WAKE_PCIE_LOCAL_REG);
	g_peach.soc_wake_held = true;

	uint32_t val = 0xffffffffu;
	unsigned polls = 0u;
	for (unsigned i = 0u; i < 20u; i++) {
		polls = i + 1u;
		if (!peach_link_is_l0(NULL)) {
			val = 0xffffffffu;
			break;
		}
		/* Direct unlocked chip_rd32 to avoid recursive wake_sync while holding peach_wake_lock. */
		val = peach_chip_rd32(PCIE_SOC_WAKE_ACK_CHIP_REG);
		if (val == PCIE_SOC_WAKE_ACK_VAL) {
			break;
		}
		if (i + 1u < 20u) {
			sleep_us(500);
		}
	}
	bool ok = (val == PCIE_SOC_WAKE_ACK_VAL);
	g_peach.soc_wake_acked = ok;
	if (verbose || !ok) {
		hakios_pcie_say("peach_mhi: soc_wake on %s val=0x%x polls=%u\n",
		    ok ? "ok" : "timeout", val, polls);
	}
	return ok;
}

bool
peach_mhi_wake_sync(void)
{
	if (!g_peach.started || g_peach.dead || g_peach.ep.bar0 == NULL) {
		return false;
	}
	lck_mtx_lock(&peach_wake_lock);
	__atomic_fetch_add(&g_peach.wake_refcnt, 1, __ATOMIC_ACQ_REL);
	g_peach.last_activity_us = now_us();

	if (__atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE)) {
		lck_mtx_unlock(&peach_wake_lock);
		if (!peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US)) {
			lck_mtx_lock(&peach_wake_lock);
			if (__atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE) > 0) {
				__atomic_fetch_sub(&g_peach.wake_refcnt, 1, __ATOMIC_ACQ_REL);
			}
			lck_mtx_unlock(&peach_wake_lock);
			return false;
		}
		return true;
	}

	/* Sleeping in L1/M2: exit L1 first, then re-assert DEV_WAKE + PCIE_SOC_WAKE. */
	if (pcie0_aspm_mode() > 0u) {
		(void)pcie0_request_exit_l1();
	}
	if (!peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US)) {
		if (__atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE) > 0) {
			__atomic_fetch_sub(&g_peach.wake_refcnt, 1, __ATOMIC_ACQ_REL);
		}
		lck_mtx_unlock(&peach_wake_lock);
		return false;
	}
	if (!peach_mhi_soc_wake_assert_locked(false)) {
		if (__atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE) > 0) {
			__atomic_fetch_sub(&g_peach.wake_refcnt, 1, __ATOMIC_ACQ_REL);
		}
		/* Roll back partial hardware wake on ACK timeout when no other holder remains. */
		if (__atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE) == 0 &&
		    !__atomic_load_n(&g_peach.force_wake_pinned, __ATOMIC_ACQUIRE) &&
		    g_peach.ep.bar0 != NULL && peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US)) {
			if (g_peach.soc_wake_held) {
				bar0_wr32(PCIE_SOC_WAKE_PCIE_LOCAL_REG, 0u);
				(void)bar0_rd32(PCIE_SOC_WAKE_PCIE_LOCAL_REG);
				g_peach.soc_wake_held = false;
				g_peach.soc_wake_acked = false;
			}
			if (g_peach.dev_wake_on) {
				(void)peach_mhi_dev_wake(false);
			}
			if (!g_peach.soc_wake_held && !g_peach.dev_wake_on && pcie0_aspm_mode() > 0u) {
				pcie0_allow_l1();
			}
		}
		lck_mtx_unlock(&peach_wake_lock);
		return false;
	}
	__atomic_store_n(&g_peach.wake_held, true, __ATOMIC_RELEASE);
	__atomic_fetch_add(&g_peach.stat_wake_cycles, 1ULL, __ATOMIC_RELAXED);
	g_peach.last_activity_us = now_us();
	lck_mtx_unlock(&peach_wake_lock);
	return true;
}

void
peach_mhi_wake_put(void)
{
	lck_mtx_lock(&peach_wake_lock);
	if (__atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE) > 0) {
		__atomic_fetch_sub(&g_peach.wake_refcnt, 1, __ATOMIC_ACQ_REL);
	}
	g_peach.last_activity_us = now_us();
	lck_mtx_unlock(&peach_wake_lock);
}

void
peach_mhi_force_wake_unpin(void)
{
	lck_mtx_lock(&peach_wake_lock);
	__atomic_store_n(&g_peach.force_wake_pinned, false, __ATOMIC_RELEASE);
	g_peach.last_activity_us = now_us();
	lck_mtx_unlock(&peach_wake_lock);
}

bool
peach_mhi_wake_release_idle(uint64_t idle_threshold_us)
{
	uint64_t now;

	if (pcie0_aspm_mode() == 0u || !g_peach.started || g_peach.dead) {
		return false;
	}
	if (idle_threshold_us == 0ULL) {
		idle_threshold_us = PEACH_MHI_IDLE_RELEASE_US;
	}
	lck_mtx_lock(&peach_wake_lock);
	if ((!__atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE) &&
	     !g_peach.soc_wake_held && !g_peach.dev_wake_on) ||
	    __atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE) > 0 ||
	    __atomic_load_n(&g_peach.force_wake_pinned, __ATOMIC_ACQUIRE)) {
		lck_mtx_unlock(&peach_wake_lock);
		return false;
	}
	now = now_us();
	if (now >= g_peach.last_activity_us && (now - g_peach.last_activity_us) < idle_threshold_us) {
		lck_mtx_unlock(&peach_wake_lock);
		return false;
	}
	/* Do not drop wake if host-DRAM event rings already have pending firmware events. */
	if (peach_er_has_pending()) {
		lck_mtx_unlock(&peach_wake_lock);
		return false;
	}

	/*
	 * Clear SOC_WAKE (BAR0+0x3004) and DEV_WAKE doorbell only with confirmed L0.
	 * If link wake or DEV_WAKE deassertion fails, keep wake_held/state consistent and
	 * do NOT call pcie0_allow_l1() so software never claims idle while HW wake is stuck on.
	 */
	if (g_peach.soc_wake_held || g_peach.dev_wake_on) {
		if (g_peach.ep.bar0 == NULL || !peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US)) {
			lck_mtx_unlock(&peach_wake_lock);
			return false;
		}
	}
	if (g_peach.soc_wake_held) {
		bar0_wr32(PCIE_SOC_WAKE_PCIE_LOCAL_REG, 0u);
		(void)bar0_rd32(PCIE_SOC_WAKE_PCIE_LOCAL_REG);
		g_peach.soc_wake_held = false;
		g_peach.soc_wake_acked = false;
	}
	if (g_peach.dev_wake_on) {
		if (!peach_mhi_dev_wake(false)) {
			lck_mtx_unlock(&peach_wake_lock);
			return false;
		}
	}
	__atomic_store_n(&g_peach.wake_held, false, __ATOMIC_RELEASE);
	__atomic_fetch_add(&g_peach.stat_idle_releases, 1ULL, __ATOMIC_RELAXED);
	pcie0_allow_l1();
	lck_mtx_unlock(&peach_wake_lock);
	return true;
}

void
peach_mhi_get_pm_stats(struct peach_mhi_pm_stats *out)
{
	if (out == NULL) {
		return;
	}
	out->l1_exits = __atomic_load_n(&g_peach.stat_l1_exits, __ATOMIC_RELAXED);
	out->wake_cycles = __atomic_load_n(&g_peach.stat_wake_cycles, __ATOMIC_RELAXED);
	out->idle_releases = __atomic_load_n(&g_peach.stat_idle_releases, __ATOMIC_RELAXED);
	out->l1_samples = __atomic_load_n(&g_peach.stat_l1_samples, __ATOMIC_RELAXED);
	out->zero_mmio_polls = __atomic_load_n(&g_peach.stat_zero_mmio_polls, __ATOMIC_RELAXED);
	out->wake_refcnt = __atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE);
	out->wake_held = __atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE);
}

bool
peach_mhi_force_wake(bool enable)
{
	if (!enable) {
		bool cleared = true;

		lck_mtx_lock(&peach_wake_lock);
		__atomic_store_n(&g_peach.force_wake_pinned, false, __ATOMIC_RELEASE);
		if (g_peach.soc_wake_held) {
			if (g_peach.ep.bar0 != NULL && peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US)) {
				bar0_wr32(PCIE_SOC_WAKE_PCIE_LOCAL_REG, 0u);
				(void)bar0_rd32(PCIE_SOC_WAKE_PCIE_LOCAL_REG);
				g_peach.soc_wake_held = false;
				g_peach.soc_wake_acked = false;
			} else {
				cleared = false;
			}
		}
		if (cleared && pcie0_aspm_mode() > 0u &&
		    __atomic_load_n(&g_peach.wake_refcnt, __ATOMIC_ACQUIRE) == 0) {
			if (g_peach.dev_wake_on) {
				if (g_peach.ep.bar0 == NULL ||
				    !peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US) ||
				    !peach_mhi_dev_wake(false)) {
					cleared = false;
				}
			}
			if (cleared) {
				__atomic_store_n(&g_peach.wake_held, false, __ATOMIC_RELEASE);
				pcie0_allow_l1();
			}
		}
		lck_mtx_unlock(&peach_wake_lock);
		return cleared;
	}

	if (!g_peach.started) {
		return false;
	}
	lck_mtx_lock(&peach_wake_lock);
	if (pcie0_aspm_mode() > 0u) {
		(void)pcie0_request_exit_l1();
	}
	bool ok = peach_mhi_soc_wake_assert_locked(true);
	if (ok) {
		__atomic_store_n(&g_peach.force_wake_pinned, true, __ATOMIC_RELEASE);
		__atomic_store_n(&g_peach.wake_held, true, __ATOMIC_RELEASE);
		g_peach.last_activity_us = now_us();
	}
	lck_mtx_unlock(&peach_wake_lock);
	return ok;
}

bool
peach_mhi_check_alive(void)
{
	uint32_t dbg0 = PEACH_LTSSM_L0;
	uint32_t mhistatus, mhi_state, ee;
	bool took_wake = false;

	if (!g_peach.started || g_peach.dead || g_peach.ep.bar0 == NULL) {
		return false;
	}
	/* Zero-MMIO fast path when ASPM is active and link is cleanly sleeping in L1/M2. */
	if (pcie0_aspm_mode() > 0u && !__atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE)) {
		if (g_peach.ep.dbi_debug0 == NULL) {
			return true;
		}
		dbg0 = mmio_rd((vm_offset_t)g_peach.ep.dbi_debug0);
		uint32_t st = dbg0 & 0x3fu;
		if (peach_ltssm_is_l1(st)) {
			__atomic_fetch_add(&g_peach.stat_l1_samples, 1ULL, __ATOMIC_RELAXED);
			return true;
		}
		if (st == PEACH_LTSSM_L0 || st == PEACH_LTSSM_L0S) {
			return true;
		}
		/* Unexpected LTSSM state while sleeping: wake and perform full BAR0 alive check. */
		if (peach_mhi_wake_sync()) {
			took_wake = true;
		}
	}
	if (!peach_wait_link_l0(&dbg0, 25000u)) {
		if (took_wake) {
			peach_mhi_wake_put();
		}
		if (pcie0_aspm_mode() > 0u && peach_ltssm_is_l1(dbg0 & 0x3fu)) {
			/* NEVER mark dead on healthy L1/L1SS when ASPM L1 is active. */
			return true;
		}
		peach_mark_dead("check_alive_not_l0", dbg0, false, 0xffffffffu, false, 0xffffffffu);
		return false;
	}
	mhistatus = bar0_rd32(MHI_REG_STATUS);
	if (mhistatus == 0xffffffffu) {
		if (took_wake) {
			peach_mhi_wake_put();
		}
		peach_mark_dead("check_alive_bar0_ff", dbg0, true, mhistatus, false, 0xffffffffu);
		return false;
	}
	mhi_state = (mhistatus >> MHI_STATUS_STATE_SHIFT) & 0xffu;
	ee = bar0_rd32(g_peach.ep.bhioff + BHI_OFF_EXECENV);
	if (took_wake) {
		peach_mhi_wake_put();
	}
	if ((mhistatus & MHI_STATUS_SYS_ERR) != 0u || mhi_state == MHI_STATE_SYS_ERR || ee == MHI_EE_RDDM) {
		peach_mark_dead("check_alive_sys_err", dbg0, true, mhistatus, true, ee);
		return false;
	}
	return true;
}

bool
peach_mhi_poll_events(void)
{
	uint32_t dbg0 = PEACH_LTSSM_L0;

	if (!g_peach.started || g_peach.dead) {
		return false;
	}
	/*
	 * Zero-MMIO idle poll fast path: when ASPM is active and wake_held == false, check
	 * host-DRAM event rings first without touching BAR0 or doorbells so PCIe stays in L1/M2.
	 */
	if (pcie0_aspm_mode() > 0u && !__atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE)) {
		if (!peach_er_has_pending()) {
			__atomic_fetch_add(&g_peach.stat_zero_mmio_polls, 1ULL, __ATOMIC_RELAXED);
			if (g_peach.ep.dbi_debug0 != NULL) {
				uint32_t st = mmio_rd((vm_offset_t)g_peach.ep.dbi_debug0) & 0x3fu;
				if (peach_ltssm_is_l1(st)) {
					__atomic_fetch_add(&g_peach.stat_l1_samples, 1ULL, __ATOMIC_RELAXED);
				}
			}
			return true;
		}
		if (!peach_mhi_wake_sync()) {
			return !g_peach.dead;
		}
		(void)peach_poll_events();
		peach_mhi_wake_put();
		if (g_peach.dead) {
			peach_mark_dead("poll_events_dead", dbg0, false, 0xffffffffu, false, 0xffffffffu);
			return false;
		}
		return true;
	}
	if (!peach_wait_link_l0(&dbg0, 25000u)) {
		if (pcie0_aspm_mode() > 0u && peach_ltssm_is_l1(dbg0 & 0x3fu)) {
			return true;
		}
		peach_mark_dead("poll_events_not_l0", dbg0, false, 0xffffffffu, false, 0xffffffffu);
		return false;
	}
	(void)peach_poll_events();
	if (g_peach.dead) {
		peach_mark_dead("poll_events_dead", dbg0, false, 0xffffffffu, false, 0xffffffffu);
		return false;
	}
	return peach_mhi_check_alive();
}

uint32_t
peach_mhi_exec_env(void)
{
	uint32_t ee;
	bool took_wake = false;

	if (!g_peach.started || g_peach.ep.bar0 == NULL) {
		return 0xffffffffu;
	}
	if (g_peach.ep.bhioff < 0x100u || (g_peach.ep.bhioff & 3u) != 0u ||
	    g_peach.ep.bhioff + BHI_OFF_EXECENV + 4u > g_peach.ep.bar0_size) {
		return 0xffffffffu;
	}
	if (pcie0_aspm_mode() > 0u) {
		if (!peach_mhi_wake_sync()) {
			return 0xffffffffu;
		}
		took_wake = true;
	} else if (!peach_wait_link_l0(NULL, 25000u)) {
		return 0xffffffffu;
	}
	ee = bar0_rd32(g_peach.ep.bhioff + BHI_OFF_EXECENV);
	if (took_wake) {
		peach_mhi_wake_put();
	}
	return ee;
}

uint32_t
peach_mhi_state(void)
{
	uint32_t mhistatus;
	bool took_wake = false;

	if (!g_peach.started || g_peach.ep.bar0 == NULL) {
		return 0xffffffffu;
	}
	if (pcie0_aspm_mode() > 0u) {
		if (!peach_mhi_wake_sync()) {
			return 0xffffffffu;
		}
		took_wake = true;
	} else if (!peach_wait_link_l0(NULL, 25000u)) {
		return 0xffffffffu;
	}
	mhistatus = bar0_rd32(MHI_REG_STATUS);
	if (took_wake) {
		peach_mhi_wake_put();
	}
	if (mhistatus == 0xffffffffu) {
		return 0xffffffffu;
	}
	return (mhistatus >> MHI_STATUS_STATE_SHIFT) & 0xffu;
}

void
peach_mhi_stop(void)
{
	/* Unconditionally wake link back to L0 before releasing SOC_WAKE & DEV_WAKE. */
	if (pcie0_aspm_mode() > 0u || !__atomic_load_n(&g_peach.wake_held, __ATOMIC_ACQUIRE)) {
		(void)pcie0_request_exit_l1();
		(void)peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US);
	}
	if (g_peach.stat_l1_exits != 0ULL || g_peach.stat_wake_cycles != 0ULL ||
	    g_peach.stat_idle_releases != 0ULL || g_peach.stat_l1_samples != 0ULL) {
		hakios_pcie_say("peach_mhi: pm stats: l1_exits=%llu wake_cycles=%llu idle_releases=%llu "
		    "l1_samples=%llu zero_mmio_polls=%llu\n",
		    (unsigned long long)g_peach.stat_l1_exits,
		    (unsigned long long)g_peach.stat_wake_cycles,
		    (unsigned long long)g_peach.stat_idle_releases,
		    (unsigned long long)g_peach.stat_l1_samples,
		    (unsigned long long)g_peach.stat_zero_mmio_polls);
	}
	/* Normal thread context stop: release PCIE_SOC_WAKE then deassert DEV_WAKE while keeping link in L0. */
	lck_mtx_lock(&peach_wake_lock);
	__atomic_store_n(&g_peach.force_wake_pinned, false, __ATOMIC_RELEASE);
	if (g_peach.soc_wake_held) {
		g_peach.soc_wake_held = false;
		g_peach.soc_wake_acked = false;
		if (g_peach.ep.bar0 != NULL && peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US)) {
			bar0_wr32(PCIE_SOC_WAKE_PCIE_LOCAL_REG, 0u);
			(void)bar0_rd32(PCIE_SOC_WAKE_PCIE_LOCAL_REG);
		}
	}
	if (g_peach.dev_wake_on && g_peach.ep.bar0 != NULL && peach_wait_link_l0(NULL, PEACH_MHI_L1_EXIT_MAX_US)) {
		(void)peach_mhi_dev_wake(false);
	}
	__atomic_store_n(&g_peach.wake_held, false, __ATOMIC_RELEASE);
	__atomic_store_n(&g_peach.wake_refcnt, 0, __ATOMIC_RELEASE);
	lck_mtx_unlock(&peach_wake_lock);
	g_peach.ipcr_ready = false;
}

void
peach_mhi_quiesce_ep_nolock(void)
{
	/* Strictly lock-free, sleep-free, allocation-free EP quiesce for panic / loader_return / teardown. */
	if (__atomic_exchange_n(&g_peach.ep_quiesced, true, __ATOMIC_ACQ_REL)) {
		return;
	}
	g_peach.ipcr_ready = false;
	g_peach.started = false;
	__atomic_store_n(&g_peach.wake_held, false, __ATOMIC_RELEASE);
	__atomic_store_n(&g_peach.force_wake_pinned, false, __ATOMIC_RELEASE);
	__atomic_store_n(&g_peach.wake_refcnt, 0, __ATOMIC_RELEASE);

	if (!peach_link_is_l0(NULL)) {
		g_peach.soc_wake_held = false;
		g_peach.soc_wake_acked = false;
		return;
	}

	/* 0. Release PCIE_SOC_WAKE if held (silent, sleep-free, link-L0 guarded). */
	if (g_peach.soc_wake_held) {
		g_peach.soc_wake_held = false;
		g_peach.soc_wake_acked = false;
		if (g_peach.ep.bar0 != NULL && peach_link_is_l0(NULL)) {
			bar0_wr32(PCIE_SOC_WAKE_PCIE_LOCAL_REG, 0u);
			(void)bar0_rd32(PCIE_SOC_WAKE_PCIE_LOCAL_REG);
		}
	}

	/* 1. Disable EP MSI Enable and Bus Master Enable before touching PERST#. */
	if (g_peach.ep.cfg0 != NULL) {
		if (g_peach.msi_enabled && g_peach.ep.msi_cap >= 0x40u && g_peach.ep.msi_cap <= 0xf0u &&
		    peach_link_is_l0(NULL)) {
			uint32_t head = cfg_rd32(g_peach.ep.msi_cap);
			if (head != 0xffffffffu && peach_link_is_l0(NULL)) {
				uint16_t ctl = (uint16_t)(head >> 16);
				cfg_wr32(g_peach.ep.msi_cap,
				    (head & 0xffffu) | ((uint32_t)(ctl & ~PEACH_MSI_CTL_EN) << 16));
			}
			g_peach.msi_enabled = false;
		}
		if (peach_link_is_l0(NULL)) {
			uint32_t cmd = cfg_rd32(PEACH_PCI_COMMAND);
			if (cmd != 0xffffffffu && peach_link_is_l0(NULL)) {
				cfg_wr32(PEACH_PCI_COMMAND, (cmd & 0xffffu) & ~PEACH_PCI_CMD_BME);
			}
		}
	}

	/* 2. Assert MHICTRL RESET and spin briefly (no sleep) while link stays in L0. */
	if (g_peach.ep.bar0 != NULL && peach_link_is_l0(NULL)) {
		bar0_wr32(MHI_REG_CTRL, MHI_CTRL_RESET);
		for (unsigned i = 0; i < 100u; i++) {
			if (!peach_link_is_l0(NULL)) {
				break;
			}
			uint32_t c = bar0_rd32(MHI_REG_CTRL);
			if (c == 0xffffffffu || (c & MHI_CTRL_RESET) == 0u) {
				break;
			}
			spin_us(10);
		}
	}
}

void
peach_mhi_quiesce_smmu_nolock(void)
{
	/*
	 * Strictly lock-free, sleep-free, allocation-free SMMU teardown AFTER PERST# LOW.
	 * Intentionally skips hakios_smmu_lock (unsafe in panic / loader_return context);
	 * touches ONLY our dedicated SMR/S2CR/CB and uses CB-local TLBIASID so shared
	 * UEFI Core 0 context banks (CB0..CB5, e.g. USB DWC3) are never disrupted.
	 */
	if (__atomic_exchange_n(&g_peach.smmu_quiesced, true, __ATOMIC_ACQ_REL)) {
		return;
	}

	/*
	 * Disconnect SID, disable CB, CB-local spin-only TLBI, clear CB_FSR, zero TTBR0,
	 * and restore CBA2R/CBAR (never write Stage-2 CBAR, never write GR0 SGFSR,
	 * never write CB_RESUME, and never log inside lock-free/IRQ-off quiesce).
	 * Order matches sound.c's proven SM8850 teardown sequence.
	 */
	if (g_peach.smmu_active && g_peach.smmu_cb_va != 0 && g_peach.smmu_gr0 != 0) {
		/* 1. Restore SMR and S2CR to saved values (disconnecting the stream). */
		mmio_wr(g_peach.smmu_gr0 + SMMU_SMR(g_peach.smmu_smr_idx), g_peach.old_smr);
		mmio_wr(g_peach.smmu_gr0 + SMMU_S2CR(g_peach.smmu_smr_idx), g_peach.old_s2cr);
		hakios_barrier();

		/* 2. Disable Stage-1 translation. */
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_SCTLR, 0u);
		hakios_barrier();

		/* 3. CB-local spin-only TLBI (NEVER global TLBIALLNSNH!). */
		(void)peach_smmu_cb_tlbi(true);

		/* 4. Clear residual CB faults (GR0 SMMU_SGFSR is strictly read-only). */
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_FSR, SMMU_FSR_ALL);

		/* 5. Zero TTBR0 and restore CBA2R/CBAR (never writing Stage-2 CBAR). */
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TTBR0, 0u);
		mmio_wr(g_peach.smmu_cb_va + SMMU_CB_TTBR0 + 4u, 0u);
		mmio_wr(g_peach.smmu_gr1 + SMMU_CBA2R(g_peach.smmu_cb), g_peach.old_cba2r);
		if (((g_peach.old_cbar >> 16) & 3u) != 0u) {
			mmio_wr(g_peach.smmu_gr1 + SMMU_CBAR(g_peach.smmu_cb), g_peach.old_cbar);
		}
		hakios_barrier();
		g_peach.smmu_active = false;
	}
}

void
peach_mhi_quiesce_nolock(void)
{
	peach_mhi_quiesce_ep_nolock();
	peach_mhi_quiesce_smmu_nolock();
}

void
peach_mhi_free_dma(void)
{
	/* Called ONLY in normal thread context AFTER PERST# + SMMU teardown. */
	for (uint32_t i = 0; i < g_peach.alloc_count; i++) {
		bool was_uncached = (g_peach.allocs[i].uncached_va != 0);

		if (was_uncached) {
			ml_io_unmap(g_peach.allocs[i].uncached_va, g_peach.allocs[i].size);
			g_peach.allocs[i].uncached_va = 0;
		}
		if (g_peach.allocs[i].va != 0) {
#if !defined(HAKIOS_MMIO_TEST)
			if (was_uncached) {
				/*
				 * Clean/invalidate cached DRAM alias after unmapping the
				 * VM_WIMG_WCOMB alias so recycled pages never carry stale lines.
				 */
				hakios_cache_flush(g_peach.allocs[i].va,
				    g_peach.allocs[i].va + g_peach.allocs[i].size);
			}
#endif
			kmem_free(kernel_map, g_peach.allocs[i].va, g_peach.allocs[i].size);
			g_peach.allocs[i].va = 0;
		}
	}
	g_peach.alloc_count = 0;

	for (uint32_t s = 0; s < PEACH_L3_SLOTS; s++) {
		if (g_peach.pt_l3_va[s] != 0) {
			kmem_free(kernel_map, g_peach.pt_l3_va[s], PEACH_PT_ALLOC_BYTES);
			g_peach.pt_l3_va[s] = 0;
		}
	}
	if (g_peach.pt_l2_va != 0) {
		kmem_free(kernel_map, g_peach.pt_l2_va, PEACH_PT_ALLOC_BYTES);
		g_peach.pt_l2_va = 0;
	}
	if (g_peach.pt_l1_va != 0) {
		kmem_free(kernel_map, g_peach.pt_l1_va, PEACH_PT_ALLOC_BYTES);
		g_peach.pt_l1_va = 0;
	}

	if (g_peach.smmu_map_base != 0) {
		ml_io_unmap(g_peach.smmu_map_base, g_peach.smmu_map_size);
		g_peach.smmu_map_base = 0;
	}
	g_peach.smmu_map_size = 0;
	g_peach.smmu_cb_va = 0;
	g_peach.smmu_gr1 = 0;
	g_peach.smmu_gr0 = 0;
	g_peach.smmu_mapped = false;
	g_peach.msi_va = NULL;
	g_peach.mhi_va = NULL;
	memset(g_peach.rddm_segs, 0, sizeof(g_peach.rddm_segs));
	memset(g_peach.rddm_seg_iova, 0, sizeof(g_peach.rddm_seg_iova));
	g_peach.rddm_vec_va = NULL;
	g_peach.rddm_vec_iova = 0u;
	g_peach.rddm_num_segs = 0u;
	g_peach.rddm_seq = 0u;
	g_peach.rddm_armed = false;
	g_peach.rddm_dumped = false;
	g_peach.soc_wake_held = false;
	g_peach.soc_wake_acked = false;
	g_peach.dead_logged = false;
}
