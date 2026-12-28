/*
 * SM8850 (Kaanapali / OnePlus 15 infiniti) PCIe RC0 + QMP Gen3x2 PHY v900 + WCN7861 (17cb:110e)
 * Milestone 3.1/3.2/3.3 bring-up driver: power, clocks, PHY lock, LTSSM L0, CFG0 enumeration,
 * BAR0/BAR2 placement, MHI/BHI EXECENV read, BHI/BHIe AMSS firmware load (peach_mhi.c), QMI WLFW
 * handshake (peach_wlfw.c), CE/WMI/DP/WPA2/station bring-up (peach_{ce,wmi,dp,wpa,sta}.c), and
 * lock-free shared-rail-safe quiesce.
 *
 * Boot arguments (opt-in; absent or pcie=0 with wifi=0 performs zero MMIO, RPMh, TLMM, or SMMU):
 *   pcie=N          0 (default): off unless wifi=1 on a pcie-wcn7861 board; 1: read-only survey of
 *                   cmd-db, GCC, TCSR 0x01fd5044, TLMM 16/18/19/102/103/104, and apps_smmu (bank 79
 *                   blacklisted); 2: full M3.1 bring-up through QMP PHY lock, LTSSM L0, WCN7861
 *                   17cb:110e enum, BAR0/BAR2 placement, MHI/BHI EXECENV read, and clean quiesce;
 *                   3: M3.2a bring-up (pcie=2 + SMMU + MSI + BHI SBL + MHI M0 + BHIe AMSS + IPCR);
 *                   4: M3.2b bring-up (pcie=3 + QMI WLFW FW_READY + board-2.bin + MISSION);
 *                   5: M3.3a passive-scan bench (pcie=4 + peach_wifi_start(scan_only=true), then
 *                   clean teardown);
 *                   6: M3.3b full station + en0 (early en0 attach, keep_up=1 default, peach_wifi_start).
 *   wifi=N          On pcie-wcn7861 boards when pcie= is absent or 0, wifi!=0 selects mode 6
 *                   (verifies fw/peach/amss20.bin, attaches early en0, keep_up=1, qdss=1).
 *   pcie_gen=N      Target PCIe link speed 1..3 (default 2, Gen2 x2, since Gen3 requires CX/MX NOM).
 *   pcie_physeq=N   1 (default): full 191-write SM8850 QMP v900 sequence; 0: minimal power/start
 *                   frame writes only (diagnostic).
 *   pcie_rails=N    1 (default): vote WCN7861 rails + L3I_E0 and pulse WLAN_EN; 0: skip rail and
 *                   PMU bring-up (debug only).
 *   pcie_ant_rail=N 1 (default): include L8B_E0 (vdd-wlan-ant-share, 2500 mV); 0: skip L8B_E0.
 *   pcie_wcal=N     0 (default): never vote vrm.wcal (0x47808); 1: opt-in debug vote only.
 *   pcie_stop=N     0 (default): run all steps; 1..11: stop cleanly after step N and quiesce.
 *   pcie_keep=N     0 (default for pcie=2..5): quiesce cleanly at end of self-test; 1 (default for
 *                   pcie=6 / wifi=1): leave link up until loader_return calls hakios_pcie_quiesce().
 *   pcie_qdss=N     1 (default): enable QDSS config in WLFW; 0: skip optional QDSS trace download.
 *   bt=N            Checked for WCN7861 rail coexistence: when bt!=0, keep shared L2G_E0, L3G_E0,
 *                   S1J_E1, S2J_E1, and C1A_E0 rails enabled on quiesce.
 *
 * Hardware safety invariants:
 *   - SMPS rails (S1J_E1, S2J_E1, S7F_E0, S8F_E0) use 2-word VRM votes only (voltage + enable);
 *     VRM_MODE is NEVER written to an SMPS rail.
 *   - Shared/always-on rails S7F_E0 (UFS vccq parent + BT), S8F_E0 (BT), L3I_E0 (UFS PHY refgen),
 *     L1D_E0 (AO PLL), and L3D_E0 (AO QREF) are NEVER voted off on error or quiesce.
 *   - L15B_E0 (audio + USB) and PMH0104 GPIO5 (BT_EN) are NEVER touched.
 *   - TLMM GPIOs 204/205 (EGPIO) and the 0x0f000000..0x0f0fffff XPU hole are NEVER touched.
 *   - TCSR mapping touches ONLY offset +0x044 (0x01fd5044, TCSR_PCIE_0_CLKREF_EN).
 *   - apps_smmu bank 79 (contexts - 2 on SM8850) is explicitly blacklisted and NEVER accessed.
 *   - Regions >= 0x40000000 (DBI, iATU, CFG0, BAR0) are mapped with ml_io_map_unmappable(..., VM_WIMG_IO).
 *   - hakios_pcie_quiesce() is strictly lock-free and sleep-free for panic / loader_return safety.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <vm/memory_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/board/sta.h>

#include "kernel.h"
#include "board.h"

#define HAKIOS_MMIO_SYNC
#include "mmio.h"
#include "time.h"
#include "log.h"
#include "cmd_db.h"
#include "smmu.h"
#include "pcie_phy_sm8850.h"
#include "peach.h"

extern lck_mtx_t hakios_smmu_lock;
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

void hakios_pcie_init(void);
void hakios_pcie_stop(void);
void hakios_pcie_quiesce(void);
void hakios_pcie_sn4_set_active(bool active);
void hakios_pcie_diag_read(uint32_t *dbg0_out, uint32_t *dbg1_out,
    uint32_t *link_sta_out, uint32_t *pm_stts_out);

/* ---- state & synchronization ---------------------------------------------------------------------- */

static LCK_GRP_DECLARE(pcie_lck_grp, "hakios-pcie");
static LCK_MTX_DECLARE(pcie_sn4_lock, &pcie_lck_grp);

static volatile bool pcie_quiescing;
static volatile bool pcie_quiesce_req;
static volatile bool pcie_hw_active;
static volatile bool pcie_teardown_done;
static volatile bool pcie_clean_teardown_claimed;
static volatile bool pcie_thread_started;
static volatile bool peach_mhi_active;
static volatile bool peach_mhi_stopped;
static volatile bool peach_mhi_ep_quiesced;
static volatile bool peach_mhi_smmu_quiesced;
static volatile bool peach_wlfw_active;
static volatile bool peach_wifi_active = false;
static volatile bool peach_wifi_stop_claimed = false;
static volatile bool peach_station_started = false;
static volatile bool pcie_done;
static volatile int pcie_result;
static uint32_t pcie_init_mode = 0;

static vm_offset_t gcc_base, tlmm_base, tcsr_base, smmu_base, rsc_base;
static vm_offset_t parf_base, phy_base, dbi_base, atu_base, cfg_base, bar0_base;
static const struct cmd_db_header *cmd_db;
static uint32_t cmd_db_size;
static uint32_t tcsr_off;

#define HAKIOS_TLMM tlmm_base
#include "tlmm.h"

/* RPMh polling helper: spin when quiescing (panic / loader_return), sleep during normal bring-up. */
static void
pcie_wait_us(uint32_t us)
{
	if (__atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE)) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}

#define sleep_us pcie_wait_us
#include "rpmh.h"
#include "qcom_icc.h"
#undef sleep_us

/* ---- replayable loader log buffer ----------------------------------------------------------------- */

#define PCIE_KEPT_LINES 256u
static char pcie_kept[PCIE_KEPT_LINES][192];
static unsigned pcie_kept_count;
static bool pcie_kept_replayed;

static int
pcie_vsay(const char *format, va_list list)
{
	char line[320];
	int length;
	bool to_console = !__atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE) && ml_get_interrupts_enabled();

	length = vsnprintf(line, sizeof(line), format, list);
	if (length >= (int)sizeof(line) && format != NULL) {
		size_t flen = strlen(format);
		if (flen > 0 && format[flen - 1] == '\n') {
			line[sizeof(line) - 2] = '\n';
			line[sizeof(line) - 1] = '\0';
		}
	}
	loader_log_line(line);
	if (to_console) {
		printf("%s", line);
	}
	strlcpy(pcie_kept[pcie_kept_count++ % PCIE_KEPT_LINES], line, sizeof(pcie_kept[0]));
	return length;
}

static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	va_list list;
	int length;

	va_start(list, format);
	length = pcie_vsay(format, list);
	va_end(list);
	return length;
}

void
hakios_pcie_say(const char *fmt, ...)
{
	va_list list;

	va_start(list, fmt);
	(void)pcie_vsay(fmt, list);
	va_end(list);
}

static uint32_t pcie_dbi_exp_cap;
static uint32_t pcie_ep_exp_cap;

static void
pcie_kept_replay(void)
{
	unsigned start;

	if (pcie_kept_count == 0 || pcie_kept_replayed) {
		return;
	}
	pcie_kept_replayed = true;
	loader_log_line("pcie: run log replay:\n");
	start = pcie_kept_count > PCIE_KEPT_LINES ? pcie_kept_count - PCIE_KEPT_LINES : 0;
	for (unsigned i = start; i < pcie_kept_count; i++) {
		char out[200];
		const char *line = pcie_kept[i % PCIE_KEPT_LINES];
		size_t len = strlen(line);

		if (len > 0 && line[len - 1] == '\n') {
			snprintf(out, sizeof(out), "> %s", line);
		} else {
			snprintf(out, sizeof(out), "> %s\n", line);
		}
		loader_log_line(out);
	}
}

/* ---- SM8850 register constants -------------------------------------------------------------------- */

/* GCC power domains & collapse vote */
#define GCC_PCIE_0_BCR                  0x6b000u
#define GCC_PCIE_0_GDSC                 0x6b004u
#define GCC_PCIE_0_CFG_GDSCR            0x6b008u
#define GCC_PCIE_0_PHY_GDSC             0x6c000u
#define GCC_PCIE_0_PHY_CFG_GDSCR        0x6c004u
#define GCC_PCIE_0_LINK_DOWN_BCR        0x6c014u
#define GCC_PCIE_0_PHY_BCR              0x6c01cu
#define GCC_PCIE_0_NOCSR_COM_PHY_BCR    0x6c020u
#define GCC_PCIE_0_PHY_NOCSR_COM_BCR    0x6c028u
#define GCC_APCS_GDSC_COLLAPSE          0x5214cu
#define GCC_COLLAPSE_PCIE_0             (1u << 0)
#define GCC_COLLAPSE_PCIE_0_PHY         (1u << 2)
#define GCC_GDSCR_PWR_ON                (1u << 31)
#define GCC_CFG_GDSCR_PWR_DN_COMPLETE   (1u << 15)
#define GCC_CFG_GDSCR_PWR_UP_COMPLETE   (1u << 16)

/* GCC vote registers (SM8850: BIT(11) in 0x52000 is NOT PCIe; qmip moved to 0x52010 BIT(19)) */
#define GCC_VOTE0                       0x52000u
#define GCC_VOTE1                       0x52008u
#define GCC_VOTE2                       0x52010u
#define GCC_VOTE3                       0x52018u
#define GCC_VOTE0_PCIE_MASK             ((1u << 12) | (1u << 19) | (1u << 20) | (1u << 22))
#define GCC_VOTE1_PCIE_MASK             0x7fu
#define GCC_VOTE2_QMIP_BIT              (1u << 19)
#define GCC_VOTE2_RSCC_BITS             ((1u << 20) | (1u << 21))
#define GCC_VOTE2_PCIE_MASK             (GCC_VOTE2_QMIP_BIT | GCC_VOTE2_RSCC_BITS)
#define GCC_VOTE3_PHY_AUX_BIT           (1u << 31)

/* GCC CBCRs (SM8850 +0x10 shifts on pipe/phy_rchng and new phy_aux) */
#define GCC_CBCR_CFG_NOC_ANOC_AHB       0x10050u
#define GCC_CBCR_CNOC_SF_AXI            0x10058u
#define GCC_CBCR_AGGRE_NOC_AXI          0x10068u
#define GCC_CBCR_DDRSS_SF_QTB           0x1007cu
#define GCC_CBCR_QMIP_AHB               0x6b018u
#define GCC_CBCR_SLV_Q2A_AXI            0x6b01cu
#define GCC_CBCR_SLV_AXI                0x6b020u
#define GCC_CBCR_MSTR_AXI               0x6b030u
#define GCC_CBCR_CFG_AHB                0x6b040u
#define GCC_CBCR_AUX                    0x6b044u
#define GCC_CBCR_PHY_AUX                0x6b054u
#define GCC_CBCR_PIPE                   0x6b064u
#define GCC_CBCR_PHY_RCHNG              0x6b074u
#define GCC_CBCR_CLK_OFF                (1u << 31)

/* GCC RCGs & pipe mux (SM8850 +0x10 shifts + new phy_aux_rcg) */
#define GCC_RCG_PHY_RCHNG               0x6b078u
#define GCC_PIPE_MUX                    0x6b090u
#define GCC_RCG_AUX                     0x6b094u
#define GCC_RCG_PHY_AUX                 0x6b0acu
#define GCC_RCG_CMD_UPDATE              (1u << 0)
#define GCC_RCG_CFG_OFF                 0x4u
#define GCC_RCG_CFG_TCXO                0x0u
#define GCC_RCG_CFG_100MHZ              ((6u << 8) | 5u) /* 0x605: GPLL0_OUT_EVEN, div=3 */
#define GCC_PIPE_MUX_PHY                0u
#define GCC_PIPE_MUX_TCXO               2u

/* PARF wrapper */
#define PARF_SYS_CTRL                   0x0000u
#define PARF_SYS_CTRL_MSTR_AXI_CLK_EN   (1u << 29)
#define PARF_PM_CTRL                    0x0020u
#define PARF_PM_CTRL_REQ_NOT_ENTR_L1    (1u << 5)
#define PARF_PM_STTS                    0x0024u
#define PARF_PHY_CTRL                   0x0040u
#define PARF_PHY_CTRL_TEST_PWR_DOWN     (1u << 0)
#define PARF_MHI_CLK_RESET_CTRL         0x0174u
#define PARF_MHI_CLK_RESET_BYPASS       (1u << 4)
#define PARF_AXI_MSTR_WR_ADDR_HALT      0x01a8u
#define PARF_AXI_MSTR_WR_HALT_EN        (1u << 31)
#define PARF_LTSSM                      0x01b0u
#define PARF_LTSSM_EN                   (1u << 8)
#define PARF_INT_ALL_STATUS             0x0224u
#define PARF_INT_ALL_CLEAR              0x0228u
#define PARF_INT_ALL_MASK               0x022cu
#define PARF_STATUS                     0x0230u
#define PARF_DBI_BASE_ADDR              0x0350u
#define PARF_DBI_BASE_ADDR_HI           0x0354u
#define PARF_SLV_ADDR_SPACE_SIZE        0x0358u
#define PARF_SLV_ADDR_SPACE_SIZE_HI     0x035cu
#define PARF_ATU_BASE_ADDR              0x0634u
#define PARF_ATU_BASE_ADDR_HI           0x0638u
#define PARF_DEVICE_TYPE                0x1000u
#define PARF_DEVICE_TYPE_RC             0x4u
#define PARF_BDF_TO_SID_TABLE           0x2000u
#define PARF_BDF_TO_SID_CFG             0x2c00u
#define PARF_BDF_TO_SID_BYPASS          (1u << 0)

/* DW Root Port DBI */
#define DBI_VENDOR_DEVICE_ID            0x0000u
#define DBI_COMMAND                     0x0004u
#define DBI_BUS_NUMBERS                 0x0018u
#define DBI_IO_BASE_LIMIT               0x001cu
#define DBI_MEM_BASE_LIMIT              0x0020u
#define DBI_PREF_BASE_LIMIT             0x0024u
#define DBI_PREF_BASE_HI                0x0028u
#define DBI_PREF_LIMIT_HI               0x002cu
#define DBI_IO_UPPER                    0x0030u
#define DBI_CAP_PTR                     0x0034u
#define DBI_PORT_DEBUG0                 0x0728u
#define DBI_PORT_DEBUG1                 0x072cu
#define DBI_PORT_DEBUG1_LINK_UP         (1u << 4)
#define DBI_LTSSM_MASK                  0x3fu
#define DBI_LTSSM_L0                    0x11u
#define PCI_CMD_MEM_EN                  (1u << 1)
#define PCI_CMD_BUS_MASTER              (1u << 2)
#define PCI_EXP_LINK_CAP                0x0cu
#define PCI_EXP_LINK_CAP_ASPM_L1        (1u << 11)
#define PCI_EXP_LINK_CAP_CLKPM          (1u << 18)
#define PCI_EXP_LINK_CTL_STA            0x10u
#define PCI_EXP_LNKCTL_ASPM_MASK        0x3u
#define PCI_EXP_LNKCTL_ASPM_L1          0x2u
#define PCI_EXP_LNKCTL_CLKREQ_EN        (1u << 8)
#define PCI_EXP_LINK_CTL2               0x30u
#define PCI_EXT_CAP_START               0x100u
#define PCI_EXT_CAP_ID_L1SS             0x001eu
#define PCI_L1SS_CAP                    0x04u
#define PCI_L1SS_CTL1                   0x08u
#define PCI_L1SS_CAP_ASPM_L1_1          (1u << 2)
#define PCI_L1SS_CAP_ASPM_L1_2          (1u << 3)
#define PCI_L1SS_CAP_L1_PM_SS           (1u << 4)
#define PCI_L1SS_ASPM_MASK              (PCI_L1SS_CAP_ASPM_L1_1 | PCI_L1SS_CAP_ASPM_L1_2)

/* Outbound iATU (unrolled, 0x200 stride) */
#define ATU_STRIDE                      0x200u
#define ATU_CTRL1                       0x00u
#define ATU_CTRL2                       0x04u
#define ATU_BASE_LO                     0x08u
#define ATU_BASE_HI                     0x0cu
#define ATU_LIMIT                       0x10u
#define ATU_TARGET_LO                   0x14u
#define ATU_TARGET_HI                   0x18u
#define ATU_UPPER_LIMIT                 0x20u
#define ATU_TYPE_MEM                    0u
#define ATU_TYPE_CFG0                   4u
#define ATU_CTRL2_ENABLE                (1u << 31)

/* WCN7861 endpoint & MHI / BHI registers */
#define PCIE_WCN7861_VID_DID            0x110e17cbu
#define PCIE_ENDPOINT_RID               0x0100u
#define PCIE_SID_ROOT                   0x1400u
#define PCIE_SID_ENDPOINT               0x1401u

#define MHI_REGLEN                      0x0000u
#define MHI_VER                         0x0008u
#define MHI_BHIOFF                      0x0028u
#define MHI_BHIEOFF                     0x002cu
#define MHI_CTRL                        0x0038u
#define MHI_STATUS                      0x0048u

#define BHI_VERSION_MINOR               0x0000u
#define BHI_VERSION_MAJOR               0x0004u
#define BHI_EXECENV                     0x0028u
#define BHI_STATUS                      0x002cu
#define BHI_ERRCODE                     0x0030u

/* RPMh VRM offsets */
#define VRM_REG_VOLTAGE                 0x0u
#define VRM_REG_ENABLE                  0x4u
#define VRM_REG_MODE                    0x8u
#define VRM_MODE_NPM                    7u

/* Rail flags */
#define RAIL_KIND_LDO                   0u
#define RAIL_KIND_SMPS                  1u
#define RAIL_KIND_CLK                   2u
#define RAIL_KIND_RO                    3u

#define RAIL_KEEP_FOREVER               (1u << 0) /* NEVER vote off (S7F, S8F, L3I, L1D, L3D) */
#define RAIL_SHARED_BT                  (1u << 1) /* Keep on during quiesce when bt != 0 */
#define RAIL_OPT_ANT                    (1u << 2) /* Controlled by pcie_ant_rail */

struct pcie_rail_desc {
	const char *name;
	const char *supply;
	uint16_t    mv;
	uint8_t     kind;
	uint8_t     flags;
};

static const struct pcie_rail_desc pcie_rail_table[] = {
	{ "L2G_E0", "vdd-wlan-aon",       1800u, RAIL_KIND_LDO,  RAIL_SHARED_BT },
	{ "L3G_E0", "vdd-wlan-io12",      1200u, RAIL_KIND_LDO,  RAIL_SHARED_BT },
	{ "S1J_E1", "vdd-wlan-cx",         950u, RAIL_KIND_SMPS, RAIL_SHARED_BT },
	{ "S2J_E1", "vdd-wlan-dig",        950u, RAIL_KIND_SMPS, RAIL_SHARED_BT },
	{ "S7F_E0", "vdd-wlan-rfa2",      1328u, RAIL_KIND_SMPS, RAIL_KEEP_FOREVER | RAIL_SHARED_BT },
	{ "S8F_E0", "vdd-wlan-rfa1",      1876u, RAIL_KIND_SMPS, RAIL_KEEP_FOREVER | RAIL_SHARED_BT },
	{ "L8B_E0", "vdd-wlan-ant-share", 2500u, RAIL_KIND_LDO,  RAIL_OPT_ANT },
	{ "C1A_E0", "rf_clk",                0u, RAIL_KIND_CLK,  RAIL_SHARED_BT },
	{ "L3I_E0", "vdda-phy",            880u, RAIL_KIND_LDO,  RAIL_KEEP_FOREVER },
	{ "L1D_E0", "vdda-pll",           1200u, RAIL_KIND_RO,   RAIL_KEEP_FOREVER },
	{ "L3D_E0", "vdda-qref",           880u, RAIL_KIND_RO,   RAIL_KEEP_FOREVER },
};
#define PCIE_RAIL_COUNT (sizeof(pcie_rail_table) / sizeof(pcie_rail_table[0]))

/* Runtime bring-up tracking for exact reverse-order teardown */
static uint32_t rail_addr[PCIE_RAIL_COUNT];
static volatile bool rail_voted[PCIE_RAIL_COUNT];
static uint32_t wcal_addr;
static volatile bool wcal_voted;

#define PCIE_SN4_IDLE_KBPS      50000ull

static struct hakios_icc_bcm bcm_sn4, bcm_sh0, bcm_mc0;
static volatile bool sn4_voted;
static volatile bool sn4_is_active;
static uint64_t sn4_active_kbps;

static volatile bool gdsc_uncollapsed;
static volatile bool gcc_clocks_voted;
static uint32_t added_vote0, added_vote1, added_vote2_qmip, added_vote3;
static bool tcsr_was_on;
static volatile bool tcsr_enabled;
static volatile bool parf_configured, phy_powered, pipe_mux_on_phy, ltssm_enabled;
static uint32_t saved_parf_pm_ctrl;
static volatile bool parf_pm_ctrl_saved;
enum pcie_aspm_state {
	PCIE_ASPM_OFF = 0,
	PCIE_ASPM_ENABLING = 1,
	PCIE_ASPM_ON = 2,
	PCIE_ASPM_QUIESCED = 3,
};
static uint32_t saved_rc_lctl, saved_ep_lctl;
static uint32_t saved_rc_l1ss_ctl1, saved_ep_l1ss_ctl1;
static uint32_t pcie_dbi_l1ss_cap, pcie_ep_l1ss_cap;
static volatile bool pcie_aspm_lctl_saved;
static volatile bool pcie_aspm_l1ss_saved;
static volatile bool pcie_aspm_quiesce_req;
static volatile uint32_t pcie_aspm_state;
static volatile uint32_t pcie_aspm_mmio_lock;
static volatile uint32_t pcie_aspm_requested;
static volatile uint32_t pcie_aspm_active_mode;
static volatile bool atu0_enabled, atu1_enabled, ep_cmd_enabled;
static volatile bool perst_asserted, wlan_en_touched, pins_changed;
static uint32_t saved_clkreq_cfg, saved_wake_cfg;
static bool bt_coex_active;

/* ---- pure testable helpers ------------------------------------------------------------------------ */

/* CRC-8, polynomial 0x07, MSB-first, init 0x00, over requester ID high byte then low byte. */
static uint8_t
pcie_bdf_crc8(uint16_t bdf)
{
	uint8_t crc = 0;
	const uint8_t bytes[2] = { (uint8_t)(bdf >> 8), (uint8_t)(bdf & 0xffu) };

	for (unsigned i = 0; i < 2; i++) {
		crc ^= bytes[i];
		for (unsigned bit = 0; bit < 8; bit++) {
			crc = (crc & 0x80u) ? (uint8_t)((uint8_t)(crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
		}
	}
	return crc;
}

static uint64_t
pcie_bar_size(uint32_t mask)
{
	uint32_t bits;
	uint64_t size;

	if (mask == 0u || mask == 0xffffffffu || (mask & 1u) != 0u) {
		return 0;
	}
	bits = mask & ~0xfu;
	if (bits == 0u) {
		return 0;
	}
	size = (uint64_t)(~bits) + 1ull;
	return (size & (size - 1ull)) == 0ull ? size : 0ull;
}

static bool
pcie_bar_is64(uint32_t mask)
{
	return (mask & 6u) == 4u;
}

static uint64_t
pcie_bar_place(uint64_t base, uint64_t bytes, uint64_t size)
{
	uint64_t at;

	if (size == 0 || size > bytes || (size & (size - 1ull)) != 0ull) {
		return 0;
	}
	at = (base + size - 1ull) & ~(size - 1ull);
	if (at < base || at + size > base + bytes) {
		return 0;
	}
	return at;
}

static uint32_t
pcie_mem_base_limit(uint64_t base, uint64_t bytes)
{
	uint64_t last;

	if (bytes == 0) {
		return 0x0000fff0u;
	}
	last = base + bytes - 1ull;
	return (uint32_t)((last & 0xfff00000ull) | ((base >> 16) & 0xfff0ull));
}

static uint32_t
pcie_lane_kbps(unsigned gen)
{
	if (gen >= 3u) {
		return 984500u;
	}
	if (gen == 2u) {
		return 500000u;
	}
	return 250000u;
}

/* Pick lowest free SMMU context bank bottom-up while EXPLICITLY blacklisting bank 79 (contexts - 2). */
static uint32_t
pcie_smmu_pick_free(const bool *used, uint32_t contexts)
{
	uint32_t tz_bank = contexts >= 2u ? contexts - 2u : ~0u;

	for (uint32_t cb = 0; cb < contexts; cb++) {
		if (cb == 79u || cb == tz_bank) {
			continue;
		}
		if (!used[cb]) {
			return cb;
		}
	}
	return ~0u;
}

static bool
pcie_id_pending(uint32_t id)
{
	return id == 0xffffffffu || (id & 0xffffu) == 0x0001u;
}

static const char *
pcie_execenv_name(uint32_t ee)
{
	switch (ee) {
	case 0x0u: return "PBL";
	case 0x1u: return "SBL";
	case 0x2u: return "AMSS";
	case 0x3u: return "RDDM";
	case 0x4u: return "WFW";
	case 0x5u: return "PTHRU";
	case 0x6u: return "EDL";
	case 0x7u: return "FP";
	default:   return "UNKNOWN";
	}
}

/* ---- low-level helpers ---------------------------------------------------------------------------- */

static bool
pcie_pin_safe(uint16_t pin)
{
	/* Never touch EGPIO pins (204/205) or out-of-range pins. */
	return pin < 204u;
}

static bool
pcie_rpmh_send(const uint32_t *addr, const uint32_t *data, unsigned count, bool leaving)
{
	const struct hakios_board *b = hakios_board();
	const char *problem;

	if (!leaving) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc_base, b->rpmh.tcs_offset, addr, data, count);
	if (!leaving) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		say("pcie: RPMh error (%u cmds, first %#x): %s\n", count, addr[0], problem);
	}
	return problem == NULL;
}

static bool
pcie_sn4_vote(uint64_t kbps, bool leaving)
{
	const struct hakios_board *b = hakios_board();
	struct hakios_icc_bcm *list[1] = { &bcm_sn4 };
	const char *problem;

	if (!leaving) {
		hakios_rpmh_lock();
	}
	if (kbps == 0) {
		hakios_icc_raw(&bcm_sn4, 0, 0);
	} else {
		struct hakios_icc_demand d = {
			.avg_kbps = kbps,
			.peak_kbps = kbps,
			.buswidth = 8u,
			.channels = 1u,
		};
		hakios_icc_aggregate(&bcm_sn4, &d, 1);
	}
	problem = hakios_icc_send(rsc_base, b->rpmh.tcs_offset, list, 1);
	if (!leaving) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		say("pcie: SN4 BCM vote (%llu kB/s) failed: %s\n", (unsigned long long)kbps, problem);
		return false;
	}
	return true;
}

static bool
pcie_sn4_can_scale_locked(void)
{
	return __atomic_load_n(&sn4_voted, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&pcie_clean_teardown_claimed, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE) &&
	    rsc_base != 0;
}

/*
 * Dynamic PCIe0 NoC (SN4) BCM scaling while link stays in L0 (no ASPM L1):
 *   active == true  -> full negotiated link bandwidth (e.g. 1,000,000 kB/s on Gen2x2)
 *   active == false -> idle floor 50,000 kB/s (NEVER 0 while link is up)
 * Tracks current state to avoid redundant RPMh votes.
 * Serialized with clean teardown / stop via pcie_sn4_lock so a scaling vote can never race
 * past the teardown check and fire after SN4 is zeroed.
 */
void
hakios_pcie_sn4_set_active(bool active)
{
	uint64_t kbps;

	if (!pcie_sn4_can_scale_locked()) {
		return;
	}
	lck_mtx_lock(&pcie_sn4_lock);
	if (!pcie_sn4_can_scale_locked() ||
	    active == __atomic_load_n(&sn4_is_active, __ATOMIC_ACQUIRE)) {
		lck_mtx_unlock(&pcie_sn4_lock);
		return;
	}
	kbps = active ? (sn4_active_kbps ? sn4_active_kbps : PCIE_SN4_IDLE_KBPS) : PCIE_SN4_IDLE_KBPS;
	if (kbps < PCIE_SN4_IDLE_KBPS) {
		kbps = PCIE_SN4_IDLE_KBPS;
	}
	if (pcie_sn4_vote(kbps, false)) {
		__atomic_store_n(&sn4_is_active, active, __ATOMIC_RELEASE);
	}
	lck_mtx_unlock(&pcie_sn4_lock);
}

static bool
pcie_wait_bits_set(vm_offset_t reg, uint32_t mask, unsigned tries, uint32_t step_us, unsigned *used)
{
	for (unsigned i = 0; i < tries; i++) {
		if ((rd(reg) & mask) == mask) {
			if (used != NULL) {
				*used = i;
			}
			return true;
		}
		if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
			break;
		}
		pcie_wait_us(step_us);
	}
	if (used != NULL) {
		*used = tries;
	}
	return (rd(reg) & mask) == mask;
}

static bool
pcie_wait_bits_clear(vm_offset_t reg, uint32_t mask, unsigned tries, uint32_t step_us, unsigned *used)
{
	for (unsigned i = 0; i < tries; i++) {
		if ((rd(reg) & mask) == 0u) {
			if (used != NULL) {
				*used = i;
			}
			return true;
		}
		if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
			break;
		}
		pcie_wait_us(step_us);
	}
	if (used != NULL) {
		*used = tries;
	}
	return (rd(reg) & mask) == 0u;
}

/* ---- Step 0: RO survey (pcie=1 stops here) -------------------------------------------------------- */

static bool
pcie_survey_cmd_db(bool want_wcal)
{
	if (!hakios_cmd_db_valid(cmd_db)) {
		say("pcie: invalid cmd-db header\n");
		return false;
	}
	for (unsigned i = 0; i < PCIE_RAIL_COUNT; i++) {
		const struct pcie_rail_desc *r = &pcie_rail_table[i];
		uint32_t addr = hakios_cmd_db_address(cmd_db, cmd_db_size, r->name);
		unsigned kind = (addr >> 16) & 7u;

		rail_addr[i] = addr;
		say("pcie: cmd-db rail %-6s (%-18s) addr=%#x kind=%u mv=%u\n",
		    r->name, r->supply, addr, kind, r->mv);
		if (addr == 0 || kind != CMD_DB_VRM) {
			if (r->kind != RAIL_KIND_RO && !(r->flags & RAIL_OPT_ANT)) {
				say("pcie: required VRM rail %s missing or wrong kind (%#x)\n", r->name, addr);
				return false;
			}
		}
	}
	if (want_wcal) {
		wcal_addr = hakios_cmd_db_address(cmd_db, cmd_db_size, "vrm.wcal");
		say("pcie: cmd-db opt-in vrm.wcal addr=%#x\n", wcal_addr);
	}
	if (!hakios_icc_find(&bcm_sn4, cmd_db, cmd_db_size, "SN4", 0)) {
		say("pcie: required BCM SN4 not found in cmd-db\n");
		return false;
	}
	say("pcie: cmd-db BCM SN4 addr=%#x unit=%u width=%u vcd=%u\n",
	    bcm_sn4.address, bcm_sn4.unit, bcm_sn4.width, bcm_sn4.vcd);
	if (hakios_icc_find(&bcm_sh0, cmd_db, cmd_db_size, "SH0", 0)) {
		say("pcie: cmd-db BCM SH0 addr=%#x unit=%u width=%u vcd=%u\n",
		    bcm_sh0.address, bcm_sh0.unit, bcm_sh0.width, bcm_sh0.vcd);
	}
	if (hakios_icc_find(&bcm_mc0, cmd_db, cmd_db_size, "MC0", 0)) {
		say("pcie: cmd-db BCM MC0 addr=%#x unit=%u width=%u vcd=%u\n",
		    bcm_mc0.address, bcm_mc0.unit, bcm_mc0.width, bcm_mc0.vcd);
	}
	return true;
}

static void
pcie_survey_gcc_tcsr_tlmm(void)
{
	const struct hakios_board *b = hakios_board();
	const struct { const char *name; uint16_t pin; } pins[] = {
		{ "WLAN_EN",      b->pcie.wlan_en },
		{ "SW_CTRL",      b->pcie.sw_ctrl },
		{ "WLAN_SW_CTRL", b->pcie.wlan_sw_ctrl },
		{ "PERST#",       b->pcie.perst },
		{ "CLKREQ#",      b->pcie.clkreq },
		{ "WAKE#",        b->pcie.wake },
	};

	say("pcie: GCC GDSC pcie0=%#x cfg=%#x phy=%#x cfg=%#x collapse=%#x\n",
	    rd(gcc_base + GCC_PCIE_0_GDSC), rd(gcc_base + GCC_PCIE_0_CFG_GDSCR),
	    rd(gcc_base + GCC_PCIE_0_PHY_GDSC), rd(gcc_base + GCC_PCIE_0_PHY_CFG_GDSCR),
	    rd(gcc_base + GCC_APCS_GDSC_COLLAPSE));
	say("pcie: GCC votes 52000=%#x 52008=%#x 52010=%#x 52018=%#x\n",
	    rd(gcc_base + GCC_VOTE0), rd(gcc_base + GCC_VOTE1),
	    rd(gcc_base + GCC_VOTE2), rd(gcc_base + GCC_VOTE3));
	say("pcie: GCC CBCRs slv=%#x mstr=%#x cfg=%#x aux=%#x phy_aux=%#x pipe=%#x q2a=%#x\n",
	    rd(gcc_base + GCC_CBCR_SLV_AXI), rd(gcc_base + GCC_CBCR_MSTR_AXI),
	    rd(gcc_base + GCC_CBCR_CFG_AHB), rd(gcc_base + GCC_CBCR_AUX),
	    rd(gcc_base + GCC_CBCR_PHY_AUX), rd(gcc_base + GCC_CBCR_PIPE),
	    rd(gcc_base + GCC_CBCR_SLV_Q2A_AXI));
	say("pcie: GCC CBCRs cnoc=%#x anoc=%#x ddrss=%#x cfganoc=%#x qmip=%#x rchng=%#x\n",
	    rd(gcc_base + GCC_CBCR_CNOC_SF_AXI), rd(gcc_base + GCC_CBCR_AGGRE_NOC_AXI),
	    rd(gcc_base + GCC_CBCR_DDRSS_SF_QTB), rd(gcc_base + GCC_CBCR_CFG_NOC_ANOC_AHB),
	    rd(gcc_base + GCC_CBCR_QMIP_AHB), rd(gcc_base + GCC_CBCR_PHY_RCHNG));
	say("pcie: GCC RCGs aux=%#x/%#x phy_aux=%#x/%#x rchng=%#x/%#x pipe_mux=%#x\n",
	    rd(gcc_base + GCC_RCG_AUX), rd(gcc_base + GCC_RCG_AUX + GCC_RCG_CFG_OFF),
	    rd(gcc_base + GCC_RCG_PHY_AUX), rd(gcc_base + GCC_RCG_PHY_AUX + GCC_RCG_CFG_OFF),
	    rd(gcc_base + GCC_RCG_PHY_RCHNG), rd(gcc_base + GCC_RCG_PHY_RCHNG + GCC_RCG_CFG_OFF),
	    rd(gcc_base + GCC_PIPE_MUX));
	say("pcie: TCSR clkref (%#x) = %#x\n", b->pcie.tcsr_clkref, rd(tcsr_base + tcsr_off));
	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
		if (!pcie_pin_safe(pins[i].pin)) {
			say("pcie: TLMM %s gpio%u skipped (out of safe range)\n", pins[i].name, pins[i].pin);
			continue;
		}
		say("pcie: TLMM %-12s gpio%-3u cfg=%#x io=%#x in=%u\n",
		    pins[i].name, pins[i].pin, rd(GPIO_CFG(pins[i].pin)),
		    rd(GPIO_IO(pins[i].pin)), gpio_get(pins[i].pin) ? 1u : 0u);
	}
}

static void
pcie_survey_smmu(void)
{
	uint32_t scr0, idr0, idr1, idr2, matches, contexts;
	uint32_t free_smr = ~0u, free_cb;
	bool used_cb[128] = { false };
	bool saw_1400 = false, saw_1401 = false;

	/* Strictly read-only scan of SMMU global page 0; NEVER read context bank 79 (contexts - 2)! */
	lck_mtx_lock(&hakios_smmu_lock);
	scr0 = rd(smmu_base + SMMU_SCR0);
	idr0 = rd(smmu_base + SMMU_IDR0);
	idr1 = rd(smmu_base + SMMU_IDR1);
	idr2 = rd(smmu_base + SMMU_IDR2);
	matches = idr0 & 0xffu;
	if (matches > 128u) {
		matches = 128u;
	}
	contexts = idr1 & 0xffu;
	if (contexts > 128u) {
		contexts = 128u;
	}
	say("pcie: apps_smmu SCR0=%#x IDR0=%#x (SMRs=%u) IDR1=%#x (CBs=%u) IDR2=%#x (OAS[7:4]=%u OAS[2:0]=%u)\n",
	    scr0, idr0, matches, idr1, contexts, idr2, (idr2 >> 4) & 7u, idr2 & 7u);
	for (uint32_t n = 0; n < matches; n++) {
		uint32_t smr = rd(smmu_base + SMMU_SMR(n));
		uint32_t s2cr = rd(smmu_base + SMMU_S2CR(n));

		if (smr & (1u << 31)) {
			uint32_t sid = smr & 0x7fffu;
			uint32_t mask = (smr >> 16) & 0x7fffu;
			uint32_t type = (s2cr >> 16) & 3u;
			uint32_t cb = s2cr & 0xffu;

			say("pcie: apps_smmu SMR[%u]=%#x (sid=%#x mask=%#x) S2CR=%#x (type=%u cb=%u)\n",
			    n, smr, sid, mask, s2cr, type, cb);
			if (type == 0u && cb < 128u) {
				used_cb[cb] = true;
			}
			if (((sid ^ PCIE_SID_ROOT) & ~mask) == 0u) {
				saw_1400 = true;
			}
			if (((sid ^ PCIE_SID_ENDPOINT) & ~mask) == 0u) {
				saw_1401 = true;
			}
		} else if (free_smr == ~0u) {
			free_smr = n;
		}
	}
	free_cb = pcie_smmu_pick_free(used_cb, contexts);
	lck_mtx_unlock(&hakios_smmu_lock);

	say("pcie: apps_smmu summary: free_smr=%u free_cb=%u (bank 79 blacklisted) sid1400=%u sid1401=%u\n",
	    free_smr, free_cb, saw_1400 ? 1u : 0u, saw_1401 ? 1u : 0u);
}

void
hakios_pcie_diag_read(uint32_t *dbg0_out, uint32_t *dbg1_out,
    uint32_t *link_sta_out, uint32_t *pm_stts_out)
{
	uint32_t dbg0 = 0xffffffffu, dbg1 = 0xffffffffu, link_sta = 0xffffffffu, pm_stts = 0xffffffffu;

	if (__atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE)) {
		if (dbi_base != 0) {
			dbg0 = rd(dbi_base + DBI_PORT_DEBUG0);
			dbg1 = rd(dbi_base + DBI_PORT_DEBUG1);
			if (pcie_dbi_exp_cap != 0u) {
				link_sta = rd(dbi_base + pcie_dbi_exp_cap + PCI_EXP_LINK_CTL_STA) >> 16;
			}
		}
		if (parf_base != 0) {
			pm_stts = rd(parf_base + PARF_PM_STTS);
		}
	}
	if (dbg0_out != NULL) {
		*dbg0_out = dbg0;
	}
	if (dbg1_out != NULL) {
		*dbg1_out = dbg1;
	}
	if (link_sta_out != NULL) {
		*link_sta_out = link_sta;
	}
	if (pm_stts_out != NULL) {
		*pm_stts_out = pm_stts;
	}
}

/* Walk PCIe Extended Capabilities (0x100..0xff0) for `cap_id`; returns 0 if absent. */
static uint32_t
pcie_find_ext_cap(vm_offset_t base, uint16_t cap_id)
{
	uint32_t pos = PCI_EXT_CAP_START;

	if (base == 0) {
		return 0u;
	}
	for (unsigned hops = 0; hops < 32u && pos >= PCI_EXT_CAP_START && pos <= 0xff0u && (pos & 3u) == 0u; hops++) {
		uint32_t hdr = rd(base + pos);
		uint16_t id = (uint16_t)(hdr & 0xffffu);
		uint32_t next = (hdr >> 20) & 0xffcu;

		if (hdr == 0u || hdr == 0xffffffffu) {
			break;
		}
		if (id == cap_id) {
			return pos;
		}
		if (next == 0u || next == pos) {
			break;
		}
		pos = next;
	}
	return 0u;
}

/* Force link back to L0 and restore saved EP & RC0 LNKCTL (+ L1SS if enabled); caller guarantees clocks are voted. */
static void
pcie_aspm_restore_l0_nolock(void)
{
	bool link_is_l0 = false;

	if (parf_base != 0) {
		wr(parf_base + PARF_PM_CTRL, rd(parf_base + PARF_PM_CTRL) | PARF_PM_CTRL_REQ_NOT_ENTR_L1);
	}
	if (!__atomic_load_n(&pcie_aspm_lctl_saved, __ATOMIC_ACQUIRE)) {
		return;
	}
	if (dbi_base != 0) {
		for (unsigned i = 0; i < 500u; i++) {
			if ((rd(dbi_base + DBI_PORT_DEBUG1) & DBI_PORT_DEBUG1_LINK_UP) != 0u &&
			    (rd(dbi_base + DBI_PORT_DEBUG0) & DBI_LTSSM_MASK) == DBI_LTSSM_L0) {
				link_is_l0 = true;
				break;
			}
			spin_us(10);
		}
	}
	/* Disable ASPM in reverse order: downstream (EP) first, then upstream (RC0). */
	if (link_is_l0 && cfg_base != 0 && pcie_ep_exp_cap != 0u &&
	    pcie_ep_exp_cap + PCI_EXP_LINK_CTL_STA < 0x100u &&
	    __atomic_load_n(&atu0_enabled, __ATOMIC_ACQUIRE)) {
		wr(cfg_base + pcie_ep_exp_cap + PCI_EXP_LINK_CTL_STA, saved_ep_lctl & 0xffffu);
	}
	if (dbi_base != 0 && pcie_dbi_exp_cap != 0u &&
	    pcie_dbi_exp_cap + PCI_EXP_LINK_CTL_STA < 0x100u) {
		wr(dbi_base + pcie_dbi_exp_cap + PCI_EXP_LINK_CTL_STA, saved_rc_lctl & 0xffffu);
	}
	/* Disable L1PM Substates AFTER clearing LNKCTL ASPM L1 (PCIe Base Spec 5.5.4). */
	if (__atomic_load_n(&pcie_aspm_l1ss_saved, __ATOMIC_ACQUIRE)) {
		if (link_is_l0 && cfg_base != 0 && pcie_ep_l1ss_cap >= PCI_EXT_CAP_START &&
		    pcie_ep_l1ss_cap + PCI_L1SS_CTL1 <= 0xffcu &&
		    __atomic_load_n(&atu0_enabled, __ATOMIC_ACQUIRE)) {
			wr(cfg_base + pcie_ep_l1ss_cap + PCI_L1SS_CTL1, saved_ep_l1ss_ctl1);
		}
		if (dbi_base != 0 && pcie_dbi_l1ss_cap >= PCI_EXT_CAP_START &&
		    pcie_dbi_l1ss_cap + PCI_L1SS_CTL1 <= 0xffcu) {
			wr(dbi_base + pcie_dbi_l1ss_cap + PCI_L1SS_CTL1, saved_rc_l1ss_ctl1);
		}
	}
}

static inline bool
pcie_aspm_lock_acquire(bool bounded)
{
	if (!bounded) {
		while (__atomic_exchange_n(&pcie_aspm_mmio_lock, 1u, __ATOMIC_ACQUIRE) != 0u) {
			__builtin_arm_yield();
		}
		return true;
	}
	for (unsigned i = 0; i < 5000u; i++) {
		if (__atomic_exchange_n(&pcie_aspm_mmio_lock, 1u, __ATOMIC_ACQUIRE) == 0u) {
			return true;
		}
		spin_us(10);
	}
	return false;
}

static inline bool
pcie_aspm_lock_acquire_runtime(void)
{
	while (__atomic_exchange_n(&pcie_aspm_mmio_lock, 1u, __ATOMIC_ACQUIRE) != 0u) {
		if (__atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE) ||
		    __atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) ||
		    __atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE)) {
			return false;
		}
		__builtin_arm_yield();
	}
	return true;
}

static inline void
pcie_aspm_lock_release(void)
{
	__atomic_store_n(&pcie_aspm_mmio_lock, 0u, __ATOMIC_RELEASE);
}

/*
 * Opt-in link-layer ASPM L1 / L1SS (boot-arg pcie_aspm=1 or 2, default 0):
 * Enabled strictly AFTER link-up and AMSS mission mode bring-up, only when both RC0 and EP
 * advertise ASPM L1 in LINK_CAP (bit 11). Synchronized with pcie_aspm_disable_nolock() via
 * the lock-free/sleep-free atomic spinlock pcie_aspm_mmio_lock plus the atomic state machine
 * (OFF -> ENABLING -> ON -> QUIESCED) so teardown never races DBI/EP/PARF writes or pulls
 * clocks out from under ASPM programming.
 */
static void
pcie_aspm_enable(void)
{
	uint32_t rc_lcap = 0, ep_lcap = 0, rc_lctl = 0, ep_lctl = 0;
	uint32_t rc_now = 0, ep_now = 0, pm_now = 0;
	uint32_t want_mode = __atomic_load_n(&pcie_aspm_requested, __ATOMIC_ACQUIRE);
	uint32_t active_mode = 1u;
	uint32_t l1ss_common = 0u;
	enum { ASPM_LOG_NONE = 0, ASPM_LOG_NOT_L0, ASPM_LOG_NO_CAP, ASPM_LOG_ENABLED } log_kind = ASPM_LOG_NONE;
	bool link_is_l0;

	if (want_mode == 0u) {
		want_mode = 1u;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE) ||
	    !__atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) != PCIE_ASPM_OFF ||
	    parf_base == 0 || dbi_base == 0 || cfg_base == 0 ||
	    pcie_dbi_exp_cap == 0u || pcie_ep_exp_cap == 0u ||
	    pcie_dbi_exp_cap + PCI_EXP_LINK_CTL_STA >= 0x100u ||
	    pcie_ep_exp_cap + PCI_EXP_LINK_CTL_STA >= 0x100u) {
		return;
	}

	pcie_aspm_lock_acquire(false);
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE) ||
	    !__atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) != PCIE_ASPM_OFF) {
		pcie_aspm_lock_release();
		return;
	}
	__atomic_store_n(&pcie_aspm_state, PCIE_ASPM_ENABLING, __ATOMIC_RELEASE);

	link_is_l0 = ((rd(dbi_base + DBI_PORT_DEBUG1) & DBI_PORT_DEBUG1_LINK_UP) != 0u) &&
	    ((rd(dbi_base + DBI_PORT_DEBUG0) & DBI_LTSSM_MASK) == DBI_LTSSM_L0);
	if (!link_is_l0) {
		__atomic_store_n(&pcie_aspm_state, PCIE_ASPM_OFF, __ATOMIC_RELEASE);
		pcie_aspm_lock_release();
		log_kind = ASPM_LOG_NOT_L0;
		goto out_log;
	}
	rc_lcap = rd(dbi_base + pcie_dbi_exp_cap + PCI_EXP_LINK_CAP);
	ep_lcap = rd(cfg_base + pcie_ep_exp_cap + PCI_EXP_LINK_CAP);
	if ((rc_lcap & PCI_EXP_LINK_CAP_ASPM_L1) == 0u || (ep_lcap & PCI_EXP_LINK_CAP_ASPM_L1) == 0u) {
		__atomic_store_n(&pcie_aspm_state, PCIE_ASPM_OFF, __ATOMIC_RELEASE);
		pcie_aspm_lock_release();
		log_kind = ASPM_LOG_NO_CAP;
		goto out_log;
	}
	rc_lctl = rd(dbi_base + pcie_dbi_exp_cap + PCI_EXP_LINK_CTL_STA) & 0xffffu;
	ep_lctl = rd(cfg_base + pcie_ep_exp_cap + PCI_EXP_LINK_CTL_STA) & 0xffffu;
	saved_rc_lctl = rc_lctl;
	saved_ep_lctl = ep_lctl;
	__atomic_store_n(&pcie_aspm_lctl_saved, true, __ATOMIC_RELEASE);

	/* Opt-in pcie_aspm=2: configure L1PM Substates BEFORE enabling LNKCTL ASPM L1 (PCIe Base Spec 5.5.4). */
	if (want_mode >= 2u) {
		uint32_t rc_ext = pcie_find_ext_cap(dbi_base, PCI_EXT_CAP_ID_L1SS);
		uint32_t ep_ext = pcie_find_ext_cap(cfg_base, PCI_EXT_CAP_ID_L1SS);

		if (rc_ext != 0u && ep_ext != 0u) {
			uint32_t rc_l1ss_cap = rd(dbi_base + rc_ext + PCI_L1SS_CAP);
			uint32_t ep_l1ss_cap = rd(cfg_base + ep_ext + PCI_L1SS_CAP);
			uint32_t common = rc_l1ss_cap & ep_l1ss_cap & PCI_L1SS_ASPM_MASK;

			if ((rc_l1ss_cap & PCI_L1SS_CAP_L1_PM_SS) != 0u &&
			    (ep_l1ss_cap & PCI_L1SS_CAP_L1_PM_SS) != 0u &&
			    common != 0u) {
				pcie_dbi_l1ss_cap = rc_ext;
				pcie_ep_l1ss_cap = ep_ext;
				saved_rc_l1ss_ctl1 = rd(dbi_base + rc_ext + PCI_L1SS_CTL1);
				saved_ep_l1ss_ctl1 = rd(cfg_base + ep_ext + PCI_L1SS_CTL1);
				__atomic_store_n(&pcie_aspm_l1ss_saved, true, __ATOMIC_RELEASE);
				wr(dbi_base + rc_ext + PCI_L1SS_CTL1, (saved_rc_l1ss_ctl1 & ~PCI_L1SS_ASPM_MASK) | common);
				wr(cfg_base + ep_ext + PCI_L1SS_CTL1, (saved_ep_l1ss_ctl1 & ~PCI_L1SS_ASPM_MASK) | common);
				l1ss_common = common;
				active_mode = 2u;
			}
		}
	}

	/* PCIe Base Spec 5.4.1.3: enable L1-only (0x2) on upstream (RC0) then downstream (EP), then allow PARF L1. */
	{
		bool both_clkpm = (active_mode >= 2u) &&
		    ((rc_lcap & PCI_EXP_LINK_CAP_CLKPM) != 0u) &&
		    ((ep_lcap & PCI_EXP_LINK_CAP_CLKPM) != 0u);
		uint32_t rc_new = (rc_lctl & ~PCI_EXP_LNKCTL_ASPM_MASK) | PCI_EXP_LNKCTL_ASPM_L1;
		uint32_t ep_new = (ep_lctl & ~PCI_EXP_LNKCTL_ASPM_MASK) | PCI_EXP_LNKCTL_ASPM_L1;

		if (both_clkpm) {
			rc_new |= PCI_EXP_LNKCTL_CLKREQ_EN;
			ep_new |= PCI_EXP_LNKCTL_CLKREQ_EN;
		}
		wr(dbi_base + pcie_dbi_exp_cap + PCI_EXP_LINK_CTL_STA, rc_new);
		wr(cfg_base + pcie_ep_exp_cap + PCI_EXP_LINK_CTL_STA, ep_new);
	}
	wr(parf_base + PARF_PM_CTRL, rd(parf_base + PARF_PM_CTRL) & ~PARF_PM_CTRL_REQ_NOT_ENTR_L1);
	rc_now = rd(dbi_base + pcie_dbi_exp_cap + PCI_EXP_LINK_CTL_STA) & 0xffffu;
	ep_now = rd(cfg_base + pcie_ep_exp_cap + PCI_EXP_LINK_CTL_STA) & 0xffffu;
	pm_now = rd(parf_base + PARF_PM_CTRL);

	/*
	 * If teardown arrived while we were writing DBI/EP/PARF, immediately roll back to L0
	 * before releasing pcie_aspm_mmio_lock so clocks are never cut while L1 is armed.
	 */
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE)) {
		if (__atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE)) {
			pcie_aspm_restore_l0_nolock();
		}
		__atomic_store_n(&pcie_aspm_active_mode, 0u, __ATOMIC_RELEASE);
		__atomic_store_n(&pcie_aspm_state, PCIE_ASPM_QUIESCED, __ATOMIC_RELEASE);
		pcie_aspm_lock_release();
		return;
	}
	__atomic_store_n(&pcie_aspm_active_mode, active_mode, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_aspm_state, PCIE_ASPM_ON, __ATOMIC_RELEASE);
	pcie_aspm_lock_release();
	log_kind = ASPM_LOG_ENABLED;

out_log:
	if (log_kind == ASPM_LOG_NOT_L0) {
		say("pcie: pcie_aspm=%u skipped (link not in L0)\n", want_mode);
	} else if (log_kind == ASPM_LOG_NO_CAP) {
		say("pcie: pcie_aspm=%u skipped (L1 unsupported: rc_lcap=%#x ep_lcap=%#x)\n", want_mode, rc_lcap, ep_lcap);
	} else if (log_kind == ASPM_LOG_ENABLED) {
		say("pcie: ASPM L1%s enabled (mode=%u l1ss=%#x rc_lctl=%#x->%#x ep_lctl=%#x->%#x pm_ctrl=%#x)\n",
		    active_mode >= 2u ? "+L1SS" : "", active_mode, l1ss_common, rc_lctl, rc_now, ep_lctl, ep_now, pm_now);
	}
}

uint32_t
pcie0_aspm_mode(void)
{
	if (__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) != PCIE_ASPM_ON) {
		return 0u;
	}
	return __atomic_load_n(&pcie_aspm_active_mode, __ATOMIC_ACQUIRE);
}

/*
 * Assert PARF_PM_CTRL_REQ_NOT_ENTR_L1 (BIT(5) at PARF_PM_CTRL 0x0020) and poll DBI_PORT_DEBUG0
 * up to 5 ms until the link returns to L0 (0x11). Synchronized with pcie_aspm_disable_nolock()
 * via pcie_aspm_mmio_lock so runtime L1 exit never touches unclocked PARF/DBI during teardown.
 */
bool
pcie0_request_exit_l1(void)
{
	bool is_l0 = false;

	if (__atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) != PCIE_ASPM_ON) {
		return false;
	}
	if (!pcie_aspm_lock_acquire_runtime()) {
		return false;
	}
	if (__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_ON &&
	    !__atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) &&
	    parf_base != 0 && dbi_base != 0) {
		wr(parf_base + PARF_PM_CTRL, rd(parf_base + PARF_PM_CTRL) | PARF_PM_CTRL_REQ_NOT_ENTR_L1);
		for (unsigned i = 0; i < 500u; i++) {
			if (__atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE) ||
			    __atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) ||
			    __atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE)) {
				break;
			}
			if ((rd(dbi_base + DBI_PORT_DEBUG0) & DBI_LTSSM_MASK) == DBI_LTSSM_L0) {
				is_l0 = true;
				break;
			}
			spin_us(10);
		}
	}
	pcie_aspm_lock_release();
	return is_l0;
}

/* Clear PARF_PM_CTRL_REQ_NOT_ENTR_L1 (BIT(5) at PARF_PM_CTRL 0x0020) so the link may enter L1/L1SS when idle. */
void
pcie0_allow_l1(void)
{
	if (__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) != PCIE_ASPM_ON ||
	    __atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE)) {
		return;
	}
	if (!pcie_aspm_lock_acquire_runtime()) {
		return;
	}
	if (__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_ON &&
	    !__atomic_load_n(&pcie_aspm_quiesce_req, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&pcie_quiescing, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) &&
	    parf_base != 0) {
		wr(parf_base + PARF_PM_CTRL, rd(parf_base + PARF_PM_CTRL) & ~PARF_PM_CTRL_REQ_NOT_ENTR_L1);
	}
	pcie_aspm_lock_release();
}

/* Lock-free, sleep-free L1 teardown: synchronize with pcie_aspm_enable(), force L0, restore saved LNKCTL. */
static void
pcie_aspm_disable_nolock(bool leaving)
{
	uint32_t state;
	bool locked;

	/* Publish ASPM quiesce request FIRST so pcie_aspm_enable() cannot enter or commit ON. */
	__atomic_store_n(&pcie_aspm_quiesce_req, true, __ATOMIC_SEQ_CST);
	__atomic_store_n(&pcie_aspm_active_mode, 0u, __ATOMIC_RELEASE);

	/*
	 * Acquire pcie_aspm_mmio_lock so any concurrent pcie_aspm_enable() finishes its DBI/EP/PARF
	 * writes BEFORE teardown touches hardware or drops clocks. Use a bounded 50 ms spin when
	 * leaving (panic / loader_return) in case another CPU was halted inside the critical section.
	 */
	locked = pcie_aspm_lock_acquire(leaving);

	state = __atomic_exchange_n(&pcie_aspm_state, PCIE_ASPM_QUIESCED, __ATOMIC_ACQ_REL);
	if (state != PCIE_ASPM_OFF && state != PCIE_ASPM_QUIESCED &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE)) {
		pcie_aspm_restore_l0_nolock();
	}
	if (locked) {
		pcie_aspm_lock_release();
	}
}

/* ---- Step 12: clean reverse-order teardown & lock-free/sleep-free quiesce ------------------------- */

static void
pcie_teardown(bool leaving)
{
	const struct hakios_board *b = hakios_board();
	bool mhi_on, wlfw_on, wifi_on;

	if (leaving) {
		__atomic_store_n(&pcie_quiescing, true, __ATOMIC_RELEASE);
		if (!__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE) ||
		    __atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE)) {
			return;
		}
	} else {
		if (!__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE) ||
		    __atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE)) {
			return;
		}
		if (__atomic_exchange_n(&pcie_clean_teardown_claimed, true, __ATOMIC_ACQ_REL)) {
			return;
		}
		/* Drain any in-flight hakios_pcie_sn4_set_active() before teardown touches hardware. */
		lck_mtx_lock(&pcie_sn4_lock);
		lck_mtx_unlock(&pcie_sn4_lock);
	}
	say("pcie: quiesce start (%s, bt_coex=%u)\n", leaving ? "loader_return" : "clean",
	    bt_coex_active ? 1u : 0u);

	/* 0a. Force PCIe0 out of ASPM L1 back to L0 and restore LNKCTL BEFORE touching MHI/EP/iATU. */
	pcie_aspm_disable_nolock(leaving);

	/* 0. Quiesce M3.3 Wi-Fi, M3.2 WLFW & MHI EP BEFORE disabling EP/iATU or asserting PERST#. */
	wifi_on = __atomic_load_n(&peach_wifi_active, __ATOMIC_ACQUIRE);
	mhi_on = __atomic_load_n(&peach_mhi_active, __ATOMIC_ACQUIRE);
	wlfw_on = __atomic_load_n(&peach_wlfw_active, __ATOMIC_ACQUIRE);
	if (!leaving) {
		if (wifi_on && !__atomic_exchange_n(&peach_wifi_stop_claimed, true, __ATOMIC_ACQ_REL)) {
			peach_wifi_stop();
			__atomic_store_n(&peach_wifi_active, false, __ATOMIC_RELEASE);
		}
		if (wlfw_on && __atomic_exchange_n(&peach_wlfw_active, false, __ATOMIC_ACQ_REL)) {
			peach_wlfw_stop();
		}
		if (mhi_on && !__atomic_exchange_n(&peach_mhi_stopped, true, __ATOMIC_ACQ_REL)) {
			peach_mhi_stop();
		}
	} else if (__atomic_exchange_n(&peach_wifi_active, false, __ATOMIC_ACQ_REL)) {
		if (__atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE)) {
			peach_wifi_quiesce_nolock();
		}
	}
	if (mhi_on && !__atomic_exchange_n(&peach_mhi_ep_quiesced, true, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE)) {
		peach_mhi_quiesce_ep_nolock();
	}

	/* 1. Clear endpoint COMMAND (MEM | BM off) and disable iATU regions 1 & 0. */
	if (__atomic_exchange_n(&ep_cmd_enabled, false, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) &&
	    dbi_base != 0 && cfg_base != 0) {
		bool link_is_l0 = ((rd(dbi_base + DBI_PORT_DEBUG1) & DBI_PORT_DEBUG1_LINK_UP) != 0u) &&
		    ((rd(dbi_base + DBI_PORT_DEBUG0) & DBI_LTSSM_MASK) == DBI_LTSSM_L0);

		if (link_is_l0) {
			wr(cfg_base + DBI_COMMAND,
			    rd(cfg_base + DBI_COMMAND) & ~(PCI_CMD_MEM_EN | PCI_CMD_BUS_MASTER));
		}
	}
	if (__atomic_exchange_n(&atu1_enabled, false, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) && atu_base != 0) {
		wr(atu_base + ATU_STRIDE + ATU_CTRL2, 0u);
	}
	if (__atomic_exchange_n(&atu0_enabled, false, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) && atu_base != 0) {
		wr(atu_base + ATU_CTRL2, 0u);
	}

	/* 2. Clear PARF_LTSSM BIT(8) (LTSSM_EN = 0). */
	if (__atomic_exchange_n(&ltssm_enabled, false, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) && parf_base != 0) {
		wr(parf_base + PARF_LTSSM, rd(parf_base + PARF_LTSSM) & ~PARF_LTSSM_EN);
	}

	/* 3. Assert PERST# LOW (1000 us settle). */
	if (__atomic_exchange_n(&perst_asserted, false, __ATOMIC_ACQ_REL) &&
	    tlmm_base != 0 && b != NULL && pcie_pin_safe(b->pcie.perst)) {
		gpio_output(b->pcie.perst, false, PULL_DOWN, 2);
		spin_us(1000);
	}

	/* 3b. Tear down apps_smmu SMR/CB AFTER PERST# LOW + 1000 us settle, BEFORE PHY/GCC/rails. */
	if (mhi_on && !__atomic_exchange_n(&peach_mhi_smmu_quiesced, true, __ATOMIC_ACQ_REL)) {
		peach_mhi_quiesce_smmu_nolock();
	}

	/* 4. Park pipe mux back to TCXO BEFORE powering down PARF/PHY so the PIPE clock mux never glitches. */
	if (__atomic_exchange_n(&pipe_mux_on_phy, false, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) && gcc_base != 0) {
		wr(gcc_base + GCC_PIPE_MUX, (rd(gcc_base + GCC_PIPE_MUX) & ~3u) | GCC_PIPE_MUX_TCXO);
	}

	/* 5. Restore PARF_PM_CTRL, set PARF_PHY_CTRL BIT(0) (test power-down) and clear PHY PCS_POWER_DOWN_CONTROL. */
	if (__atomic_exchange_n(&parf_pm_ctrl_saved, false, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) && parf_base != 0) {
		wr(parf_base + PARF_PM_CTRL, saved_parf_pm_ctrl);
	}
	if (__atomic_exchange_n(&parf_configured, false, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) && parf_base != 0) {
		wr(parf_base + PARF_PHY_CTRL, rd(parf_base + PARF_PHY_CTRL) | PARF_PHY_CTRL_TEST_PWR_DOWN);
	}
	if (__atomic_exchange_n(&phy_powered, false, __ATOMIC_ACQ_REL) &&
	    __atomic_load_n(&gcc_clocks_voted, __ATOMIC_ACQUIRE) && phy_base != 0) {
		wr(phy_base + HAKIOS_PCIE_PHY_PCS_PWR_DOWN, 0x00u);
	}

	/* 6. Drop ONLY GCC clock votes we added (keep RSCC bits 20..21). */
	if (__atomic_exchange_n(&gcc_clocks_voted, false, __ATOMIC_ACQ_REL) && gcc_base != 0) {
		if (!leaving) {
			hakios_gcc_lock();
		}
		if (added_vote1 != 0u) {
			wr(gcc_base + GCC_VOTE1, rd(gcc_base + GCC_VOTE1) & ~added_vote1);
		}
		if (added_vote0 != 0u) {
			wr(gcc_base + GCC_VOTE0, rd(gcc_base + GCC_VOTE0) & ~added_vote0);
		}
		if (added_vote2_qmip != 0u) {
			/* Clear ONLY BIT(19) (qmip_pcie_ahb); NEVER clear RSCC BIT(20)|BIT(21). */
			wr(gcc_base + GCC_VOTE2, rd(gcc_base + GCC_VOTE2) & ~added_vote2_qmip);
		}
		if (added_vote3 != 0u) {
			wr(gcc_base + GCC_VOTE3, rd(gcc_base + GCC_VOTE3) & ~added_vote3);
		}
		if (!leaving) {
			hakios_gcc_unlock();
		}
		spin_us(10);
		added_vote0 = added_vote1 = added_vote2_qmip = added_vote3 = 0u;
	}

	/* 7. Collapse GCC_PCIE_0_GDSC and GCC_PCIE_0_PHY_GDSC and poll POWER_DOWN_COMPLETE (10 ms spin). */
	if (__atomic_exchange_n(&gdsc_uncollapsed, false, __ATOMIC_ACQ_REL) && gcc_base != 0) {
		if (!leaving) {
			hakios_gcc_lock();
		}
		wr(gcc_base + GCC_APCS_GDSC_COLLAPSE,
		    rd(gcc_base + GCC_APCS_GDSC_COLLAPSE) | GCC_COLLAPSE_PCIE_0 | GCC_COLLAPSE_PCIE_0_PHY);
		if (!leaving) {
			hakios_gcc_unlock();
		}
		for (unsigned i = 0; i < 1000u; i++) {
			uint32_t c0 = rd(gcc_base + GCC_PCIE_0_CFG_GDSCR);
			uint32_t g0 = rd(gcc_base + GCC_PCIE_0_GDSC);
			uint32_t c1 = rd(gcc_base + GCC_PCIE_0_PHY_CFG_GDSCR);
			uint32_t g1 = rd(gcc_base + GCC_PCIE_0_PHY_GDSC);
			bool off0 = (c0 & GCC_CFG_GDSCR_PWR_DN_COMPLETE) ||
			    (!(c0 & GCC_CFG_GDSCR_PWR_UP_COMPLETE) && !(g0 & GCC_GDSCR_PWR_ON));
			bool off1 = (c1 & GCC_CFG_GDSCR_PWR_DN_COMPLETE) ||
			    (!(c1 & GCC_CFG_GDSCR_PWR_UP_COMPLETE) && !(g1 & GCC_GDSCR_PWR_ON));

			if (off0 && off1) {
				break;
			}
			spin_us(10);
		}
	}

	/* 8. Clear TCSR_PCIE_0_CLKREF_EN (bit 0 at +0x044 only) if we turned it on. */
	if (__atomic_exchange_n(&tcsr_enabled, false, __ATOMIC_ACQ_REL) && tcsr_base != 0) {
		if (!tcsr_was_on) {
			wr(tcsr_base + tcsr_off, rd(tcsr_base + tcsr_off) & ~1u);
		}
	}

	/* 9. Drop SN4 BCM vote to 0 (NEVER zero MC0 or SH0). */
	if (!leaving) {
		lck_mtx_lock(&pcie_sn4_lock);
	}
	if (__atomic_exchange_n(&sn4_voted, false, __ATOMIC_ACQ_REL) && rsc_base != 0) {
		__atomic_store_n(&sn4_is_active, false, __ATOMIC_RELEASE);
		(void)pcie_sn4_vote(0, leaving);
	}
	if (!leaving) {
		lck_mtx_unlock(&pcie_sn4_lock);
	}

	/* 10. Drive WLAN_EN LOW (PD, 2 mA) and restore CLKREQ#/WAKE# saved CFG (PERST# stays LOW). */
	if (tlmm_base != 0 && b != NULL) {
		if (__atomic_exchange_n(&wlan_en_touched, false, __ATOMIC_ACQ_REL) &&
		    pcie_pin_safe(b->pcie.wlan_en)) {
			gpio_output(b->pcie.wlan_en, false, PULL_DOWN, 2);
		}
		if (__atomic_exchange_n(&pins_changed, false, __ATOMIC_ACQ_REL)) {
			if (pcie_pin_safe(b->pcie.clkreq)) {
				wr(GPIO_CFG(b->pcie.clkreq), saved_clkreq_cfg);
			}
			if (pcie_pin_safe(b->pcie.wake)) {
				wr(GPIO_CFG(b->pcie.wake), saved_wake_cfg);
			}
		}
	}

	/*
	 * 11. Drop exclusive RPMh rail votes in reverse order.
	 * NEVER vote off shared/always-on rails: S7F_E0, S8F_E0, L3I_E0, L1D_E0, L3D_E0!
	 * When bt != 0, ALSO keep shared WCN rails ON: L2G_E0, L3G_E0, S1J_E1, S2J_E1, C1A_E0!
	 */
	if (rsc_base != 0) {
		if (wcal_addr != 0u && __atomic_exchange_n(&wcal_voted, false, __ATOMIC_ACQ_REL)) {
			uint32_t a = wcal_addr + VRM_REG_ENABLE, v = 0u;
			(void)pcie_rpmh_send(&a, &v, 1, leaving);
		}
		for (int i = (int)PCIE_RAIL_COUNT - 1; i >= 0; i--) {
			const struct pcie_rail_desc *r = &pcie_rail_table[i];

			if (rail_addr[i] == 0u) {
				continue;
			}
			if (r->flags & RAIL_KEEP_FOREVER) {
				continue;
			}
			if (bt_coex_active && (r->flags & RAIL_SHARED_BT)) {
				continue;
			}
			if (!__atomic_exchange_n(&rail_voted[i], false, __ATOMIC_ACQ_REL)) {
				continue;
			}
			uint32_t a = rail_addr[i] + VRM_REG_ENABLE, v = 0u;
			(void)pcie_rpmh_send(&a, &v, 1, leaving);
		}
	}

	/* 12. Free MHI/WLFW DMA buffers + SMMU page tables after PERST# and SMMU teardown. */
	if (!leaving && mhi_on) {
		peach_mhi_free_dma();
	}
	__atomic_store_n(&peach_wifi_active, false, __ATOMIC_RELEASE);
	__atomic_store_n(&peach_mhi_active, false, __ATOMIC_RELEASE);
	__atomic_store_n(&peach_wlfw_active, false, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_teardown_done, true, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_hw_active, false, __ATOMIC_RELEASE);

	say("pcie: quiesce complete\n");
}

void
hakios_pcie_stop(void)
{
	lck_mtx_lock(&pcie_sn4_lock);
	__atomic_store_n(&pcie_quiesce_req, true, __ATOMIC_RELEASE);
	lck_mtx_unlock(&pcie_sn4_lock);
	if (!__atomic_load_n(&pcie_thread_started, __ATOMIC_ACQUIRE)) {
		return;
	}
	/* Bounded wait for pcie_thread if it is finishing clean teardown or bring-up. */
	for (unsigned waited = 0; waited < 4000u && !__atomic_load_n(&pcie_done, __ATOMIC_ACQUIRE); waited += 10u) {
		sleep_ms(10);
	}
	/* If pcie_thread already finished (e.g. keep_up=1) and Wi-Fi is active, stop it cleanly while threads can sleep. */
	if (__atomic_load_n(&pcie_done, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&peach_wifi_active, __ATOMIC_ACQUIRE) &&
	    !__atomic_exchange_n(&peach_wifi_stop_claimed, true, __ATOMIC_ACQ_REL)) {
		say("pcie: stop requested; stopping Wi-Fi cleanly\n");
		peach_wifi_stop();
		__atomic_store_n(&peach_wifi_active, false, __ATOMIC_RELEASE);
	}
}

void
hakios_pcie_quiesce(void)
{
	__atomic_store_n(&pcie_quiesce_req, true, __ATOMIC_RELEASE);
	if (__atomic_exchange_n(&peach_station_started, false, __ATOMIC_ACQ_REL)) {
		hakios_apple80211_summary();
	}
	if (!__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE)) {
		if (pcie_kept_count > 0 && !pcie_kept_replayed) {
			__atomic_store_n(&pcie_quiescing, true, __ATOMIC_RELEASE);
			pcie_kept_replay();
		}
		return;
	}
	pcie_teardown(true);
	pcie_kept_replay();
}

/* ---- Steps 1..11: staged bring-up ----------------------------------------------------------------- */

static int
pcie_bringup(unsigned mode, unsigned target_gen, unsigned physeq, unsigned do_rails, unsigned ant_rail,
    unsigned do_wcal, unsigned stop_after, unsigned keep_up, unsigned qdss,
    unsigned rddm_mode, unsigned rddm_segs, unsigned aspm)
{
	const struct hakios_board *b = hakios_board();
	uint64_t perst_low_us = 0;
	uint32_t exp_cap = 0, neg_gen = target_gen, neg_lanes = 2u;
	uint32_t ep_id = 0, ep_class, ep_subsys, ep_cap = 0, ep_msi_cap = 0;
	uint32_t bar0_saved, bar0_mask, bar2_saved, bar2_mask;
	uint64_t bar0_size = 0, bar0_phys = 0, bar2_size = 0, bar2_phys = 0;
	uint32_t mhireglen, mhiver, bhioff, bhieoff, mhictrl, mhistatus;
	uint32_t bhi_min = 0, bhi_maj = 0, bhi_ee = 0, bhi_sts = 0, bhi_err = 0;
	unsigned polls = 0;

	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 1; aborting bring-up\n");
		return -30;
	}

	/* Step 1: WCN7861 PMU & PCIe PHY rails */
	say("pcie: step 1: WCN7861 PMU & PHY rails (rails=%u ant=%u wcal=%u)\n", do_rails, ant_rail, do_wcal);
	if (!pcie_pin_safe(b->pcie.wlan_en) || !pcie_pin_safe(b->pcie.perst) ||
	    !pcie_pin_safe(b->pcie.clkreq) || !pcie_pin_safe(b->pcie.wake)) {
		say("pcie: unsafe TLMM pin number in board table; aborting\n");
		return -1;
	}
	__atomic_store_n(&pcie_teardown_done, false, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_clean_teardown_claimed, false, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_aspm_lctl_saved, false, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_aspm_l1ss_saved, false, __ATOMIC_RELEASE);
	pcie_dbi_l1ss_cap = 0u;
	pcie_ep_l1ss_cap = 0u;
	__atomic_store_n(&pcie_aspm_quiesce_req, false, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_aspm_active_mode, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_aspm_state, PCIE_ASPM_OFF, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_aspm_mmio_lock, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_hw_active, true, __ATOMIC_RELEASE);
	saved_clkreq_cfg = rd(GPIO_CFG(b->pcie.clkreq));
	saved_wake_cfg = rd(GPIO_CFG(b->pcie.wake));

	gpio_output(b->pcie.perst, false, PULL_DOWN, 2);
	perst_low_us = now_us();
	__atomic_store_n(&perst_asserted, true, __ATOMIC_RELEASE);

	if (do_rails != 0u) {
		gpio_output(b->pcie.wlan_en, false, PULL_DOWN, 2);
		__atomic_store_n(&wlan_en_touched, true, __ATOMIC_RELEASE);
		sleep_ms(150);
		if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
			say("pcie: quiesce requested during step 1; aborting bring-up\n");
			return -30;
		}

		gpio_configure(b->pcie.clkreq, 1, PULL_UP, 2, false);
		gpio_configure(b->pcie.wake, 0, PULL_UP, 2, false);
		__atomic_store_n(&pins_changed, true, __ATOMIC_RELEASE);

		for (unsigned i = 0; i < PCIE_RAIL_COUNT; i++) {
			const struct pcie_rail_desc *r = &pcie_rail_table[i];

			if (r->kind == RAIL_KIND_RO) {
				continue;
			}
			if ((r->flags & RAIL_OPT_ANT) && ant_rail == 0u) {
				say("pcie: skipping optional rail %s (pcie_ant_rail=0)\n", r->name);
				continue;
			}
			if (rail_addr[i] == 0u) {
				say("pcie: rail %s has no cmd-db address\n", r->name);
				return -2;
			}
			/* Remember vote before sending so teardown withdraws even an unacknowledged vote. */
			__atomic_store_n(&rail_voted[i], true, __ATOMIC_RELEASE);
			if (r->kind == RAIL_KIND_LDO) {
				uint32_t addr[3] = {
					rail_addr[i] + VRM_REG_VOLTAGE,
					rail_addr[i] + VRM_REG_MODE,
					rail_addr[i] + VRM_REG_ENABLE,
				};
				uint32_t val[3] = { r->mv, VRM_MODE_NPM, 1u };

				if (!pcie_rpmh_send(addr, val, 3, false)) {
					return -3;
				}
			} else if (r->kind == RAIL_KIND_SMPS) {
				/* SMPS rails: strictly 2 words (voltage + enable); NEVER write VRM_MODE! */
				uint32_t addr[2] = {
					rail_addr[i] + VRM_REG_VOLTAGE,
					rail_addr[i] + VRM_REG_ENABLE,
				};
				uint32_t val[2] = { r->mv, 1u };

				if (!pcie_rpmh_send(addr, val, 2, false)) {
					return -3;
				}
			} else if (r->kind == RAIL_KIND_CLK) {
				uint32_t addr[1] = { rail_addr[i] + VRM_REG_ENABLE };
				uint32_t val[1] = { 1u };

				if (!pcie_rpmh_send(addr, val, 1, false)) {
					return -3;
				}
			}
		}
		if (do_wcal != 0u && wcal_addr != 0u) {
			uint32_t addr[1] = { wcal_addr + VRM_REG_ENABLE };
			uint32_t val[1] = { 1u };

			__atomic_store_n(&wcal_voted, true, __ATOMIC_RELEASE);
			if (!pcie_rpmh_send(addr, val, 1, false)) {
				return -3;
			}
		}

		gpio_output(b->pcie.wlan_en, true, PULL_UP, 16);
		sleep_ms(50);
		say("pcie: WLAN_EN high; SW_CTRL=%u WLAN_SW_CTRL=%u\n",
		    pcie_pin_safe(b->pcie.sw_ctrl) ? (gpio_get(b->pcie.sw_ctrl) ? 1u : 0u) : 0u,
		    pcie_pin_safe(b->pcie.wlan_sw_ctrl) ? (gpio_get(b->pcie.wlan_sw_ctrl) ? 1u : 0u) : 0u);
	} else {
		gpio_configure(b->pcie.clkreq, 1, PULL_UP, 2, false);
		gpio_configure(b->pcie.wake, 0, PULL_UP, 2, false);
		__atomic_store_n(&pins_changed, true, __ATOMIC_RELEASE);
	}
	if (stop_after == 1u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 2; aborting bring-up\n");
		return -30;
	}

	/* Step 2: PCIe NoC BCM vote (SN4) before GCC clocks */
	say("pcie: step 2: SN4 BCM floor vote (250000 kB/s)\n");
	{
		bool sn4_ok;

		lck_mtx_lock(&pcie_sn4_lock);
		sn4_active_kbps = pcie_lane_kbps(1u);
		__atomic_store_n(&sn4_voted, true, __ATOMIC_RELEASE);
		__atomic_store_n(&sn4_is_active, true, __ATOMIC_RELEASE);
		sn4_ok = pcie_sn4_vote(pcie_lane_kbps(1u), false);
		lck_mtx_unlock(&pcie_sn4_lock);
		if (!sn4_ok) {
			return -4;
		}
	}
	if (stop_after == 2u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 3; aborting bring-up\n");
		return -30;
	}

	/* Step 3: GCC GDSCs, RCGs, branch votes, and TCSR refclk */
	say("pcie: step 3: GCC GDSCs, RCGs, clocks, and TCSR refclk\n");
	hakios_gcc_lock();
	wr(gcc_base + GCC_APCS_GDSC_COLLAPSE,
	    rd(gcc_base + GCC_APCS_GDSC_COLLAPSE) & ~(GCC_COLLAPSE_PCIE_0 | GCC_COLLAPSE_PCIE_0_PHY));
	__atomic_store_n(&gdsc_uncollapsed, true, __ATOMIC_RELEASE);
	hakios_gcc_unlock();

	if (!pcie_wait_bits_set(gcc_base + GCC_PCIE_0_CFG_GDSCR, GCC_CFG_GDSCR_PWR_UP_COMPLETE, 200, 100, &polls) ||
	    !pcie_wait_bits_set(gcc_base + GCC_PCIE_0_PHY_CFG_GDSCR, GCC_CFG_GDSCR_PWR_UP_COMPLETE, 200, 100, NULL)) {
		say("pcie: GDSC power-up timeout: pcie0=%#x/%#x phy=%#x/%#x\n",
		    rd(gcc_base + GCC_PCIE_0_GDSC), rd(gcc_base + GCC_PCIE_0_CFG_GDSCR),
		    rd(gcc_base + GCC_PCIE_0_PHY_GDSC), rd(gcc_base + GCC_PCIE_0_PHY_CFG_GDSCR));
		return -5;
	}

	/* Park pipe mux on TCXO (2) until PHY is configured */
	wr(gcc_base + GCC_PIPE_MUX, (rd(gcc_base + GCC_PIPE_MUX) & ~3u) | GCC_PIPE_MUX_TCXO);

	/* Program SM8850 RCGs (aux @ 0x6b094, phy_aux @ 0x6b0ac, phy_rchng @ 0x6b078) */
	wr(gcc_base + GCC_RCG_AUX + GCC_RCG_CFG_OFF, GCC_RCG_CFG_TCXO);
	wr(gcc_base + GCC_RCG_AUX, rd(gcc_base + GCC_RCG_AUX) | GCC_RCG_CMD_UPDATE);
	wr(gcc_base + GCC_RCG_PHY_AUX + GCC_RCG_CFG_OFF, GCC_RCG_CFG_TCXO);
	wr(gcc_base + GCC_RCG_PHY_AUX, rd(gcc_base + GCC_RCG_PHY_AUX) | GCC_RCG_CMD_UPDATE);
	wr(gcc_base + GCC_RCG_PHY_RCHNG + GCC_RCG_CFG_OFF, GCC_RCG_CFG_100MHZ);
	wr(gcc_base + GCC_RCG_PHY_RCHNG, rd(gcc_base + GCC_RCG_PHY_RCHNG) | GCC_RCG_CMD_UPDATE);
	(void)pcie_wait_bits_clear(gcc_base + GCC_RCG_AUX, GCC_RCG_CMD_UPDATE, 20, 50, NULL);
	(void)pcie_wait_bits_clear(gcc_base + GCC_RCG_PHY_AUX, GCC_RCG_CMD_UPDATE, 20, 50, NULL);
	(void)pcie_wait_bits_clear(gcc_base + GCC_RCG_PHY_RCHNG, GCC_RCG_CMD_UPDATE, 20, 50, NULL);

	/* Cast GCC branch votes (track only bits we newly add) */
	hakios_gcc_lock();
	{
		uint32_t v0 = rd(gcc_base + GCC_VOTE0);
		uint32_t v1 = rd(gcc_base + GCC_VOTE1);
		uint32_t v2 = rd(gcc_base + GCC_VOTE2);
		uint32_t v3 = rd(gcc_base + GCC_VOTE3);

		added_vote0 = GCC_VOTE0_PCIE_MASK & ~v0;
		added_vote1 = GCC_VOTE1_PCIE_MASK & ~v1;
		added_vote2_qmip = GCC_VOTE2_QMIP_BIT & ~v2;
		added_vote3 = GCC_VOTE3_PHY_AUX_BIT & ~v3;
		wr(gcc_base + GCC_VOTE1, v1 | GCC_VOTE1_PCIE_MASK);
		wr(gcc_base + GCC_VOTE0, v0 | GCC_VOTE0_PCIE_MASK);
		wr(gcc_base + GCC_VOTE2, v2 | GCC_VOTE2_PCIE_MASK);
		wr(gcc_base + GCC_VOTE3, v3 | GCC_VOTE3_PHY_AUX_BIT);
		__atomic_store_n(&gcc_clocks_voted, true, __ATOMIC_RELEASE);
	}
	hakios_gcc_unlock();

	/* Verify RCG updates finished after branch votes */
	if (!pcie_wait_bits_clear(gcc_base + GCC_RCG_AUX, GCC_RCG_CMD_UPDATE, 100, 50, NULL) ||
	    !pcie_wait_bits_clear(gcc_base + GCC_RCG_PHY_AUX, GCC_RCG_CMD_UPDATE, 100, 50, NULL) ||
	    !pcie_wait_bits_clear(gcc_base + GCC_RCG_PHY_RCHNG, GCC_RCG_CMD_UPDATE, 100, 50, NULL)) {
		say("pcie: RCG update timeout: aux=%#x phy_aux=%#x rchng=%#x\n",
		    rd(gcc_base + GCC_RCG_AUX), rd(gcc_base + GCC_RCG_PHY_AUX), rd(gcc_base + GCC_RCG_PHY_RCHNG));
		return -6;
	}

	/* Poll non-HWCG, non-HALT_SKIP CBCRs for CLK_OFF == 0 */
	static const struct { const char *name; uint32_t cbcr; } polled_cbcrs[] = {
		{ "aux",        GCC_CBCR_AUX },
		{ "slv_q2a",    GCC_CBCR_SLV_Q2A_AXI },
		{ "cnoc_sf",    GCC_CBCR_CNOC_SF_AXI },
		{ "phy_aux",    GCC_CBCR_PHY_AUX },
		{ "phy_rchng",  GCC_CBCR_PHY_RCHNG },
	};
	for (unsigned i = 0; i < sizeof(polled_cbcrs) / sizeof(polled_cbcrs[0]); i++) {
		if (!pcie_wait_bits_clear(gcc_base + polled_cbcrs[i].cbcr, GCC_CBCR_CLK_OFF, 100, 50, NULL)) {
			say("pcie: GCC CBCR %s (%#x) stays off: %#x\n",
			    polled_cbcrs[i].name, polled_cbcrs[i].cbcr, rd(gcc_base + polled_cbcrs[i].cbcr));
			return -7;
		}
	}

	/* Enable TCSR_PCIE_0_CLKREF_EN (touch ONLY +0x044) */
	tcsr_was_on = (rd(tcsr_base + tcsr_off) & 1u) != 0u;
	wr(tcsr_base + tcsr_off, rd(tcsr_base + tcsr_off) | 1u);
	__atomic_store_n(&tcsr_enabled, true, __ATOMIC_RELEASE);
	if ((rd(tcsr_base + tcsr_off) & 1u) == 0u) {
		say("pcie: TCSR clkref (%#x) did not set: %#x\n", b->pcie.tcsr_clkref, rd(tcsr_base + tcsr_off));
		return -8;
	}
	if (stop_after == 3u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 4; aborting bring-up\n");
		return -30;
	}

	/* Step 4: GCC block resets */
	say("pcie: step 4: GCC block resets (0x6b000, 0x6c01c)\n");
	static const uint32_t bcrs[2] = { GCC_PCIE_0_BCR, GCC_PCIE_0_PHY_BCR };
	for (unsigned i = 0; i < 2; i++) {
		wr(gcc_base + bcrs[i], rd(gcc_base + bcrs[i]) | 1u);
		pcie_wait_us(1000);
		wr(gcc_base + bcrs[i], rd(gcc_base + bcrs[i]) & ~1u);
		pcie_wait_us(1000);
		if ((rd(gcc_base + bcrs[i]) & 1u) != 0u) {
			say("pcie: GCC BCR %#x stayed asserted\n", bcrs[i]);
			return -9;
		}
	}
	if (stop_after == 4u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 5; aborting bring-up\n");
		return -30;
	}

	/* Step 5: PARF wrapper setup */
	say("pcie: step 5: PARF wrapper setup\n");
	wr(parf_base + PARF_DEVICE_TYPE, PARF_DEVICE_TYPE_RC);
	wr(parf_base + PARF_PHY_CTRL, rd(parf_base + PARF_PHY_CTRL) & ~PARF_PHY_CTRL_TEST_PWR_DOWN);
	wr(parf_base + PARF_DBI_BASE_ADDR, b->pcie.dbi);
	wr(parf_base + PARF_DBI_BASE_ADDR_HI, 0u);
	wr(parf_base + PARF_ATU_BASE_ADDR, b->pcie.atu);
	wr(parf_base + PARF_ATU_BASE_ADDR_HI, 0u);
	wr(parf_base + PARF_SLV_ADDR_SPACE_SIZE, 0u);
	wr(parf_base + PARF_SLV_ADDR_SPACE_SIZE_HI, 0x80000000u);
	wr(parf_base + PARF_SYS_CTRL, rd(parf_base + PARF_SYS_CTRL) & ~PARF_SYS_CTRL_MSTR_AXI_CLK_EN);
	wr(parf_base + PARF_MHI_CLK_RESET_CTRL, rd(parf_base + PARF_MHI_CLK_RESET_CTRL) | PARF_MHI_CLK_RESET_BYPASS);
	/* Prevent PCIe0 RC L1 entry during active MHI/CE/WMI traffic (msm_pcie_prevent_l1: BIT(5) = 1). */
	saved_parf_pm_ctrl = rd(parf_base + PARF_PM_CTRL);
	__atomic_store_n(&parf_pm_ctrl_saved, true, __ATOMIC_RELEASE);
	wr(parf_base + PARF_PM_CTRL, saved_parf_pm_ctrl | PARF_PM_CTRL_REQ_NOT_ENTR_L1);
	wr(parf_base + PARF_AXI_MSTR_WR_ADDR_HALT, rd(parf_base + PARF_AXI_MSTR_WR_ADDR_HALT) | PARF_AXI_MSTR_WR_HALT_EN);
	wr(parf_base + PARF_INT_ALL_CLEAR, ~0u);
	wr(parf_base + PARF_INT_ALL_MASK, 0u);
	__atomic_store_n(&parf_configured, true, __ATOMIC_RELEASE);

	if ((rd(parf_base + PARF_DEVICE_TYPE) & 0xfu) != PARF_DEVICE_TYPE_RC ||
	    (rd(parf_base + PARF_PHY_CTRL) & PARF_PHY_CTRL_TEST_PWR_DOWN) != 0u ||
	    rd(parf_base + PARF_DBI_BASE_ADDR) != b->pcie.dbi ||
	    rd(parf_base + PARF_ATU_BASE_ADDR) != b->pcie.atu) {
		say("pcie: PARF readback mismatch: type=%#x phy=%#x dbi=%#x atu=%#x\n",
		    rd(parf_base + PARF_DEVICE_TYPE), rd(parf_base + PARF_PHY_CTRL),
		    rd(parf_base + PARF_DBI_BASE_ADDR), rd(parf_base + PARF_ATU_BASE_ADDR));
		return -10;
	}
	if (stop_after == 5u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 6 (PHY); aborting bring-up\n");
		return -30;
	}

	/* Step 6: QMP Gen3x2 PHY v900 sequence + pipe-mux switch right between entry 188 and entries 189..190 */
	say("pcie: step 6: QMP Gen3x2 PHY v900 sequence (physeq=%u)\n", physeq);
	__atomic_store_n(&phy_powered, true, __ATOMIC_RELEASE);
	if (physeq != 0u) {
		for (unsigned i = 0; i < HAKIOS_PCIE_PHY_SM8850_COUNT - HAKIOS_PCIE_PHY_SM8850_TAIL; i++) {
			wr(phy_base + hakios_pcie_phy_sm8850[i].offset, hakios_pcie_phy_sm8850[i].value);
		}
	} else {
		wr(phy_base + HAKIOS_PCIE_PHY_PCS_PWR_DOWN, HAKIOS_PCIE_PHY_ENTRY0_VAL);
	}
	/* Switch GCC_PCIE_0_PIPE_CLK_SRC (0x6b090) from TCXO (2) to PHY (0) right before tail writes */
	__atomic_store_n(&pipe_mux_on_phy, true, __ATOMIC_RELEASE);
	wr(gcc_base + GCC_PIPE_MUX, (rd(gcc_base + GCC_PIPE_MUX) & ~3u) | GCC_PIPE_MUX_PHY);
	for (unsigned i = HAKIOS_PCIE_PHY_SM8850_COUNT - HAKIOS_PCIE_PHY_SM8850_TAIL;
	    i < HAKIOS_PCIE_PHY_SM8850_COUNT; i++) {
		wr(phy_base + hakios_pcie_phy_sm8850[i].offset, hakios_pcie_phy_sm8850[i].value);
	}
	pcie_wait_us(1000);
	if (!pcie_wait_bits_clear(phy_base + HAKIOS_PCIE_PHY_PCS_STATUS1, HAKIOS_PCIE_PHY_PCS_STATUS_BIT,
	    1000, 100, &polls)) {
		say("pcie: PHY PCS_STATUS1 timeout: status=%#x pipe_mux=%#x pipe_cbcr=%#x\n",
		    rd(phy_base + HAKIOS_PCIE_PHY_PCS_STATUS1),
		    rd(gcc_base + GCC_PIPE_MUX), rd(gcc_base + GCC_CBCR_PIPE));
		return -11;
	}
	say("pcie: PHY locked (polls=%u, PCS_STATUS1=%#x, pipe_mux=%#x, pipe_cbcr=%#x)\n",
	    polls, rd(phy_base + HAKIOS_PCIE_PHY_PCS_STATUS1),
	    rd(gcc_base + GCC_PIPE_MUX), rd(gcc_base + GCC_CBCR_PIPE));
	if (stop_after == 6u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 7; aborting bring-up\n");
		return -30;
	}

	/* Step 7: PARF BDF-to-SID table */
	{
		uint8_t hash = pcie_bdf_crc8(PCIE_ENDPOINT_RID);
		uint32_t entry = ((uint32_t)PCIE_ENDPOINT_RID << 16) |
		    ((uint32_t)(PCIE_SID_ENDPOINT - PCIE_SID_ROOT) << 8);

		say("pcie: step 7: PARF BDF-to-SID table (0x0100 -> 0x%02x -> SID 0x1401)\n", hash);
		for (unsigned i = 0; i < 256u; i++) {
			wr(parf_base + PARF_BDF_TO_SID_TABLE + 4u * i, 0u);
		}
		wr(parf_base + PARF_BDF_TO_SID_CFG,
		    rd(parf_base + PARF_BDF_TO_SID_CFG) & ~PARF_BDF_TO_SID_BYPASS);
		wr(parf_base + PARF_BDF_TO_SID_TABLE + 4u * hash, entry);
		if (rd(parf_base + PARF_BDF_TO_SID_TABLE + 4u * hash) != entry ||
		    (rd(parf_base + PARF_BDF_TO_SID_CFG) & PARF_BDF_TO_SID_BYPASS) != 0u) {
			say("pcie: BDF-to-SID readback failed: idx=%#x entry=%#x cfg=%#x\n",
			    hash, rd(parf_base + PARF_BDF_TO_SID_TABLE + 4u * hash),
			    rd(parf_base + PARF_BDF_TO_SID_CFG));
			return -12;
		}
	}
	if (stop_after == 7u) {
		return 1;
	}

	/* Step 8: DW Root Port DBI configuration (regions >= 0x40000000 MUST use ml_io_map_unmappable) */
	say("pcie: step 8: DW Root Port DBI configuration (target Gen%u)\n", target_gen);
	if (!dbi_base) {
		dbi_base = ml_io_map_unmappable(b->pcie.dbi, 0x1000u, VM_WIMG_IO);
	}
	if (!atu_base) {
		atu_base = ml_io_map_unmappable(b->pcie.atu, 0x1000u, VM_WIMG_IO);
	}
	if (!dbi_base || !atu_base) {
		say("pcie: failed to map DBI (%#x) or iATU (%#x)\n", b->pcie.dbi, b->pcie.atu);
		return -13;
	}
	say("pcie: Root Port VID:DID=%#x\n", rd(dbi_base + DBI_VENDOR_DEVICE_ID));
	wr(dbi_base + DBI_BUS_NUMBERS, 0x00010100u);
	wr(dbi_base + DBI_MEM_BASE_LIMIT, pcie_mem_base_limit(b->pcie.mem32, b->pcie.mem32_size));
	/* Close unused I/O and prefetchable windows */
	wr(dbi_base + DBI_IO_UPPER, 0x0000ffffu);
	wr(dbi_base + DBI_IO_BASE_LIMIT, 0x000000f0u);
	wr(dbi_base + DBI_IO_UPPER, 0u);
	wr(dbi_base + DBI_PREF_LIMIT_HI, 0u);
	wr(dbi_base + DBI_PREF_BASE_LIMIT, 0x0001fff1u);
	wr(dbi_base + DBI_PREF_BASE_HI, 0u);
	wr(dbi_base + DBI_COMMAND, rd(dbi_base + DBI_COMMAND) | PCI_CMD_MEM_EN | PCI_CMD_BUS_MASTER);

	/* Find PCIe capability (0x10) and set target link speed */
	{
		uint32_t cap = rd(dbi_base + DBI_CAP_PTR) & 0xfcu;

		for (unsigned guard = 0; cap >= 0x40u && cap < 0x100u && guard < 16u; guard++) {
			uint32_t w = rd(dbi_base + cap);
			if ((w & 0xffu) == 0x10u) {
				exp_cap = cap;
				break;
			}
			cap = (w >> 8) & 0xfcu;
		}
		pcie_dbi_exp_cap = exp_cap;
		if (exp_cap != 0u) {
			uint32_t lctl2 = rd(dbi_base + exp_cap + PCI_EXP_LINK_CTL2);
			wr(dbi_base + exp_cap + PCI_EXP_LINK_CTL2, (lctl2 & ~0xfu) | (target_gen & 0xfu));
			say("pcie: DBI exp_cap=%#x LINK_CAP=%#x LINK_CTL2=%#x\n",
			    exp_cap, rd(dbi_base + exp_cap + PCI_EXP_LINK_CAP),
			    rd(dbi_base + exp_cap + PCI_EXP_LINK_CTL2));
		}
	}
	if (rd(dbi_base + DBI_BUS_NUMBERS) != 0x00010100u) {
		say("pcie: DBI bus numbers readback failed: %#x\n", rd(dbi_base + DBI_BUS_NUMBERS));
		return -14;
	}
	if (stop_after == 8u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 9 (LTSSM); aborting bring-up\n");
		return -30;
	}

	/* Step 9: Release PERST# (>= 100 ms low) & LTSSM link training to L0 */
	say("pcie: step 9: release PERST# and train LTSSM to L0\n");
	{
		uint64_t elapsed_ms = (now_us() - perst_low_us) / 1000ull;

		if (elapsed_ms < 100ull) {
			sleep_ms((uint32_t)(100ull - elapsed_ms));
		}
		if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
			say("pcie: quiesce requested before PERST# release; aborting bring-up\n");
			return -30;
		}
		gpio_output(b->pcie.perst, true, PULL_DOWN, 2);
		pcie_wait_us(1000);
		wr(parf_base + PARF_LTSSM, rd(parf_base + PARF_LTSSM) | PARF_LTSSM_EN);
		__atomic_store_n(&ltssm_enabled, true, __ATOMIC_RELEASE);
		if ((rd(parf_base + PARF_LTSSM) & PARF_LTSSM_EN) == 0u) {
			say("pcie: PARF_LTSSM_EN did not stick: %#x\n", rd(parf_base + PARF_LTSSM));
			return -15;
		}
		bool trained = false;
		uint32_t dbg0 = 0, dbg1 = 0;
		unsigned ms;

		for (ms = 0; ms < 1000u; ms++) {
			dbg0 = rd(dbi_base + DBI_PORT_DEBUG0);
			dbg1 = rd(dbi_base + DBI_PORT_DEBUG1);
			if ((dbg1 & DBI_PORT_DEBUG1_LINK_UP) != 0u &&
			    (dbg0 & DBI_LTSSM_MASK) == DBI_LTSSM_L0) {
				trained = true;
				break;
			}
			if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
				break;
			}
			sleep_ms(1);
		}
		uint32_t link_sta = exp_cap != 0u ? (rd(dbi_base + exp_cap + PCI_EXP_LINK_CTL_STA) >> 16) : 0u;
		if ((link_sta & 0xfu) != 0u) {
			neg_gen = link_sta & 0xfu;
		}
		if (((link_sta >> 4) & 0x3fu) != 0u) {
			neg_lanes = (link_sta >> 4) & 0x3fu;
		}
		say("pcie: LTSSM %s in %u ms (DEBUG0=%#x DEBUG1=%#x LINK_STA=%#x Gen%u x%u PM_STTS=%#x)\n",
		    trained ? "L0 UP" : "TIMEOUT", ms, dbg0, dbg1, link_sta, neg_gen, neg_lanes,
		    rd(parf_base + PARF_PM_STTS));
		if (!trained) {
			return -16;
		}
	}
	/* Raise SN4 BCM bandwidth vote to negotiated link capacity */
	lck_mtx_lock(&pcie_sn4_lock);
	sn4_active_kbps = (uint64_t)neg_lanes * pcie_lane_kbps(neg_gen);
	if (pcie_sn4_can_scale_locked()) {
		__atomic_store_n(&sn4_is_active, true, __ATOMIC_RELEASE);
		(void)pcie_sn4_vote(sn4_active_kbps, false);
	}
	lck_mtx_unlock(&pcie_sn4_lock);
	if (stop_after == 9u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 10; aborting bring-up\n");
		return -30;
	}

	/* Step 10: Outbound iATU CFG0 & endpoint enumeration (17cb:110e) */
	say("pcie: step 10: iATU0 CFG0 and endpoint enumeration\n");
	wr(atu_base + ATU_BASE_LO, b->pcie.cfg);
	wr(atu_base + ATU_BASE_HI, 0u);
	wr(atu_base + ATU_LIMIT, b->pcie.cfg + 0xfffffu);
	wr(atu_base + ATU_UPPER_LIMIT, 0u);
	wr(atu_base + ATU_TARGET_LO, 0x01000000u);
	wr(atu_base + ATU_TARGET_HI, 0u);
	wr(atu_base + ATU_CTRL1, ATU_TYPE_CFG0);
	wr(atu_base + ATU_CTRL2, ATU_CTRL2_ENABLE);
	if (!pcie_wait_bits_set(atu_base + ATU_CTRL2, ATU_CTRL2_ENABLE, 10, 10, NULL)) {
		say("pcie: iATU0 enable timeout\n");
		return -17;
	}
	__atomic_store_n(&atu0_enabled, true, __ATOMIC_RELEASE);

	if (!cfg_base) {
		cfg_base = ml_io_map_unmappable(b->pcie.cfg, 0x100000u, VM_WIMG_IO);
	}
	if (!cfg_base) {
		say("pcie: failed to map CFG0 (%#x)\n", b->pcie.cfg);
		return -18;
	}
	for (unsigned i = 0; i < 100u; i++) {
		ep_id = rd(cfg_base + 0x00u);
		polls = i + 1u;
		if (!pcie_id_pending(ep_id)) {
			break;
		}
		if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
			break;
		}
		sleep_ms(10);
	}
	if (ep_id != PCIE_WCN7861_VID_DID) {
		say("pcie: endpoint enumeration failed: VID:DID=%#x after %u polls (expected %#x)\n",
		    ep_id, polls, PCIE_WCN7861_VID_DID);
		return -19;
	}
	ep_class = rd(cfg_base + 0x08u);
	ep_subsys = rd(cfg_base + 0x2cu);
	{
		uint32_t ecap = rd(cfg_base + 0x34u) & 0xfcu;

		for (unsigned guard = 0; ecap >= 0x40u && ecap < 0x100u && guard < 16u; guard++) {
			uint32_t w = rd(cfg_base + ecap);
			if ((w & 0xffu) == 0x10u) {
				ep_cap = ecap;
			} else if ((w & 0xffu) == 0x05u) {
				ep_msi_cap = ecap;
			}
			ecap = (w >> 8) & 0xfcu;
		}
	}
	say("pcie: endpoint 17cb:110e found (polls=%u class=%#x subsys=%#x exp_cap=%#x msi_cap=%#x)\n",
	    polls, ep_class, ep_subsys, ep_cap, ep_msi_cap);
	pcie_ep_exp_cap = ep_cap;
	if (ep_cap != 0u && ep_cap + PCI_EXP_LINK_CTL_STA < 0x100u && dbi_base != 0) {
		bool link_is_l0 = ((rd(dbi_base + DBI_PORT_DEBUG1) & DBI_PORT_DEBUG1_LINK_UP) != 0u) &&
		    ((rd(dbi_base + DBI_PORT_DEBUG0) & DBI_LTSSM_MASK) == DBI_LTSSM_L0);
		if (link_is_l0) {
			uint32_t ep_lctl = rd(cfg_base + ep_cap + PCI_EXP_LINK_CTL_STA);
			if ((ep_lctl & 0x3u) != 0u) {
				wr(cfg_base + ep_cap + PCI_EXP_LINK_CTL_STA, (ep_lctl & 0xffffu) & ~0x3u);
				say("pcie: cleared EP ASPM LNKCTL (%#x -> %#x)\n",
				    ep_lctl & 0xffffu, rd(cfg_base + ep_cap + PCI_EXP_LINK_CTL_STA) & 0xffffu);
			}
		}
	}
	if (stop_after == 10u) {
		return 1;
	}
	if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: quiesce requested before step 11; aborting bring-up\n");
		return -30;
	}

	/* Step 11: Outbound iATU MEM32, BAR0/BAR2 sizing & placement, and MHI/BHI read */
	say("pcie: step 11: iATU1 MEM32, BAR0/BAR2 placement, and MHI/BHI read\n");
	wr(atu_base + ATU_STRIDE + ATU_BASE_LO, b->pcie.mem32);
	wr(atu_base + ATU_STRIDE + ATU_BASE_HI, 0u);
	wr(atu_base + ATU_STRIDE + ATU_LIMIT, b->pcie.mem32 + b->pcie.mem32_size - 1u);
	wr(atu_base + ATU_STRIDE + ATU_UPPER_LIMIT, 0u);
	wr(atu_base + ATU_STRIDE + ATU_TARGET_LO, b->pcie.mem32);
	wr(atu_base + ATU_STRIDE + ATU_TARGET_HI, 0u);
	wr(atu_base + ATU_STRIDE + ATU_CTRL1, ATU_TYPE_MEM);
	wr(atu_base + ATU_STRIDE + ATU_CTRL2, ATU_CTRL2_ENABLE);
	if (!pcie_wait_bits_set(atu_base + ATU_STRIDE + ATU_CTRL2, ATU_CTRL2_ENABLE, 10, 10, NULL)) {
		say("pcie: iATU1 enable timeout\n");
		return -20;
	}
	__atomic_store_n(&atu1_enabled, true, __ATOMIC_RELEASE);

	/* Size and place BAR0 */
	bar0_saved = rd(cfg_base + 0x10u);
	wr(cfg_base + 0x10u, 0xffffffffu);
	bar0_mask = rd(cfg_base + 0x10u);
	wr(cfg_base + 0x10u, bar0_saved);
	bar0_size = pcie_bar_size(bar0_mask);
	bar0_phys = pcie_bar_place(b->pcie.mem32, b->pcie.mem32_size, bar0_size);
	if (bar0_size == 0 || bar0_phys == 0) {
		say("pcie: BAR0 sizing/placement failed (mask=%#x size=%#llx)\n",
		    bar0_mask, (unsigned long long)bar0_size);
		return -21;
	}
	wr(cfg_base + 0x10u, (uint32_t)bar0_phys | (bar0_mask & 0xfu));
	if (pcie_bar_is64(bar0_mask)) {
		wr(cfg_base + 0x14u, 0u);
	}
	if ((rd(cfg_base + 0x10u) & ~0xfu) != (uint32_t)bar0_phys) {
		say("pcie: BAR0 readback mismatch: %#x (expected %#llx)\n",
		    rd(cfg_base + 0x10u), (unsigned long long)bar0_phys);
		return -22;
	}
	say("pcie: BAR0 placed at %#llx size %#llx (mask=%#x 64bit=%u)\n",
	    (unsigned long long)bar0_phys, (unsigned long long)bar0_size,
	    bar0_mask, pcie_bar_is64(bar0_mask) ? 1u : 0u);

	/* Probe optional BAR2 (0x18) */
	bar2_saved = rd(cfg_base + 0x18u);
	wr(cfg_base + 0x18u, 0xffffffffu);
	bar2_mask = rd(cfg_base + 0x18u);
	wr(cfg_base + 0x18u, bar2_saved);
	bar2_size = pcie_bar_size(bar2_mask);
	if (bar2_size != 0) {
		uint64_t win_end = (uint64_t)b->pcie.mem32 + b->pcie.mem32_size;
		uint64_t rem_base = bar0_phys + bar0_size;

		if (rem_base < win_end) {
			bar2_phys = pcie_bar_place(rem_base, win_end - rem_base, bar2_size);
		}
		if (bar2_phys != 0) {
			wr(cfg_base + 0x18u, (uint32_t)bar2_phys | (bar2_mask & 0xfu));
			if (pcie_bar_is64(bar2_mask)) {
				wr(cfg_base + 0x1cu, 0u);
			}
			say("pcie: BAR2 placed at %#llx size %#llx (mask=%#x)\n",
			    (unsigned long long)bar2_phys, (unsigned long long)bar2_size, bar2_mask);
		} else {
			say("pcie: BAR2 size %#llx does not fit remaining MEM32 window\n",
			    (unsigned long long)bar2_size);
		}
	} else {
		say("pcie: BAR2=none\n");
	}

	/* Enable endpoint memory decoding and bus master */
	wr(cfg_base + DBI_COMMAND, rd(cfg_base + DBI_COMMAND) | PCI_CMD_MEM_EN | PCI_CMD_BUS_MASTER);
	__atomic_store_n(&ep_cmd_enabled, true, __ATOMIC_RELEASE);
	if ((rd(cfg_base + DBI_COMMAND) & (PCI_CMD_MEM_EN | PCI_CMD_BUS_MASTER)) !=
	    (PCI_CMD_MEM_EN | PCI_CMD_BUS_MASTER)) {
		say("pcie: endpoint COMMAND enable failed: %#x\n", rd(cfg_base + DBI_COMMAND));
		return -23;
	}

	/* Map BAR0 and read MHI/BHI registers with strict bounds check */
	if (!bar0_base) {
		bar0_base = ml_io_map_unmappable((vm_offset_t)bar0_phys, (vm_size_t)bar0_size, VM_WIMG_IO);
	}
	if (!bar0_base) {
		say("pcie: failed to map BAR0 (%#llx/%#llx)\n",
		    (unsigned long long)bar0_phys, (unsigned long long)bar0_size);
		return -24;
	}
	mhireglen = rd(bar0_base + MHI_REGLEN);
	mhiver    = rd(bar0_base + MHI_VER);
	bhioff    = rd(bar0_base + MHI_BHIOFF);
	bhieoff   = rd(bar0_base + MHI_BHIEOFF);
	mhictrl   = rd(bar0_base + MHI_CTRL);
	mhistatus = rd(bar0_base + MHI_STATUS);
	say("pcie: MHI REGLEN=%#x VER=%#x BHIOFF=%#x BHIEOFF=%#x CTRL=%#x STATUS=%#x\n",
	    mhireglen, mhiver, bhioff, bhieoff, mhictrl, mhistatus);

	if (mhireglen == 0u || mhireglen == 0xffffffffu) {
		say("pcie: invalid MHIREGLEN=%#x\n", mhireglen);
		return -25;
	}
	if (bhioff != 0u && (bhioff & 3u) == 0u && (uint64_t)bhioff + 0x40ull <= bar0_size) {
		bhi_min = rd(bar0_base + bhioff + BHI_VERSION_MINOR);
		bhi_maj = rd(bar0_base + bhioff + BHI_VERSION_MAJOR);
		bhi_ee  = rd(bar0_base + bhioff + BHI_EXECENV);
		bhi_sts = rd(bar0_base + bhioff + BHI_STATUS);
		bhi_err = rd(bar0_base + bhioff + BHI_ERRCODE);
		say("pcie: BHI ver=%#x.%#x EXECENV=%#x [%s] STATUS=%#x ERRCODE=%#x\n",
		    bhi_maj, bhi_min, bhi_ee, pcie_execenv_name(bhi_ee), bhi_sts, bhi_err);
	} else {
		say("pcie: BHIOFF=%#x out of BAR0 bounds (%#llx); skipping BHI read\n",
		    bhioff, (unsigned long long)bar0_size);
		return -26;
	}

	say("pcie: WCN7861 17cb:110e UP (Gen%u x%u, BAR0=%#llx/%#x, MHIREGLEN=%#x, BHIOFF=%#x, BHI_EXECENV=%#x [%s])\n",
	    neg_gen, neg_lanes, (unsigned long long)bar0_phys, (uint32_t)bar0_size,
	    mhireglen, bhioff, bhi_ee, pcie_execenv_name(bhi_ee));

	if (stop_after == 11u) {
		return 1;
	}

	/* M3.2a/3.2b: apps_smmu + MSI + BHI/BHIe AMSS + optional QMI WLFW */
	if (mode >= 3u) {
		if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
			say("pcie: quiesce requested before MHI; aborting bring-up\n");
			return -30;
		}
		struct hakios_pcie_ep ep = {
			.bar0       = (volatile uint8_t *)(uintptr_t)bar0_base,
			.bar0_phys  = bar0_phys,
			.bar0_size  = (uint32_t)bar0_size,
			.cfg0       = (volatile uint8_t *)(uintptr_t)cfg_base,
			.msi_cap    = ep_msi_cap,
			.smmu_phys  = b->smmu.apps,
			.sid        = PCIE_SID_ENDPOINT,
			.bhioff     = bhioff,
			.bhieoff    = bhieoff,
			.gen        = neg_gen,
			.width      = neg_lanes,
			.mode       = mode,
			.qdss       = (qdss != 0u),
			.keep       = (keep_up != 0u),
			.dbi_debug0 = dbi_base ? (volatile uint32_t *)(uintptr_t)(dbi_base + DBI_PORT_DEBUG0) : NULL,
			.rddm_mode  = rddm_mode,
			.rddm_segs  = rddm_segs,
		};

		__atomic_store_n(&peach_mhi_stopped, false, __ATOMIC_RELEASE);
		__atomic_store_n(&peach_mhi_ep_quiesced, false, __ATOMIC_RELEASE);
		__atomic_store_n(&peach_mhi_smmu_quiesced, false, __ATOMIC_RELEASE);
		__atomic_store_n(&peach_mhi_active, true, __ATOMIC_RELEASE);
		if (!peach_mhi_start(&ep)) {
			say("pcie: peach_mhi_start failed\n");
			return -27;
		}
		if (mode >= 4u) {
			if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
				say("pcie: quiesce requested before WLFW; aborting bring-up\n");
				return -30;
			}
			__atomic_store_n(&peach_wlfw_active, true, __ATOMIC_RELEASE);
			if (!peach_wlfw_start(&ep)) {
				say("pcie: peach_wlfw_start failed\n");
				return -28;
			}
			if (mode >= 5u) {
				if (__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
					say("pcie: quiesce requested before Wi-Fi; aborting bring-up\n");
					return -30;
				}
				__atomic_store_n(&peach_wifi_stop_claimed, false, __ATOMIC_RELEASE);
				__atomic_store_n(&peach_wifi_active, true, __ATOMIC_RELEASE);
				if (mode == 6u) {
					__atomic_store_n(&peach_station_started, true, __ATOMIC_RELEASE);
				}
				if (!peach_wifi_start(&ep, mode == 5u)) {
					say("pcie: peach_wifi_start failed\n");
					return -29;
				}
			}
		}
	}

	if (aspm >= 1u) {
		__atomic_store_n(&pcie_aspm_requested, aspm, __ATOMIC_RELEASE);
		pcie_aspm_enable();
	}

	if (keep_up != 0u) {
		say("pcie: pcie_keep=1; leaving link up until loader_return quiesce\n");
	}
	return 0;
}

/* ---- driver thread & entry point ------------------------------------------------------------------ */

static void
pcie_thread(__unused void *arg, __unused wait_result_t wait_result)
{
	const struct hakios_board *b = hakios_board();
	uint32_t mode = pcie_init_mode, gen = 2, physeq = 1, do_rails = 1, ant_rail = 1, do_wcal = 0, stop_after = 0;
	uint32_t keep_up = (mode == 6u) ? 1u : 0u;
	uint32_t qdss = 1u;
	uint32_t rddm_mode = 1, rddm_segs = 0;
	uint32_t pcie_aspm = 0;
	int bt_arg = 0;
	int rc = 0;

	thread_set_thread_name(current_thread(), "hakios-pcie");
	if (mode == 0u) {
		PE_parse_boot_argn("pcie", &mode, sizeof(mode));
		if (mode == 6u) {
			keep_up = 1u;
		}
	}
	PE_parse_boot_argn("pcie_gen", &gen, sizeof(gen));
	PE_parse_boot_argn("pcie_physeq", &physeq, sizeof(physeq));
	PE_parse_boot_argn("pcie_rails", &do_rails, sizeof(do_rails));
	PE_parse_boot_argn("pcie_ant_rail", &ant_rail, sizeof(ant_rail));
	PE_parse_boot_argn("pcie_wcal", &do_wcal, sizeof(do_wcal));
	PE_parse_boot_argn("pcie_stop", &stop_after, sizeof(stop_after));
	PE_parse_boot_argn("pcie_keep", &keep_up, sizeof(keep_up));
	PE_parse_boot_argn("pcie_qdss", &qdss, sizeof(qdss));
	PE_parse_boot_argn("pcie_rddm", &rddm_mode, sizeof(rddm_mode));
	PE_parse_boot_argn("pcie_rddm_segs", &rddm_segs, sizeof(rddm_segs));
	/* boot-arg pcie_aspm=0/1/2: opt-in link-layer ASPM L1 (1) or L1+L1SS (2) on RC0+EP after AMSS bring-up (default 0) */
	PE_parse_boot_argn("pcie_aspm", &pcie_aspm, sizeof(pcie_aspm));
	if (pcie_aspm > 2u) {
		pcie_aspm = 2u;
	}
	__atomic_store_n(&pcie_aspm_requested, pcie_aspm, __ATOMIC_RELEASE);
	if (PE_parse_boot_argn("bt", &bt_arg, sizeof(bt_arg)) && bt_arg != 0) {
		bt_coex_active = true;
	}
	if (gen < 1u || gen > 3u) {
		gen = 2u;
	}
	if (rddm_mode > 2u) {
		rddm_mode = 2u;
	}
	if (rddm_segs > 16u) {
		rddm_segs = 16u;
	}

	say("pcie: start mode=%u gen=%u physeq=%u rails=%u ant=%u wcal=%u stop=%u keep=%u qdss=%u rddm=%u aspm=%u bt_coex=%u\n",
	    mode, gen, physeq, do_rails, ant_rail, do_wcal, stop_after, keep_up, qdss, rddm_mode, pcie_aspm, bt_coex_active ? 1u : 0u);

	/* Map baseline read-only blocks first */
	gcc_base = ml_io_map(b->clocks.gcc, 0x100000u);
	tlmm_base = ml_io_map(b->pins.tlmm, TLMM_SIZE);
	tcsr_off = b->pcie.tcsr_clkref & 0xfffu;
	tcsr_base = ml_io_map(b->pcie.tcsr_clkref & ~0xfffu, 0x1000u);
	smmu_base = ml_io_map(b->smmu.apps, 0x2000u);
	cmd_db_size = b->rpmh.cmd_db_size;
	cmd_db = (const struct cmd_db_header *)ml_io_map_unmappable(b->rpmh.cmd_db, cmd_db_size, VM_WIMG_WCOMB);
	if (!gcc_base || !tlmm_base || !tcsr_base || !smmu_base || cmd_db == NULL) {
		say("pcie: baseline MMIO mapping failed\n");
		rc = -100;
		goto finish;
	}

	/* Step 0: RO survey (cmd-db, GCC, TCSR, TLMM, apps_smmu) */
	if (!pcie_survey_cmd_db(do_wcal != 0u)) {
		rc = -101;
		goto finish;
	}
	pcie_survey_gcc_tcsr_tlmm();
	pcie_survey_smmu();

	if (mode == 1u) {
		say("pcie: RO survey complete (pcie=1, bt_uart_busy=%u, zero writes)\n",
		    hakios_bt_uart_busy() ? 1u : 0u);
		rc = 0;
		goto finish;
	}

	/* Coexistence gate: wait up to 8 s for bt_uart.c to finish BT_EN pulse & FW download */
	{
		unsigned waited_ms = 0;

		while (hakios_bt_uart_busy()) {
			if (waited_ms == 0u) {
				say("pcie: waiting for bt_uart bring-up to finish...\n");
			}
			if (waited_ms >= 8000u || __atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
				say("pcie: bt_uart still busy after %u ms; aborting safely\n", waited_ms);
				rc = -102;
				goto finish;
			}
			sleep_ms(50);
			waited_ms += 50u;
		}
		if (waited_ms > 0u) {
			say("pcie: bt_uart finished after %u ms\n", waited_ms);
		}
	}

	/* Map active bring-up blocks (PARF, PHY, RSC) only in pcie=2..6 */
	rsc_base = ml_io_map(b->rpmh.rsc, 0x10000u);
	parf_base = ml_io_map(b->pcie.parf, 0x3000u);
	phy_base = ml_io_map(b->pcie.phy, HAKIOS_PCIE_PHY_SIZE);
	if (!rsc_base || !parf_base || !phy_base) {
		say("pcie: bring-up MMIO mapping failed\n");
		rc = -103;
		goto finish;
	}

	rc = pcie_bringup(mode, gen, physeq, do_rails, ant_rail, do_wcal, stop_after, keep_up, qdss,
	    rddm_mode, rddm_segs, pcie_aspm);
	/* Clean single-retry on transient WCN7861 MHI bring-up timeout (rc=-27) after full rollback. */
	if (rc == -27 && stop_after == 0u && !__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		say("pcie: MHI bring-up failed (rc=-27); rolling back cleanly and retrying once\n");
		pcie_teardown(false);
		sleep_ms(200);
		if (!__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
			rc = pcie_bringup(mode, gen, physeq, do_rails, ant_rail, do_wcal, stop_after, keep_up, qdss,
			    rddm_mode, rddm_segs, pcie_aspm);
		}
	}
	if (rc > 0) {
		say("pcie: stopped cleanly after step %u (pcie_stop=%u); quiescing\n", stop_after, stop_after);
		pcie_teardown(false);
	} else if (rc < 0) {
		say("pcie: bring-up failed (rc=%d); rolling back cleanly\n", rc);
		pcie_teardown(false);
	} else if (keep_up == 0u || __atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE)) {
		pcie_teardown(false);
	}

finish:
	pcie_kept_replay();
	__atomic_store_n(&pcie_result, rc, __ATOMIC_RELEASE);
	__atomic_store_n(&pcie_done, true, __ATOMIC_RELEASE);
	thread_terminate(current_thread());
}

void
hakios_pcie_init(void)
{
	uint32_t mode = 0, wifi_arg = 0;
	const struct hakios_board *b;
	thread_t thread;

	/* pcie=0 or absent: check wifi=1 for WCN7861 boards; otherwise zero hardware access. */
	if (!PE_parse_boot_argn("pcie", &mode, sizeof(mode)) || mode == 0u) {
		if (!hakios_board_has(HAKIOS_HAS_PCIE_WCN7861) ||
		    !PE_parse_boot_argn("wifi", &wifi_arg, sizeof(wifi_arg)) || wifi_arg == 0u) {
			return;
		}
		mode = 6u;
	}
	if (mode < 1u || mode > 6u) {
		hakios_say("pcie: unsupported pcie=%u (expected 1..6)\n", mode);
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_PCIE_WCN7861)) {
		hakios_say("pcie: board.dts lists no \"pcie-wcn7861\" feature\n");
		return;
	}
	b = hakios_board();
	if (b == NULL || !b->pcie.wired ||
	    !b->pcie.parf || !b->pcie.phy || !b->pcie.tcsr_clkref ||
	    !b->pcie.dbi || !b->pcie.atu || !b->pcie.cfg || !b->pcie.mem32 || !b->pcie.mem32_size ||
	    !b->clocks.gcc || !b->pins.tlmm || !b->rpmh.rsc || !b->rpmh.cmd_db || !b->rpmh.cmd_db_size ||
	    !b->smmu.apps) {
		hakios_say("pcie: incomplete board table pcie/clocks/pins/rpmh/smmu fields\n");
		return;
	}
	if (mode == 6u) {
		uint64_t fw_sz = 0;

		if (hakios_image_file("fw/peach", "amss20.bin", &fw_sz, NULL) == NULL) {
			hakios_say("pcie: fw/peach/amss20.bin not found in RAM disk; skipping WCN7861 Wi-Fi bring-up\n");
			return;
		}
		peach_wifi_attach_early_en0();
	}
	pcie_init_mode = mode;
	__atomic_store_n(&pcie_thread_started, true, __ATOMIC_RELEASE);
	if (kernel_thread_start(pcie_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		__atomic_store_n(&pcie_thread_started, false, __ATOMIC_RELEASE);
		hakios_say("pcie: failed to start bring-up thread\n");
	}
}
