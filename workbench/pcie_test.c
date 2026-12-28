/*
 * Host workbench unit & state-machine tests for drivers/board/pcie.c and pcie_phy_sm8850.h.
 * Runs under ASan + UBSan via host-test.sh (one scenario per process).
 */
#include <unistd.h>
#include "fakekernel.h"
#include "board/board.h"
#include "board/peach.h"
#include "rsc_model.h"
#include "tlmm_model.h"
#include "cmd_db_image.h"

#define VM_WIMG_IO 2
#define HAKIOS_MMIO_TEST

/* ---- test assertions & wait helpers --------------------------------------------------------------- */

static int failures;
extern char log_text[];

#define CHECK(c, ...) do { \
	if (!(c)) { \
		failures++; \
		fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #c); \
		fprintf(stderr, __VA_ARGS__); \
		fputc('\n', stderr); \
	} \
} while (0)

#define WAIT_FOR(cond, ms) do { \
	for (unsigned _w = 0; _w < (unsigned)(ms) * 10u && !(cond); _w++) { \
		usleep(100); \
	} \
} while (0)

/* ---- mock board & shared kernel hooks ------------------------------------------------------------- */

static struct hakios_board test_board = {
	.name = "infiniti",
	.description = "OnePlus 15 (SM8850 test model)",
	.soc = "sm8850",
	.features = HAKIOS_HAS_PCIE_WCN7861,
	.clocks = { .gcc = 0x00100000u },
	.pins   = { .tlmm = 0x0f100000u },
	.smmu   = { .apps = 0x15000000u, .wifi_stream = { 0x1400u, 0x1u } },
	.rpmh   = { .cmd_db = 0x81c60000u, .cmd_db_size = SIZE, .rsc = 0x18920000u, .tcs_offset = 0xd00u },
	.pcie   = {
		.parf = 0x01c00000u,
		.phy = 0x01c06000u,
		.tcsr_clkref = 0x01fd5044u,
		.dbi = 0x40000000u,
		.atu = 0x40001000u,
		.cfg = 0x40100000u,
		.mem32 = 0x40300000u,
		.mem32_size = 0x03d00000u,
		.wlan_en = 16u,
		.sw_ctrl = 18u,
		.wlan_sw_ctrl = 19u,
		.perst = 102u,
		.clkreq = 103u,
		.wake = 104u,
		.wired = 1u,
	},
};

const struct hakios_board *hakios_board(void) { return &test_board; }
bool hakios_board_has(uint32_t feature) { return (test_board.features & feature) != 0u; }

/* Locks and coexistence hooks */
static LCK_GRP_DECLARE(test_soc_grp, "test-soc");
LCK_MTX_DECLARE(hakios_smmu_lock, &test_soc_grp);

static unsigned rpmh_locks, gcc_locks, lock_at_return;
static bool in_return;
static unsigned bt_busy_polls_left;
static bool bt_busy_forever;
static unsigned bt_busy_checks;
static bool freeze_after_sn4_zero;
static unsigned sn4_zero_count;
static volatile bool frozen_in_teardown;
static volatile bool sn4_racer_stop;
static volatile unsigned sn4_racer_iters;

void hakios_rpmh_lock(void) { rpmh_locks++; lock_at_return += in_return ? 1u : 0u; }
void hakios_rpmh_unlock(void) {
	CHECK(rpmh_locks > 0, "RPMh lock balanced");
	rpmh_locks--;
	if (freeze_after_sn4_zero && sn4_zero_count > 0u) {
		__atomic_store_n(&frozen_in_teardown, true, __ATOMIC_RELEASE);
		thread_terminate(current_thread());
	}
}
void hakios_gcc_lock(void) { gcc_locks++; lock_at_return += in_return ? 1u : 0u; }
void hakios_gcc_unlock(void) { CHECK(gcc_locks > 0, "GCC lock balanced"); gcc_locks--; }

bool
hakios_bt_uart_busy(void)
{
	bt_busy_checks++;
	if (bt_busy_forever) {
		return true;
	}
	if (bt_busy_polls_left > 0u) {
		bt_busy_polls_left--;
		return true;
	}
	return false;
}

/* ---- MMIO mapping & register models --------------------------------------------------------------- */

static unsigned map_calls, unmappable_calls, bad_high_map_calls;
static bool bar0_mapped, cfg0_mapped, dbi_mapped, atu_mapped;
static vm_offset_t bar0_mapped_phys;
static vm_size_t bar0_mapped_size;

vm_offset_t
ml_io_map(vm_offset_t phys_addr, vm_size_t size __unused)
{
	map_calls++;
	if (phys_addr >= 0x40000000u) {
		bad_high_map_calls++;
	}
	return phys_addr;
}

vm_offset_t
ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size __unused)
{
	map_calls++;
	if (phys_addr == test_board.rpmh.cmd_db) {
		return (vm_offset_t)DB;
	}
	return phys_addr;
}

vm_offset_t
ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags)
{
	unmappable_calls++;
	if (phys_addr == test_board.rpmh.cmd_db) {
		return (vm_offset_t)DB;
	}
	CHECK(flags == VM_WIMG_IO, "MMIO >= 0x40000000 mapped with VM_WIMG_IO (got %u for %#lx)",
	    flags, (unsigned long)phys_addr);
	if (phys_addr == test_board.pcie.dbi) {
		dbi_mapped = true;
	} else if (phys_addr == test_board.pcie.atu) {
		atu_mapped = true;
	} else if (phys_addr == test_board.pcie.cfg) {
		cfg0_mapped = true;
	} else if (phys_addr >= test_board.pcie.mem32 &&
	    phys_addr < test_board.pcie.mem32 + test_board.pcie.mem32_size) {
		bar0_mapped = true;
		bar0_mapped_phys = phys_addr;
		bar0_mapped_size = size;
	}
	return phys_addr;
}

void ml_io_unmap(vm_offset_t addr __unused, vm_size_t sz __unused) {}

/* Event sequence counter for ordering checks */
static unsigned ev_seq;

/* RPMh transaction log (tracks EVERY triggered TCS transaction, unlike rsc.sent[8]) */
#define MAX_RPMH_TX 64
struct rpmh_tx_rec {
	unsigned seq;
	unsigned count;
	uint32_t addr[16];
	uint32_t data[16];
};
static struct rpmh_tx_rec rpmh_tx[MAX_RPMH_TX];
static unsigned rpmh_tx_count;
static unsigned sn4_first_vote_seq, sn4_raise_seq, sn4_zero_seq;

/* GCC model state */
static uint32_t gcc_collapse;
static uint32_t gcc_vote0, gcc_vote1, gcc_vote2, gcc_vote3;
static uint32_t gcc_pipe_mux;
static uint32_t gcc_bcr[2];
static uint32_t gcc_rcg_cfg[3], gcc_rcg_cmd[3];
static unsigned gcc_reads, gcc_writes, gcc_first_write_seq;
static unsigned gcc_gdsc_collapse_seq;
static unsigned pipe_mux_tcxo_teardown_seq, parf_phy_pwr_down_seq, phy_pwr_down_seq;
static bool gcc_bit11_touched;

/* TCSR model state */
static uint32_t tcsr_clkref_val;
static unsigned tcsr_reads, tcsr_writes, tcsr_bad_offset;

/* TLMM tracking */
static unsigned tlmm_forbidden;
static unsigned perst_low_seq, wlan_en_high_seq, perst_high_seq, perst_quiesce_low_seq;
static unsigned perst_quiesce_low_count;
static uint64_t perst_low_time_ns, perst_high_time_ns;

/* SMMU model state */
static uint32_t smmu_smr[128], smmu_s2cr[128];
static unsigned smmu_reads, smmu_writes, smmu_cb79_fault;

/* PARF, PHY, DBI, iATU, CFG0, BAR0 register arrays */
static uint32_t parf_regs[0x3000 / 4];
static uint32_t phy_regs[0x2000 / 4];
static uint32_t dbi_regs[0x1000 / 4];
static uint32_t atu_regs[0x1000 / 4];
static uint32_t cfg0_regs[0x1000 / 4];
static uint32_t bar0_regs[0x400 / 4];

static unsigned parf_writes, phy_writes_total, phy_pre_mux_writes, phy_post_mux_writes;
static unsigned parf_pm_ctrl_l1_prevent_writes, parf_pm_ctrl_l1_allow_writes;
static unsigned phy_bad_mux_order, phy_status_polls;
static unsigned dbi_writes, atu_writes, cfg0_reads, cfg0_writes, bar0_reads, unexpected_mmio, unclocked_mmio;
static unsigned link_polls, crs_polls_left;
static bool bar0_probing, bar2_probing;

static bool
pcie_hw_clocked(void)
{
	return (gcc_collapse & 5u) == 0u && (gcc_vote1 & 0x7fu) != 0u;
}

/* Fault injection toggles */
static bool fault_phy_timeout;
static bool fault_ltssm_timeout;
static bool fault_no_endpoint;

static uint32_t
gcc_read_reg(uint32_t off)
{
	gcc_reads++;
	switch (off) {
	case 0x5214cu: return gcc_collapse;
	case 0x6b004u: return (gcc_collapse & 1u) ? 0x00000001u : 0x80000000u;
	case 0x6b008u: return (gcc_collapse & 1u) ? (1u << 15) : (1u << 16);
	case 0x6c000u: return (gcc_collapse & 4u) ? 0x00000001u : 0x80000000u;
	case 0x6c004u: return (gcc_collapse & 4u) ? (1u << 15) : (1u << 16);
	case 0x52000u: return gcc_vote0;
	case 0x52008u: return gcc_vote1;
	case 0x52010u: return gcc_vote2;
	case 0x52018u: return gcc_vote3;
	case 0x6b000u: return gcc_bcr[0];
	case 0x6c01cu: return gcc_bcr[1];
	case 0x6b090u: return gcc_pipe_mux;
	case 0x6b094u: gcc_rcg_cmd[0] &= ~1u; return gcc_rcg_cmd[0];
	case 0x6b098u: return gcc_rcg_cfg[0];
	case 0x6b0acu: gcc_rcg_cmd[1] &= ~1u; return gcc_rcg_cmd[1];
	case 0x6b0b0u: return gcc_rcg_cfg[1];
	case 0x6b078u: gcc_rcg_cmd[2] &= ~1u; return gcc_rcg_cmd[2];
	case 0x6b07cu: return gcc_rcg_cfg[2];
	/* Polled & unpolled CBCRs */
	case 0x6b044u: return (gcc_vote1 & (1u << 3)) ? 0u : (1u << 31);
	case 0x6b01cu: return (gcc_vote1 & (1u << 5)) ? 0u : (1u << 31);
	case 0x10058u: return (gcc_vote1 & (1u << 6)) ? 0u : (1u << 31);
	case 0x6b054u: return (gcc_vote3 & (1u << 31)) ? 0u : (1u << 31);
	case 0x6b074u: return (gcc_vote0 & (1u << 22)) ? 0u : (1u << 31);
	case 0x6b064u: return ((gcc_vote1 & (1u << 4)) && (gcc_pipe_mux & 3u) == 0u) ? 0u : (1u << 31);
	case 0x6b020u: return (gcc_vote1 & (1u << 0)) ? 2u : (1u << 31);
	case 0x6b030u: return (gcc_vote1 & (1u << 1)) ? 2u : (1u << 31);
	case 0x6b040u: return (gcc_vote1 & (1u << 2)) ? 2u : (1u << 31);
	case 0x10068u: return (gcc_vote0 & (1u << 12)) ? 2u : (1u << 31);
	case 0x1007cu: return (gcc_vote0 & (1u << 19)) ? 2u : (1u << 31);
	case 0x10050u: return (gcc_vote0 & (1u << 20)) ? 2u : (1u << 31);
	case 0x6b018u: return (gcc_vote2 & (1u << 19)) ? 2u : (1u << 31);
	default:
		unexpected_mmio++;
		fprintf(stderr, "MODEL: unexpected GCC read at %#x\n", off);
		return 0u;
	}
}

static void
gcc_write_reg(uint32_t off, uint32_t val)
{
	gcc_writes++;
	if (gcc_first_write_seq == 0u) {
		gcc_first_write_seq = ++ev_seq;
	}
	switch (off) {
	case 0x5214cu:
		CHECK(in_return || gcc_locks == 1, "GCC collapse write serialized");
		if ((val & 5u) == 5u && (gcc_collapse & 5u) == 0u) {
			gcc_gdsc_collapse_seq = ++ev_seq;
		}
		gcc_collapse = val;
		break;
	case 0x52000u:
		CHECK(in_return || gcc_locks == 1, "GCC vote0 write serialized");
		if ((val ^ gcc_vote0) & (1u << 11)) {
			gcc_bit11_touched = true;
		}
		gcc_vote0 = val;
		break;
	case 0x52008u:
		CHECK(in_return || gcc_locks == 1, "GCC vote1 write serialized");
		gcc_vote1 = val;
		break;
	case 0x52010u:
		CHECK(in_return || gcc_locks == 1, "GCC vote2 write serialized");
		gcc_vote2 = val;
		break;
	case 0x52018u:
		CHECK(in_return || gcc_locks == 1, "GCC vote3 write serialized");
		gcc_vote3 = val;
		break;
	case 0x6b000u: gcc_bcr[0] = val; break;
	case 0x6c01cu: gcc_bcr[1] = val; break;
	case 0x6b090u:
		if ((gcc_pipe_mux & 3u) == 0u && (val & 3u) == 2u) {
			pipe_mux_tcxo_teardown_seq = ++ev_seq;
		}
		gcc_pipe_mux = val;
		break;
	case 0x6b094u: gcc_rcg_cmd[0] = val; break;
	case 0x6b098u: gcc_rcg_cfg[0] = val; break;
	case 0x6b0acu: gcc_rcg_cmd[1] = val; break;
	case 0x6b0b0u: gcc_rcg_cfg[1] = val; break;
	case 0x6b078u: gcc_rcg_cmd[2] = val; break;
	case 0x6b07cu: gcc_rcg_cfg[2] = val; break;
	default:
		unexpected_mmio++;
		fprintf(stderr, "MODEL: unexpected GCC write at %#x = %#x\n", off, val);
		break;
	}
}

uint32_t
hakios_test_rd(vm_offset_t addr)
{
	/* GCC */
	if (addr >= 0x00100000u && addr < 0x00200000u) {
		return gcc_read_reg((uint32_t)(addr - 0x00100000u));
	}
	/* PARF */
	if (addr >= 0x01c00000u && addr < 0x01c03000u) {
		uint32_t off = (uint32_t)(addr - 0x01c00000u);
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED PARF read at %#x\n", off);
		}
		if (off == 0x24u && (parf_regs[0x1b0u / 4] & (1u << 8)) && !fault_ltssm_timeout) {
			return 1u << 20;
		}
		return parf_regs[off / 4];
	}
	/* QMP PHY */
	if (addr >= 0x01c06000u && addr < 0x01c08000u) {
		uint32_t off = (uint32_t)(addr - 0x01c06000u);
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED PHY read at %#x\n", off);
		}
		if (off == 0x1414u) {
			phy_status_polls++;
			if (!fault_phy_timeout && phy_regs[0x1444u / 4] == 0x03u &&
			    phy_regs[0x1400u / 4] == 0x00u && phy_status_polls >= 2u) {
				phy_regs[0x1414u / 4] &= ~0x80u;
			}
		}
		return phy_regs[off / 4];
	}
	/* TCSR page */
	if (addr >= 0x01fd5000u && addr < 0x01fd6000u) {
		uint32_t off = (uint32_t)(addr - 0x01fd5000u);
		tcsr_reads++;
		if (off != 0x044u) {
			tcsr_bad_offset++;
			return 0u;
		}
		return tcsr_clkref_val;
	}
	/* XPU hole guard */
	if (addr >= 0x0f000000u && addr < 0x0f100000u) {
		tlmm_forbidden++;
		fprintf(stderr, "MODEL: FORBIDDEN access to XPU hole %#lx\n", (unsigned long)addr);
		return 0u;
	}
	/* TLMM */
	if (addr >= 0x0f100000u && addr < 0x0f200000u) {
		uint32_t pin = (uint32_t)(addr - 0x0f100000u) / 0x1000u;
		if (pin != 16u && pin != 18u && pin != 19u && pin != 102u && pin != 103u && pin != 104u) {
			tlmm_forbidden++;
			fprintf(stderr, "MODEL: FORBIDDEN TLMM read pin %u\n", pin);
			return 0u;
		}
		return tlmm_model_rd(addr);
	}
	/* APPS SMMU */
	if (addr >= 0x15000000u && addr < 0x15100000u) {
		uint32_t off = (uint32_t)(addr - 0x15000000u);
		smmu_reads++;
		if (off >= 0x80000u) {
			smmu_cb79_fault++;
			fprintf(stderr, "MODEL: FORBIDDEN SMMU context bank read at %#x\n", off);
			return 0u;
		}
		if (off == 0x000u) return 0x002e0406u;
		if (off == 0x020u) return 0x4c017e7au; /* 122 SMRs */
		if (off == 0x024u) return 0x60000051u; /* 81 CBs (0..80; 79 is TZ) */
		if (off == 0x028u) return 0x00000011u; /* OAS = 1 (36-bit PA) */
		if (off >= 0x800u && off < 0xa00u) return smmu_smr[(off - 0x800u) / 4];
		if (off >= 0xc00u && off < 0xe00u) return smmu_s2cr[(off - 0xc00u) / 4];
		return 0u;
	}
	/* RPMh RSC DRV-2 */
	if (addr == 0x18920000u) {
		return 0x00020000u; /* RSC major version 2 */
	}
	if (addr >= 0x18920000u && addr < 0x18930000u) {
		return rsc_model_rd(addr);
	}
	/* DBI */
	if (addr >= 0x40000000u && addr < 0x40001000u) {
		uint32_t off = (uint32_t)(addr - 0x40000000u);
		CHECK(dbi_mapped, "DBI mapped via ml_io_map_unmappable before access");
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED DBI read at %#x\n", off);
		}
		if (off == 0x728u || off == 0x72cu) {
			if ((parf_regs[0x1b0u / 4] & (1u << 8)) && !fault_ltssm_timeout) {
				link_polls++;
				if (link_polls >= 4u) {
					uint32_t gen = dbi_regs[(0x70u + 0x30u) / 4] & 0xfu;
					if (gen == 0u) gen = 2u;
					dbi_regs[0x728u / 4] = 0x11u;
					dbi_regs[0x72cu / 4] = 1u << 4;
					dbi_regs[(0x70u + 0x10u) / 4] = (dbi_regs[(0x70u + 0x10u) / 4] & 0xffffu) | (((2u << 4) | gen) << 16);
				}
			}
		}
		return dbi_regs[off / 4];
	}
	/* iATU */
	if (addr >= 0x40001000u && addr < 0x40002000u) {
		CHECK(atu_mapped, "iATU mapped via ml_io_map_unmappable before access");
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED iATU read\n");
		}
		return atu_regs[(addr - 0x40001000u) / 4];
	}
	/* CFG0 */
	if (addr >= 0x40100000u && addr < 0x40200000u) {
		uint32_t off = (uint32_t)(addr - 0x40100000u);
		CHECK(cfg0_mapped, "CFG0 mapped via ml_io_map_unmappable before access");
		CHECK((atu_regs[0x04u / 4] & (1u << 31)) != 0u, "iATU0 enabled before CFG0 read");
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED CFG0 read at %#x\n", off);
		}
		cfg0_reads++;
		if (off == 0x00u) {
			if (fault_no_endpoint) {
				return 0xffffffffu;
			}
			if (crs_polls_left > 0u) {
				crs_polls_left--;
				return 0xffff0001u; /* Configuration Request Retry Status (CRS) */
			}
			return 0x110e17cbu;
		}
		if (off == 0x10u && bar0_probing) {
			return 0xffe00004u; /* 2 MiB, 64-bit memory BAR */
		}
		if (off == 0x18u && bar2_probing) {
			return 0x00000000u; /* BAR2 not implemented */
		}
		if (off < sizeof(cfg0_regs)) {
			return cfg0_regs[off / 4];
		}
		return 0u;
	}
	/* BAR0 (placed at 0x40400000) */
	if (bar0_mapped && addr >= bar0_mapped_phys && addr < bar0_mapped_phys + bar0_mapped_size) {
		uint32_t off = (uint32_t)(addr - bar0_mapped_phys);
		CHECK((atu_regs[(0x200u + 0x04u) / 4] & (1u << 31)) != 0u, "iATU1 enabled before BAR0 read");
		CHECK((cfg0_regs[0x04u / 4] & 0x6u) == 0x6u, "endpoint MEM|BM enabled before BAR0 read");
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED BAR0 read at %#x\n", off);
		}
		bar0_reads++;
		if (off < sizeof(bar0_regs)) {
			return bar0_regs[off / 4];
		}
		return 0u;
	}

	unexpected_mmio++;
	fprintf(stderr, "MODEL: unexpected MMIO read at %#lx\n", (unsigned long)addr);
	return 0u;
}

void
hakios_test_wr(vm_offset_t addr, uint32_t val)
{
	/* GCC */
	if (addr >= 0x00100000u && addr < 0x00200000u) {
		gcc_write_reg((uint32_t)(addr - 0x00100000u), val);
		return;
	}
	/* PARF */
	if (addr >= 0x01c00000u && addr < 0x01c03000u) {
		uint32_t off = (uint32_t)(addr - 0x01c00000u);
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED PARF write at %#x = %#x\n", off, val);
		}
		if (off == 0x20u) {
			if ((val & (1u << 5)) != 0u) {
				parf_pm_ctrl_l1_prevent_writes++;
			} else {
				parf_pm_ctrl_l1_allow_writes++;
			}
		}
		if (off == 0x40u && (parf_regs[0x40u / 4] & 1u) == 0u && (val & 1u) != 0u) {
			parf_phy_pwr_down_seq = ++ev_seq;
			CHECK((gcc_pipe_mux & 3u) == 2u,
			    "GCC_PIPE_MUX switched to TCXO before PARF_PHY_CTRL BIT(0) (mux=%#x)", gcc_pipe_mux);
		}
		parf_writes++;
		parf_regs[off / 4] = val;
		return;
	}
	/* QMP PHY */
	if (addr >= 0x01c06000u && addr < 0x01c08000u) {
		uint32_t off = (uint32_t)(addr - 0x01c06000u);
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED PHY write at %#x = %#x\n", off, val);
		}
		phy_writes_total++;
		if (off == 0x1440u && val == 0x00u) {
			/* Quiesce power-down write */
			phy_pwr_down_seq = ++ev_seq;
			CHECK((gcc_pipe_mux & 3u) == 2u,
			    "GCC_PIPE_MUX switched to TCXO before PHY PCS_PWR_DOWN=0 (mux=%#x)", gcc_pipe_mux);
		} else if ((gcc_pipe_mux & 3u) == 2u) {
			phy_pre_mux_writes++;
		} else if ((gcc_pipe_mux & 3u) == 0u) {
			phy_post_mux_writes++;
			if (off != 0x1400u && off != 0x1444u) {
				phy_bad_mux_order++;
			}
		} else {
			phy_bad_mux_order++;
		}
		phy_regs[off / 4] = val;
		return;
	}
	/* TCSR page */
	if (addr >= 0x01fd5000u && addr < 0x01fd6000u) {
		uint32_t off = (uint32_t)(addr - 0x01fd5000u);
		tcsr_writes++;
		if (off != 0x044u) {
			tcsr_bad_offset++;
			return;
		}
		tcsr_clkref_val = val;
		return;
	}
	/* XPU hole guard */
	if (addr >= 0x0f000000u && addr < 0x0f100000u) {
		tlmm_forbidden++;
		fprintf(stderr, "MODEL: FORBIDDEN write to XPU hole %#lx\n", (unsigned long)addr);
		return;
	}
	/* TLMM */
	if (addr >= 0x0f100000u && addr < 0x0f200000u) {
		uint32_t off = (uint32_t)(addr - 0x0f100000u);
		uint32_t pin = off / 0x1000u, reg = off % 0x1000u;
		if (pin != 16u && pin != 102u && pin != 103u && pin != 104u) {
			tlmm_forbidden++;
			fprintf(stderr, "MODEL: FORBIDDEN TLMM write pin %u\n", pin);
			return;
		}
		if (pin == 102u && reg == 4u) {
			if ((val & 2u) == 0u) {
				if (perst_low_seq == 0u) {
					perst_low_seq = ++ev_seq;
					perst_low_time_ns = mach_absolute_time();
				} else if (perst_high_seq != 0u) {
					perst_quiesce_low_seq = ++ev_seq;
					perst_quiesce_low_count++;
				}
			} else if ((val & 2u) != 0u && perst_high_seq == 0u) {
				perst_high_seq = ++ev_seq;
				perst_high_time_ns = mach_absolute_time();
			}
		}
		if (pin == 16u && reg == 4u && (val & 2u) != 0u && wlan_en_high_seq == 0u) {
			wlan_en_high_seq = ++ev_seq;
		}
		tlmm_model_wr(addr, val);
		return;
	}
	/* APPS SMMU */
	if (addr >= 0x15000000u && addr < 0x15100000u) {
		smmu_writes++;
		return;
	}
	/* RPMh RSC DRV-2 */
	if (addr >= 0x18920000u && addr < 0x18930000u) {
		uint32_t reg = (uint32_t)(addr - rsc.base);
		bool was_trig = (rsc.control & (1u << 24)) != 0u;
		CHECK(in_return || rpmh_locks == 1, "RPMh write serialized");
		rsc_model_wr(addr, val);
		if (reg == 0x14u && !was_trig && (val & (1u << 24)) && (val & (1u << 16))) {
			if (rpmh_tx_count < MAX_RPMH_TX) {
				struct rpmh_tx_rec *tx = &rpmh_tx[rpmh_tx_count++];
				tx->seq = ++ev_seq;
				tx->count = 0;
				for (unsigned c = 0; c < COMMANDS; c++) {
					if (rsc.enabled & (1u << c)) {
						tx->addr[tx->count] = rsc.address[c];
						tx->data[tx->count] = rsc.data[c];
						if (rsc.address[c] == 0x50020u) {
							if (rsc.data[c] == 0x40000000u) {
								sn4_zero_seq = tx->seq;
								sn4_zero_count++;
							} else if (sn4_first_vote_seq == 0u) {
								sn4_first_vote_seq = tx->seq;
							} else {
								sn4_raise_seq = tx->seq;
							}
						}
						tx->count++;
					}
				}
			}
		}
		return;
	}
	/* DBI */
	if (addr >= 0x40000000u && addr < 0x40001000u) {
		CHECK(dbi_mapped, "DBI mapped via ml_io_map_unmappable before write");
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED DBI write\n");
		}
		dbi_writes++;
		dbi_regs[(addr - 0x40000000u) / 4] = val;
		return;
	}
	/* iATU */
	if (addr >= 0x40001000u && addr < 0x40002000u) {
		CHECK(atu_mapped, "iATU mapped via ml_io_map_unmappable before write");
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED iATU write\n");
		}
		atu_writes++;
		atu_regs[(addr - 0x40001000u) / 4] = val;
		return;
	}
	/* CFG0 */
	if (addr >= 0x40100000u && addr < 0x40200000u) {
		uint32_t off = (uint32_t)(addr - 0x40100000u);
		CHECK(cfg0_mapped, "CFG0 mapped via ml_io_map_unmappable before write");
		if (!pcie_hw_clocked()) {
			unclocked_mmio++;
			fprintf(stderr, "MODEL: UNCLOCKED CFG0 write at %#x = %#x\n", off, val);
		}
		cfg0_writes++;
		if (off == 0x10u) {
			if (val == 0xffffffffu) {
				bar0_probing = true;
			} else {
				bar0_probing = false;
				cfg0_regs[0x10u / 4] = (val & ~0x1fffffu) | 0x4u;
			}
			return;
		}
		if (off == 0x18u) {
			bar2_probing = (val == 0xffffffffu);
			if (!bar2_probing) {
				cfg0_regs[0x18u / 4] = 0u;
			}
			return;
		}
		if (off < sizeof(cfg0_regs)) {
			cfg0_regs[off / 4] = val;
		}
		return;
	}

	unexpected_mmio++;
	fprintf(stderr, "MODEL: unexpected MMIO write at %#lx = %#x\n", (unsigned long)addr, val);
}

/* ---- mock stubs for M3.2/M3.3 peach_mhi / peach_wlfw / peach_sta / image -------------------------- */

static unsigned image_file_calls;
static bool mock_amss_present = true;
static const uint8_t mock_amss_bytes[64] = { 0x7f, 'E', 'L', 'F' };

const uint8_t *
hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out)
{
	image_file_calls++;
	if (dir != NULL && name != NULL && !strcmp(dir, "fw/peach") && !strcmp(name, "amss20.bin") &&
	    mock_amss_present) {
		if (size != NULL) {
			*size = sizeof(mock_amss_bytes);
		}
		if (disk_out != NULL) {
			*disk_out = 0;
		}
		return mock_amss_bytes;
	}
	return NULL;
}

static unsigned mhi_start_calls, mhi_stop_calls, mhi_quiesce_calls, mhi_quiesce_smmu_calls, mhi_free_calls;
static unsigned wlfw_start_calls, wlfw_stop_calls;
static unsigned wifi_attach_en0_calls, wifi_start_calls, wifi_stop_calls, wifi_quiesce_calls;
static unsigned mhi_stop_seq, wlfw_stop_seq, wifi_stop_seq, wifi_quiesce_seq;
static unsigned mhi_quiesce_seq, mhi_quiesce_smmu_seq;
static bool wifi_start_scan_only;
static struct hakios_pcie_ep last_ep;
static bool fault_mhi_start, fault_wlfw_start, fault_wifi_start;
static unsigned fault_mhi_start_fail_count;
static bool freeze_in_wifi_stop, freeze_in_mhi_stop, cancel_in_mhi_start;
static bool wait_quiesce_in_wifi_stop;
static volatile bool wifi_stop_entered;
static volatile bool *quiesce_req_ptr;

bool
peach_mhi_start(const struct hakios_pcie_ep *ep)
{
	mhi_start_calls++;
	if (ep != NULL) {
		last_ep = *ep;
	}
	if (cancel_in_mhi_start && quiesce_req_ptr != NULL) {
		__atomic_store_n(quiesce_req_ptr, true, __ATOMIC_RELEASE);
	}
	if (fault_mhi_start_fail_count > 0u) {
		fault_mhi_start_fail_count--;
		return false;
	}
	return !fault_mhi_start;
}

void
peach_mhi_stop(void)
{
	mhi_stop_calls++;
	mhi_stop_seq = ++ev_seq;
	CHECK(!in_return, "peach_mhi_stop never called during loader_return quiesce");
	if (freeze_in_mhi_stop) {
		__atomic_store_n(&frozen_in_teardown, true, __ATOMIC_RELEASE);
		thread_terminate(current_thread());
	}
}

void
peach_mhi_quiesce_ep_nolock(void)
{
	mhi_quiesce_calls++;
	mhi_quiesce_seq = ++ev_seq;
}

void
peach_mhi_quiesce_smmu_nolock(void)
{
	mhi_quiesce_smmu_calls++;
	mhi_quiesce_smmu_seq = ++ev_seq;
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
	mhi_free_calls++;
	CHECK(!in_return, "peach_mhi_free_dma never called during loader_return quiesce");
}

bool
peach_wlfw_start(const struct hakios_pcie_ep *ep)
{
	wlfw_start_calls++;
	if (ep != NULL) {
		last_ep = *ep;
	}
	return !fault_wlfw_start;
}

void
peach_wlfw_stop(void)
{
	wlfw_stop_calls++;
	wlfw_stop_seq = ++ev_seq;
	CHECK(!in_return, "peach_wlfw_stop never called during loader_return quiesce");
}

void
peach_wifi_attach_early_en0(void)
{
	wifi_attach_en0_calls++;
	CHECK(fake_threads_started == 0u,
	    "peach_wifi_attach_early_en0 called synchronously before pcie_thread starts");
}

bool
peach_wifi_start(const struct hakios_pcie_ep *ep, bool scan_only)
{
	wifi_start_calls++;
	wifi_start_scan_only = scan_only;
	if (ep != NULL) {
		last_ep = *ep;
	}
	return !fault_wifi_start;
}

void
peach_wifi_stop(void)
{
	wifi_stop_calls++;
	wifi_stop_seq = ++ev_seq;
	CHECK(!in_return, "peach_wifi_stop never called during loader_return quiesce");
	__atomic_store_n(&wifi_stop_entered, true, __ATOMIC_RELEASE);
	if (freeze_in_wifi_stop) {
		__atomic_store_n(&frozen_in_teardown, true, __ATOMIC_RELEASE);
		thread_terminate(current_thread());
	}
	if (wait_quiesce_in_wifi_stop && quiesce_req_ptr != NULL) {
		WAIT_FOR(__atomic_load_n(quiesce_req_ptr, __ATOMIC_ACQUIRE), 2000);
		usleep(20000);
	}
}

static unsigned apple80211_summary_calls;

void
hakios_apple80211_summary(void)
{
	apple80211_summary_calls++;
}

void
peach_wifi_quiesce_nolock(void)
{
	wifi_quiesce_calls++;
	wifi_quiesce_seq = ++ev_seq;
}

/* Include the actual driver under test! */
#include "board/pcie.c"

/* ---- model initialization ------------------------------------------------------------------------- */

static void
init_models(void)
{
	/* Populate cmd-db with all 11 rails + L15B_E0 + vrm.wcal + 3 BCMs */
	static const uint8_t bcm_sn4_aux[8] = { 0x50, 0x16, 0x08, 0x00, 0x10, 0x00, 0x03, 0x00 }; /* unit 530000, width 16, vcd 3 */
	static const uint8_t bcm_sh0_aux[8] = { 0x20, 0xdf, 0x50, 0x00, 0x40, 0x00, 0x01, 0x00 }; /* unit 5300000, width 64, vcd 1 */
	static const uint8_t bcm_mc0_aux[8] = { 0x20, 0xdf, 0x50, 0x00, 0x10, 0x00, 0x00, 0x00 }; /* unit 5300000, width 16, vcd 0 */
	static const struct resource vrms[] = {
		{ "L2G_E0",   0x40d00u, NULL, 0 },
		{ "L3G_E0",   0x42200u, NULL, 0 },
		{ "S1J_E1",   0x44c00u, NULL, 0 },
		{ "S2J_E1",   0x40500u, NULL, 0 },
		{ "S7F_E0",   0x40200u, NULL, 0 },
		{ "S8F_E0",   0x40300u, NULL, 0 },
		{ "L8B_E0",   0x41600u, NULL, 0 },
		{ "C1A_E0",   0x46000u, NULL, 0 },
		{ "L3I_E0",   0x43b00u, NULL, 0 },
		{ "L1D_E0",   0x43500u, NULL, 0 },
		{ "L3D_E0",   0x43f00u, NULL, 0 },
		{ "L15B_E0",  0x40b00u, NULL, 0 },
		{ "vrm.wcal", 0x47808u, NULL, 0 },
	};
	static const struct resource bcms[] = {
		{ "SN4", 0x50020u, bcm_sn4_aux, 8 },
		{ "SH0", 0x50004u, bcm_sh0_aux, 8 },
		{ "MC0", 0x50000u, bcm_mc0_aux, 8 },
	};

	empty();
	slave(0, CMD_DB_VRM, vrms, (unsigned)(sizeof(vrms) / sizeof(vrms[0])));
	slave(1, CMD_DB_BCM, bcms, (unsigned)(sizeof(bcms) / sizeof(bcms[0])));

	memset(&rsc, 0, sizeof(rsc));
	rsc.base = test_board.rpmh.rsc + test_board.rpmh.tcs_offset;
	apple80211_summary_calls = 0;
	peach_station_started = false;

	memset(&model, 0, sizeof(model));
	tlmm_model_at(test_board.pins.tlmm);
	model.cfg[103] = 0x00000003u; /* saved CLKREQ# */
	model.cfg[104] = 0x00000003u; /* saved WAKE# */
	model.input[18] = true;       /* SW_CTRL */

	/* GCC initial state: GDSCs collapsed, RSCC bits 20..21 already set */
	gcc_collapse = 0x5u;
	gcc_vote0 = 0u;
	gcc_vote1 = 0u;
	gcc_vote2 = (1u << 20) | (1u << 21);
	gcc_vote3 = 0u;
	gcc_pipe_mux = 2u;

	/* SMMU initial state matching OnePlus 15 Run 124 (SMRs 0..6, contexts 0..5) */
	memset(smmu_smr, 0, sizeof(smmu_smr));
	memset(smmu_s2cr, 0, sizeof(smmu_s2cr));
	for (unsigned i = 0; i < 6u; i++) {
		smmu_smr[i] = (1u << 31) | (0x100u + i);
		smmu_s2cr[i] = i;
	}
	smmu_smr[6] = (1u << 31) | 0x200u;
	smmu_s2cr[6] = 5u;

	/* PARF / PHY initial state */
	memset(parf_regs, 0, sizeof(parf_regs));
	parf_regs[0x00u / 4] = 1u << 29;
	parf_regs[0x20u / 4] = 1u << 5;
	parf_regs[0x40u / 4] = 1u;
	parf_regs[0x2c00u / 4] = 1u;

	memset(phy_regs, 0, sizeof(phy_regs));
	phy_regs[0x1414u / 4] = 0x80u; /* BIT(7) set until PHY starts */

	/* DBI initial state */
	memset(dbi_regs, 0, sizeof(dbi_regs));
	dbi_regs[0x00u / 4] = 0x011617cbu;
	dbi_regs[0x34u / 4] = 0x70u;
	dbi_regs[0x70u / 4] = 0x00000010u; /* PCIe cap */
	dbi_regs[(0x70u + 0x0cu) / 4] = 0x00000023u;

	/* CFG0 initial state */
	memset(cfg0_regs, 0, sizeof(cfg0_regs));
	cfg0_regs[0x08u / 4] = 0x02800001u;
	cfg0_regs[0x2cu / 4] = 0x110e17cbu;
	cfg0_regs[0x34u / 4] = 0x50u;
	cfg0_regs[0x50u / 4] = 0x00007005u; /* MSI cap -> next 0x70 */
	cfg0_regs[0x70u / 4] = 0x00000010u; /* PCIe cap */

	/* BAR0 MHI + BHI initial state */
	memset(bar0_regs, 0, sizeof(bar0_regs));
	bar0_regs[0x00u / 4] = 0x100u;      /* MHIREGLEN */
	bar0_regs[0x08u / 4] = 0x01000000u; /* MHIVER */
	bar0_regs[0x28u / 4] = 0x100u;      /* BHIOFF */
	bar0_regs[0x2cu / 4] = 0x224u;      /* BHIEOFF */
	bar0_regs[0x38u / 4] = 0x0u;        /* MHICTRL */
	bar0_regs[0x48u / 4] = 0x1u;        /* MHISTATUS */
	bar0_regs[(0x100u + 0x00u) / 4] = 0x0u; /* BHI_VERSION_MINOR */
	bar0_regs[(0x100u + 0x04u) / 4] = 0x1u; /* BHI_VERSION_MAJOR */
	bar0_regs[(0x100u + 0x28u) / 4] = 0x0u; /* BHI_EXECENV == PBL (0x0) */
	bar0_regs[(0x100u + 0x2cu) / 4] = 0x0u; /* BHI_STATUS */
	bar0_regs[(0x100u + 0x30u) / 4] = 0x0u; /* BHI_ERRCODE */
}

/* Helper to check RPMh transaction log for a specific (addr, data) write */
static unsigned
rpmh_count_write(uint32_t addr, uint32_t data)
{
	unsigned n = 0;

	for (unsigned i = 0; i < rpmh_tx_count; i++) {
		for (unsigned c = 0; c < rpmh_tx[i].count; c++) {
			if (rpmh_tx[i].addr[c] == addr && rpmh_tx[i].data[c] == data) {
				n++;
			}
		}
	}
	return n;
}

static bool
rpmh_saw_write(uint32_t addr, uint32_t data)
{
	return rpmh_count_write(addr, data) > 0u;
}

static bool
rpmh_touched_addr(uint32_t addr)
{
	for (unsigned i = 0; i < rpmh_tx_count; i++) {
		for (unsigned c = 0; c < rpmh_tx[i].count; c++) {
			if (rpmh_tx[i].addr[c] == addr) {
				return true;
			}
		}
	}
	return false;
}

static bool
rpmh_touched_range(uint32_t base)
{
	for (unsigned i = 0; i < rpmh_tx_count; i++) {
		for (unsigned c = 0; c < rpmh_tx[i].count; c++) {
			if (rpmh_tx[i].addr[c] >= base && rpmh_tx[i].addr[c] <= base + 8u) {
				return true;
			}
		}
	}
	return false;
}

static void
check_shared_rails_never_violated(void)
{
	/* SMPS rails MUST NEVER receive VRM_MODE (+8) */
	CHECK(!rpmh_touched_addr(0x44c08u), "S1J_E1 (SMPS) never received VRM_MODE");
	CHECK(!rpmh_touched_addr(0x40508u), "S2J_E1 (SMPS) never received VRM_MODE");
	CHECK(!rpmh_touched_addr(0x40208u), "S7F_E0 (SMPS) never received VRM_MODE");
	CHECK(!rpmh_touched_addr(0x40308u), "S8F_E0 (SMPS) never received VRM_MODE");

	/* Shared / always-on rails MUST NEVER be voted off */
	CHECK(!rpmh_saw_write(0x40204u, 0u), "S7F_E0 (UFS parent) NEVER voted off");
	CHECK(!rpmh_saw_write(0x40304u, 0u), "S8F_E0 (BT shared) NEVER voted off");
	CHECK(!rpmh_saw_write(0x43b04u, 0u), "L3I_E0 (UFS PHY refgen) NEVER voted off");

	/* AO / forbidden rails NEVER touched at all */
	CHECK(!rpmh_touched_range(0x43500u), "L1D_E0 (AO PLL) never voted");
	CHECK(!rpmh_touched_range(0x43f00u), "L3D_E0 (AO QREF) never voted");
	CHECK(!rpmh_touched_range(0x40b00u), "L15B_E0 (audio/USB) NEVER touched");
	CHECK(!rpmh_touched_range(0x47808u), "vrm.wcal NEVER touched by default");

	/* Keep-alive BCMs MC0 / SH0 NEVER zeroed */
	CHECK(!rpmh_touched_addr(0x50000u), "MC0 never written");
	CHECK(!rpmh_touched_addr(0x50004u), "SH0 never written");

	/* RSCC bits 20..21 in GCC 0x52010 NEVER cleared, BIT(11) in 0x52000 NEVER touched */
	CHECK((gcc_vote2 & ((1u << 20) | (1u << 21))) == ((1u << 20) | (1u << 21)),
	    "GCC 0x52010 RSCC bits 20..21 preserved (%#x)", gcc_vote2);
	CHECK(!gcc_bit11_touched, "GCC 0x52000 BIT(11) never touched on SM8850");
}

static void
check_common_invariants(void)
{
	CHECK(bad_high_map_calls == 0u, "zero ml_io_map() calls >= 0x40000000 (%u)", bad_high_map_calls);
	CHECK(tcsr_bad_offset == 0u, "TCSR only touched +0x044 (%u bad)", tcsr_bad_offset);
	CHECK(tlmm_forbidden == 0u, "no forbidden TLMM/EGPIO/XPU accesses (%u)", tlmm_forbidden);
	CHECK(smmu_writes == 0u, "zero SMMU writes in M3.1 (%u)", smmu_writes);
	CHECK(smmu_cb79_fault == 0u, "SMMU bank 79 NEVER accessed (%u)", smmu_cb79_fault);
	CHECK(unexpected_mmio == 0u, "zero unexpected MMIO accesses (%u)", unexpected_mmio);
	CHECK(unclocked_mmio == 0u, "zero unclocked PARF/PHY/DBI/iATU/CFG0/BAR0 MMIO accesses (%u)", unclocked_mmio);
	CHECK(!rsc.elsewhere && !rsc.changed_while_sent, "RSC clean");
	CHECK(!model.elsewhere && !model.drove_wrong, "TLMM clean");
	CHECK(rpmh_locks == 0u && gcc_locks == 0u, "locks balanced (rpmh=%u gcc=%u)", rpmh_locks, gcc_locks);
	CHECK(canary_whole(), "cmd-db canary intact");
}

/* ---- scenarios ------------------------------------------------------------------------------------ */

static void *
sn4_racer_thread(void *arg __unused)
{
	bool active = false;

	while (!__atomic_load_n(&sn4_racer_stop, __ATOMIC_ACQUIRE)) {
		hakios_pcie_sn4_set_active(active);
		active = !active;
		__atomic_fetch_add(&sn4_racer_iters, 1u, __ATOMIC_RELAXED);
		usleep(100);
	}
	return NULL;
}

static const char *const scenarios[] = {
	"pcie_zero_touch",
	"pcie_absent_zero_touch",
	"pcie1_ro_survey",
	"phy_table_integrity",
	"bdf_crc8_and_bar_math",
	"pcie2_happy_path",
	"parf_l1_prevent_and_ep_aspm",
	"sn4_dynamic_scaling",
	"sn4_rejected_on_teardown",
	"aspm_l1_optin_and_quiesce",
	"aspm_l1_refused_without_cap",
	"aspm_l1_after_amss_clean_teardown",
	"aspm_l1_enable_quiesce_race",
	"aspm_l1_exit_allow_and_l1ss",
	"pcie3_mhi_dispatch",
	"pcie4_wlfw_dispatch",
	"pcie4_qdss_override_zero",
	"pcie5_passive_scan",
	"wifi1_missing_fw",
	"wifi1_station_and_quiesce",
	"pcie6_explicit_keep0",
	"fault_wifi_start_rollback",
	"mhi_retry_once_on_rc27",
	"quiesce_shared_rails",
	"quiesce_bt_coex",
	"quiesce_loader_return",
	"pcie_stop_wifi_keep_up",
	"pcie_stop_waits_clean_teardown",
	"quiesce_mid_teardown_wifi_freeze",
	"quiesce_mid_teardown_mhi_freeze",
	"quiesce_mid_teardown_post_clocks_freeze",
	"pcie_stop_cancels_bringup",
	"teardown_l0_guard_cfg0",
	"teardown_null_dbi_guard_cfg0",
	"stop_1",
	"stop_2",
	"stop_3",
	"stop_4",
	"stop_5",
	"stop_6",
	"stop_7",
	"stop_8",
	"stop_9",
	"stop_10",
	"stop_11",
	"fault_phy_timeout",
	"fault_ltssm_timeout",
	"fault_crs_then_ok",
	"fault_no_endpoint",
	"fault_bt_busy_wait",
	"fault_bt_busy_timeout",
};

int
main(int argc, char **argv)
{
	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i]);
		}
		return 0;
	}

	const char *scenario = argv[1];
	init_models();

	/* Test Group 1: pcie=0 and absent -> zero hardware access */
	if (!strcmp(scenario, "pcie_zero_touch") || !strcmp(scenario, "pcie_absent_zero_touch")) {
		boot_args = !strcmp(scenario, "pcie_zero_touch") ? "pcie=0" : "";
		hakios_pcie_init();
		hakios_pcie_stop();
		hakios_pcie_quiesce();
		CHECK(map_calls == 0u && unmappable_calls == 0u, "zero mappings (%u, %u)", map_calls, unmappable_calls);
		CHECK(gcc_reads == 0u && gcc_writes == 0u, "zero GCC access");
		CHECK(tcsr_reads == 0u && tcsr_writes == 0u, "zero TCSR access");
		CHECK(model.reads == 0u && model.writes == 0u, "zero TLMM access");
		CHECK(smmu_reads == 0u && smmu_writes == 0u, "zero SMMU access");
		CHECK(rpmh_tx_count == 0u, "zero RPMh traffic");
		CHECK(fake_threads_started == 0u, "no thread started");
		check_common_invariants();

	/* Test Group 2: pcie=1 RO survey + SMMU bank 79 blacklist */
	} else if (!strcmp(scenario, "pcie1_ro_survey")) {
		boot_args = "pcie=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 2000, "pcie=1 thread finished");
		CHECK(pcie_result == 0, "pcie=1 succeeded (%d)", pcie_result);
		CHECK(gcc_reads > 0u && gcc_writes == 0u, "GCC RO only (r=%u w=%u)", gcc_reads, gcc_writes);
		CHECK(tcsr_reads == 1u && tcsr_writes == 0u, "TCSR +0x044 RO only (r=%u w=%u)", tcsr_reads, tcsr_writes);
		CHECK(model.reads > 0u && model.writes == 0u, "TLMM RO only (r=%u w=%u)", model.reads, model.writes);
		CHECK(smmu_reads > 0u && smmu_writes == 0u, "SMMU RO only (r=%u w=%u)", smmu_reads, smmu_writes);
		CHECK(rpmh_tx_count == 0u && parf_writes == 0u && phy_writes_total == 0u &&
		    dbi_writes == 0u && atu_writes == 0u && cfg0_writes == 0u, "zero writes anywhere");
		CHECK(logged("free_smr=7 free_cb=6 (bank 79 blacklisted)"), "SMMU free SMR/CB logged: %s", log_text);
		CHECK(logged("pcie: RO survey complete"), "RO completion logged");
		/* Unit-check pcie_smmu_pick_free() explicitly blacklists bank 79 (contexts - 2 = 79) */
		{
			bool used[81];
			memset(used, 1, sizeof(used));
			used[79] = false;
			used[80] = false;
			CHECK(pcie_smmu_pick_free(used, 81u) == 80u, "bank 79 skipped, picks bank 80");
			used[80] = true;
			CHECK(pcie_smmu_pick_free(used, 81u) == ~0u, "only bank 79 free -> returns none");
		}
		hakios_pcie_quiesce();
		check_common_invariants();

	/* Test Group 3: PHY table 191-entry integrity */
	} else if (!strcmp(scenario, "phy_table_integrity")) {
		CHECK(HAKIOS_PCIE_PHY_SM8850_COUNT == 191u, "exact count 191");
		CHECK(HAKIOS_PCIE_PHY_SM8850_TAIL == 2u, "exact tail 2");
		CHECK(hakios_pcie_phy_sm8850[0].offset == 0x1440u && hakios_pcie_phy_sm8850[0].value == 0x03u,
		    "entry 0 == {0x1440, 0x03}");
		CHECK(hakios_pcie_phy_sm8850[188].offset == 0x19d0u && hakios_pcie_phy_sm8850[188].value == 0x1fu,
		    "entry 188 == {0x19d0, 0x1f}");
		CHECK(hakios_pcie_phy_sm8850[189].offset == 0x1400u && hakios_pcie_phy_sm8850[189].value == 0x00u,
		    "entry 189 == {0x1400, 0x00}");
		CHECK(hakios_pcie_phy_sm8850[190].offset == 0x1444u && hakios_pcie_phy_sm8850[190].value == 0x03u,
		    "entry 190 == {0x1444, 0x03}");
		for (unsigned i = 0; i < HAKIOS_PCIE_PHY_SM8850_COUNT; i++) {
			uint16_t off = hakios_pcie_phy_sm8850[i].offset;
			CHECK((off & 3u) == 0u, "entry %u offset %#x 4-byte aligned", i, off);
			CHECK((uint32_t)off + 4u <= 0x2000u, "entry %u offset %#x < 0x2000", i, off);
		}
		CHECK(HAKIOS_PCIE_PHY_PCS_SW_RESET == 0x1400u &&
		    HAKIOS_PCIE_PHY_PCS_STATUS1 == 0x1414u &&
		    HAKIOS_PCIE_PHY_PCS_STATUS_BIT == 0x80u &&
		    HAKIOS_PCIE_PHY_PCS_PWR_DOWN == 0x1440u &&
		    HAKIOS_PCIE_PHY_PCS_START == 0x1444u, "PCS constants match SM8850 v900");

	/* Test Group 4: BDF CRC-8 & BAR math */
	} else if (!strcmp(scenario, "bdf_crc8_and_bar_math")) {
		CHECK(pcie_bdf_crc8(0x0000u) == 0x00u, "crc8(0x0000) == 0x00 (got %#x)", pcie_bdf_crc8(0x0000u));
		/* CRC-8 poly 0x07 MSB-first: 0x0000 -> 0x00, 0x0100 -> 0x15 (PAGANI silicon value). */
		CHECK(pcie_bdf_crc8(0x0100u) == 0x15u, "crc8(0x0100) == 0x15 (got %#x)", pcie_bdf_crc8(0x0100u));
		CHECK(pcie_bar_size(0xffe00004u) == 0x200000ull, "BAR0 2 MiB size");
		CHECK(pcie_bar_is64(0xffe00004u), "BAR0 64-bit");
		CHECK(pcie_bar_size(0xffffffffu) == 0ull && pcie_bar_size(0u) == 0ull && pcie_bar_size(0xffffff01u) == 0ull,
		    "invalid/IO BAR masks rejected");
		CHECK(pcie_bar_place(0x40300000ull, 0x03d00000ull, 0x200000ull) == 0x40400000ull,
		    "2 MiB BAR0 placed at 0x40400000");
		CHECK(pcie_mem_base_limit(0x40300000ull, 0x03d00000ull) == 0x43f04030u,
		    "MEM_BASE_LIMIT == 0x43f04030");
		CHECK(pcie_id_pending(0xffffffffu) && pcie_id_pending(0xffff0001u) && !pcie_id_pending(0x110e17cbu),
		    "CRS and all-ones detection");
		CHECK(!strcmp(pcie_execenv_name(0u), "PBL"), "EXECENV 0 == PBL");
		CHECK(!strcmp(pcie_execenv_name(1u), "SBL"), "EXECENV 1 == SBL");
		CHECK(!strcmp(pcie_execenv_name(2u), "AMSS"), "EXECENV 2 == AMSS");
		CHECK(!strcmp(pcie_execenv_name(3u), "RDDM"), "EXECENV 3 == RDDM");

	/* Test Group 5: full pcie=2 happy path */
	} else if (!strcmp(scenario, "pcie2_happy_path")) {
		fake_delay_divisor = 1u; /* verify real >= 100 ms PERST# low hold */
		boot_args = "pcie=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 5000, "pcie=2 completed");
		CHECK(pcie_result == 0, "pcie=2 succeeded (rc=%d)\n%s", pcie_result, log_text);

		/* Verify 2-word SMPS votes and 3-word LDO votes */
		unsigned smps_2word = 0, ldo_3word = 0;
		for (unsigned i = 0; i < rpmh_tx_count; i++) {
			uint32_t a0 = rpmh_tx[i].addr[0];
			if (a0 == 0x44c00u || a0 == 0x40500u || a0 == 0x40200u || a0 == 0x40300u) {
				CHECK(rpmh_tx[i].count == 2u && rpmh_tx[i].addr[1] == a0 + 4u && rpmh_tx[i].data[1] == 1u,
				    "SMPS %#x voted with 2 words only (count=%u)", a0, rpmh_tx[i].count);
				smps_2word++;
			} else if (a0 == 0x40d00u || a0 == 0x42200u || a0 == 0x41600u || a0 == 0x43b00u) {
				CHECK(rpmh_tx[i].count == 3u && rpmh_tx[i].addr[1] == a0 + 8u && rpmh_tx[i].data[1] == 7u &&
				    rpmh_tx[i].addr[2] == a0 + 4u && rpmh_tx[i].data[2] == 1u,
				    "LDO %#x voted with 3 words (mv + mode=7 + enable=1)", a0);
				ldo_3word++;
			}
		}
		CHECK(smps_2word == 4u, "all 4 SMPS rails got 2-word votes (%u)", smps_2word);
		CHECK(ldo_3word == 4u, "all 4 LDO rails got 3-word votes (%u)", ldo_3word);

		/* Verify SN4 BCM ordering: floor before GCC, raise after L0, zero after GDSC collapse */
		CHECK(sn4_first_vote_seq > 0u && sn4_first_vote_seq < gcc_first_write_seq,
		    "SN4 voted before GCC clocks (%u < %u)", sn4_first_vote_seq, gcc_first_write_seq);
		CHECK(sn4_raise_seq > sn4_first_vote_seq, "SN4 bandwidth raised after L0");
		CHECK(sn4_zero_seq > gcc_gdsc_collapse_seq && gcc_gdsc_collapse_seq > 0u,
		    "SN4 zeroed after GDSC collapse (%u > %u)", sn4_zero_seq, gcc_gdsc_collapse_seq);

		/* Verify SM8850 +0x10 RCGs, PHY ordering around pipe mux, BDF-to-SID */
		CHECK(gcc_rcg_cfg[2] == 0x605u, "phy_rchng RCG (0x6b078) programmed to 100 MHz (0x605)");
		CHECK(phy_pre_mux_writes == 189u && phy_post_mux_writes == 2u && phy_bad_mux_order == 0u,
		    "PHY 189 pre-mux -> mux=0 -> 2 tail writes (pre=%u post=%u bad=%u)",
		    phy_pre_mux_writes, phy_post_mux_writes, phy_bad_mux_order);
		CHECK(parf_regs[(0x2000u + 4u * 0x15u) / 4] == 0x01000100u && !(parf_regs[0x2c00u / 4] & 1u),
		    "PARF BDF-to-SID[0x15] == 0x01000100 & bypass clear");

		/* Verify PERST# >= 100 ms low before release */
		CHECK(perst_low_seq > 0u && perst_low_seq < wlan_en_high_seq && wlan_en_high_seq < perst_high_seq,
		    "PERST# low (%u) < WLAN_EN high (%u) < PERST# high (%u)",
		    perst_low_seq, wlan_en_high_seq, perst_high_seq);
		CHECK((perst_high_time_ns - perst_low_time_ns) >= 100ull * NSEC_PER_MSEC,
		    "PERST# held low >= 100 ms (%llu ms)",
		    (unsigned long long)((perst_high_time_ns - perst_low_time_ns) / NSEC_PER_MSEC));

		/* Verify BAR0 placement, MHI/BHI read, PASS banner, and clean quiesce */
		CHECK(bar0_mapped && bar0_mapped_phys == 0x40400000u && bar0_mapped_size == 0x200000u,
		    "BAR0 2 MiB mapped at 0x40400000 (%#lx/%#lx)",
		    (unsigned long)bar0_mapped_phys, (unsigned long)bar0_mapped_size);
		CHECK(bar0_reads >= 11u, "MHI + BHI registers read (%u)", bar0_reads);
		CHECK(logged("WCN7861 17cb:110e UP (Gen2 x2, BAR0=0x40400000/0x200000, MHIREGLEN=0x100, BHIOFF=0x100, BHI_EXECENV=0 [PBL])"),
		    "M3.1 PASS banner logged:\n%s", log_text);
		CHECK(mhi_start_calls == 0u && wlfw_start_calls == 0u && mhi_quiesce_calls == 0u,
		    "pcie=2 never invokes M3.2 hooks");
		CHECK(logged("pcie: quiesce complete") && logged("pcie: run log replay:"), "quiesce & replay logged");
		/* After quiesce: LTSSM off, PERST# low, WLAN_EN low, GDSCs collapsed, TCSR off, votes cleared */
		CHECK(!(parf_regs[0x1b0u / 4] & (1u << 8)), "LTSSM disabled on quiesce");
		CHECK((model.io[102] & 2u) == 0u && (model.io[16] & 2u) == 0u, "PERST# and WLAN_EN low on quiesce");
		CHECK((gcc_collapse & 5u) == 5u && tcsr_clkref_val == 0u, "GDSCs collapsed and TCSR clkref off");
		CHECK(gcc_vote0 == 0u && gcc_vote1 == 0u && gcc_vote3 == 0u && !(gcc_vote2 & (1u << 19)),
		    "added GCC votes cleared on quiesce");
		CHECK(pipe_mux_tcxo_teardown_seq > 0u && parf_phy_pwr_down_seq > pipe_mux_tcxo_teardown_seq &&
		    phy_pwr_down_seq > pipe_mux_tcxo_teardown_seq,
		    "PIPE mux parked to TCXO (%u) BEFORE PARF_PHY_CTRL (%u) and PHY PCS_PWR_DOWN (%u)",
		    pipe_mux_tcxo_teardown_seq, parf_phy_pwr_down_seq, phy_pwr_down_seq);
		CHECK(parf_pm_ctrl_l1_prevent_writes >= 1u && parf_pm_ctrl_l1_allow_writes == 0u,
		    "PARF_PM_CTRL REQ_NOT_ENTR_L1 set during bring-up and never cleared (set=%u clr=%u)",
		    parf_pm_ctrl_l1_prevent_writes, parf_pm_ctrl_l1_allow_writes);
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5a2: PARF_PM_CTRL_REQ_NOT_ENTR_L1 set/restore + EP ASPM LNKCTL clear + diag read */
	} else if (!strcmp(scenario, "parf_l1_prevent_and_ep_aspm")) {
		uint32_t d0 = 0u, d1 = 0u, lsta = 0u, pm = 0u;

		fake_delay_divisor = 50u;
		/* Start with REQ_NOT_ENTR_L1 (bit 5) CLEAR and bit 2 set to test RMW + exact restore */
		parf_regs[0x20u / 4] = 0x00000004u;
		/* Endpoint PCIe cap at 0x70: LNKCTL (low 16b) has ASPM L0s+L1 (0x3) + bit 6 (0x40) */
		cfg0_regs[(0x70u + 0x10u) / 4] = 0x10220043u;
		boot_args = "pcie=2 pcie_keep=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "parf_l1_prevent_and_ep_aspm bring-up finished");
		CHECK(pcie_result == 0, "bring-up ok (rc=%d)", pcie_result);
		CHECK(parf_regs[0x20u / 4] == (0x00000004u | (1u << 5)),
		    "PARF_PM_CTRL REQ_NOT_ENTR_L1 set while link active (got %#x)", parf_regs[0x20u / 4]);
		CHECK((cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u,
		    "EP ASPM bits [1:0] cleared and bit 6 preserved (got %#x)",
		    cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu);
		CHECK(logged("pcie: cleared EP ASPM LNKCTL (0x43 -> 0x40)"),
		    "EP ASPM clear logged:\n%s", log_text);

		hakios_pcie_diag_read(&d0, &d1, &lsta, &pm);
		CHECK(d0 == 0x11u && (d1 & (1u << 4)) != 0u && lsta != 0xffffffffu && pm == (1u << 20),
		    "hakios_pcie_diag_read active values ok (d0=%#x d1=%#x lsta=%#x pm=%#x)",
		    d0, d1, lsta, pm);

		/* Clean teardown must restore PARF_PM_CTRL to 0x00000004 before dropping clocks */
		pcie_teardown(false);
		CHECK(parf_regs[0x20u / 4] == 0x00000004u,
		    "PARF_PM_CTRL restored to original 0x4 on teardown (got %#x)", parf_regs[0x20u / 4]);
		CHECK(parf_pm_ctrl_l1_prevent_writes == 1u && parf_pm_ctrl_l1_allow_writes == 1u,
		    "PARF_PM_CTRL written once to prevent L1 and once to restore (set=%u clr=%u)",
		    parf_pm_ctrl_l1_prevent_writes, parf_pm_ctrl_l1_allow_writes);

		/* Post-teardown diag read must safely return 0xffffffff with ZERO unclocked MMIO */
		hakios_pcie_diag_read(&d0, &d1, &lsta, &pm);
		CHECK(d0 == 0xffffffffu && d1 == 0xffffffffu && lsta == 0xffffffffu && pm == 0xffffffffu,
		    "hakios_pcie_diag_read returns all-ones after clocks dropped");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5b: pcie=3 dispatches peach_mhi_start & tears down before PERST# */
	} else if (!strcmp(scenario, "pcie3_mhi_dispatch")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=3";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=3 finished");
		CHECK(pcie_result == 0, "pcie=3 ok (rc=%d)", pcie_result);
		CHECK(mhi_start_calls == 1u && wlfw_start_calls == 0u, "MHI started, WLFW skipped");
		CHECK(last_ep.bar0_phys == 0x40400000ull && last_ep.bar0_size == 0x200000u, "ep BAR0 populated");
		CHECK(last_ep.msi_cap == 0x50u && last_ep.smmu_phys == 0x15000000u && last_ep.sid == 0x1401u,
		    "ep msi_cap/smmu/sid populated");
		CHECK(last_ep.bhioff == 0x100u && last_ep.bhieoff == 0x224u && last_ep.mode == 3u && last_ep.qdss &&
		    last_ep.dbi_debug0 != NULL && last_ep.rddm_mode == 1u,
		    "ep bhioff/bhieoff/mode/qdss(default=1)/dbi_debug0/rddm_mode populated");
		CHECK(mhi_stop_calls == 1u && mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u && mhi_free_calls == 1u,
		    "MHI stop + quiesce_ep + quiesce_smmu + free called once");
		CHECK(mhi_quiesce_seq > 0u && perst_quiesce_low_seq > 0u && mhi_quiesce_smmu_seq > 0u &&
		    mhi_quiesce_seq < perst_quiesce_low_seq && perst_quiesce_low_seq < mhi_quiesce_smmu_seq,
		    "quiesce_ep (%u) < PERST# low (%u) < quiesce_smmu (%u)",
		    mhi_quiesce_seq, perst_quiesce_low_seq, mhi_quiesce_smmu_seq);
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5c: pcie=4 pcie_qdss=1 pcie_keep=1 dispatches MHI+WLFW & lock-free quiesce */
	} else if (!strcmp(scenario, "pcie4_wlfw_dispatch")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=4 pcie_qdss=1 pcie_keep=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=4 finished");
		CHECK(pcie_result == 0, "pcie=4 ok (rc=%d)", pcie_result);
		CHECK(mhi_start_calls == 1u && wlfw_start_calls == 1u, "MHI and WLFW both started");
		CHECK(last_ep.mode == 4u && last_ep.qdss && last_ep.keep, "ep mode/qdss/keep populated");
		CHECK(mhi_stop_calls == 0u && wlfw_stop_calls == 0u && mhi_quiesce_calls == 0u && mhi_free_calls == 0u,
		    "pcie_keep=1 leaves MHI/WLFW active until loader_return");
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(lock_at_return == 0u, "ZERO locks during loader_return quiesce");
		CHECK(mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u &&
		    mhi_stop_calls == 0u && wlfw_stop_calls == 0u && mhi_free_calls == 0u,
		    "loader_return calls ONLY lock-free peach_mhi_quiesce_ep/smmu_nolock");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5d: pcie_qdss=0 overrides default qdss=1 */
	} else if (!strcmp(scenario, "pcie4_qdss_override_zero")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=4 pcie_qdss=0";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=4 pcie_qdss=0 finished");
		CHECK(pcie_result == 0, "pcie=4 pcie_qdss=0 ok (rc=%d)", pcie_result);
		CHECK(mhi_start_calls == 1u && wlfw_start_calls == 1u && wifi_start_calls == 0u,
		    "MHI and WLFW started, Wi-Fi skipped");
		CHECK(last_ep.mode == 4u && !last_ep.qdss && !last_ep.keep,
		    "pcie_qdss=0 explicitly overrides default qdss=1");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5e: pcie=5 passive-scan bench + strict teardown ordering */
	} else if (!strcmp(scenario, "pcie5_passive_scan")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=5";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=5 finished");
		CHECK(pcie_result == 0, "pcie=5 ok (rc=%d)", pcie_result);
		CHECK(wifi_attach_en0_calls == 0u, "pcie=5 does not attach early en0");
		CHECK(mhi_start_calls == 1u && wlfw_start_calls == 1u && wifi_start_calls == 1u,
		    "MHI, WLFW, and Wi-Fi all started");
		CHECK(wifi_start_scan_only, "pcie=5 calls peach_wifi_start(ep, true)");
		CHECK(last_ep.mode == 5u && last_ep.qdss && !last_ep.keep,
		    "pcie=5 ep has mode=5, default qdss=1, keep=0");
		CHECK(wifi_stop_calls == 1u && wlfw_stop_calls == 1u && mhi_stop_calls == 1u &&
		    mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u && mhi_free_calls == 1u &&
		    wifi_quiesce_calls == 0u,
		    "pcie=5 clean teardown invokes stop hooks once and never quiesce_nolock");
		CHECK(wifi_stop_seq > 0u && wlfw_stop_seq > 0u && mhi_stop_seq > 0u &&
		    mhi_quiesce_seq > 0u && perst_quiesce_low_seq > 0u && mhi_quiesce_smmu_seq > 0u &&
		    wifi_stop_seq < wlfw_stop_seq && wlfw_stop_seq < mhi_stop_seq &&
		    mhi_stop_seq < mhi_quiesce_seq && mhi_quiesce_seq < perst_quiesce_low_seq &&
		    perst_quiesce_low_seq < mhi_quiesce_smmu_seq,
		    "strict teardown order: wifi_stop(%u) < wlfw_stop(%u) < mhi_stop(%u) < mhi_quiesce_ep(%u) < PERST#(%u) < smmu(%u)",
		    wifi_stop_seq, wlfw_stop_seq, mhi_stop_seq, mhi_quiesce_seq, perst_quiesce_low_seq, mhi_quiesce_smmu_seq);
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5f: wifi=1 bails cleanly if fw/peach/amss20.bin is missing */
	} else if (!strcmp(scenario, "wifi1_missing_fw")) {
		mock_amss_present = false;
		boot_args = "wifi=1";
		hakios_pcie_init();
		hakios_pcie_quiesce();
		CHECK(image_file_calls == 1u, "checked fw/peach/amss20.bin");
		CHECK(wifi_attach_en0_calls == 0u, "did NOT attach early en0 when firmware missing");
		CHECK(fake_threads_started == 0u, "did NOT start pcie_thread when firmware missing");
		CHECK(map_calls == 0u && unmappable_calls == 0u && rpmh_tx_count == 0u &&
		    gcc_writes == 0u && model.writes == 0u, "zero hardware access when firmware missing");
		CHECK(logged("fw/peach/amss20.bin not found"), "logged helpful missing-firmware message: %s", log_text);
		check_common_invariants();

	/* Test Group 5g: wifi=1 attaches early en0 synchronously, runs mode=6 keep_up=1 qdss=1, lock-free quiesce */
	} else if (!strcmp(scenario, "wifi1_station_and_quiesce")) {
		fake_delay_divisor = 50u;
		mock_amss_present = true;
		boot_args = "wifi=1";
		hakios_pcie_init();
		CHECK(image_file_calls == 1u && wifi_attach_en0_calls == 1u,
		    "wifi=1 verified amss20.bin and attached early en0 synchronously");
		EVENTUALLY(pcie_done, 3000, "wifi=1 bring-up finished");
		CHECK(pcie_result == 0, "wifi=1 bring-up ok (rc=%d)", pcie_result);
		CHECK(mhi_start_calls == 1u && wlfw_start_calls == 1u && wifi_start_calls == 1u,
		    "MHI, WLFW, and Wi-Fi station started");
		CHECK(!wifi_start_scan_only, "wifi=1 calls peach_wifi_start(ep, false)");
		CHECK(last_ep.mode == 6u && last_ep.keep && last_ep.qdss,
		    "wifi=1 ep has mode=6, keep=1, qdss=1");
		CHECK(wifi_stop_calls == 0u && wifi_quiesce_calls == 0u && mhi_quiesce_calls == 0u &&
		    mhi_free_calls == 0u, "wifi=1 leaves link up until loader_return quiesce");
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(lock_at_return == 0u, "ZERO locks during loader_return quiesce");
		CHECK(wifi_quiesce_calls == 1u && mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u &&
		    wifi_stop_calls == 0u && wlfw_stop_calls == 0u && mhi_stop_calls == 0u && mhi_free_calls == 0u,
		    "loader_return calls ONLY lock-free peach_wifi_quiesce_nolock + peach_mhi_quiesce_ep/smmu_nolock");
		CHECK(wifi_quiesce_seq > 0u && mhi_quiesce_seq > 0u && perst_quiesce_low_seq > 0u &&
		    mhi_quiesce_smmu_seq > 0u && wifi_quiesce_seq < mhi_quiesce_seq &&
		    mhi_quiesce_seq < perst_quiesce_low_seq && perst_quiesce_low_seq < mhi_quiesce_smmu_seq,
		    "strict quiesce order: wifi_quiesce(%u) < mhi_quiesce_ep(%u) < PERST#(%u) < smmu(%u)",
		    wifi_quiesce_seq, mhi_quiesce_seq, perst_quiesce_low_seq, mhi_quiesce_smmu_seq);
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5h: explicit pcie=6 with pcie_keep=0 override */
	} else if (!strcmp(scenario, "pcie6_explicit_keep0")) {
		fake_delay_divisor = 50u;
		mock_amss_present = true;
		boot_args = "pcie=6 pcie_keep=0";
		hakios_pcie_init();
		CHECK(image_file_calls == 1u && wifi_attach_en0_calls == 1u,
		    "pcie=6 verified amss20.bin and attached early en0 synchronously");
		EVENTUALLY(pcie_done, 3000, "pcie=6 pcie_keep=0 finished");
		CHECK(pcie_result == 0, "pcie=6 pcie_keep=0 ok (rc=%d)", pcie_result);
		CHECK(wifi_start_calls == 1u && !wifi_start_scan_only && last_ep.mode == 6u &&
		    last_ep.qdss && !last_ep.keep, "pcie=6 honors explicit pcie_keep=0");
		CHECK(wifi_stop_calls == 1u && wlfw_stop_calls == 1u && mhi_stop_calls == 1u &&
		    wifi_stop_seq < wlfw_stop_seq && wlfw_stop_seq < mhi_stop_seq &&
		    mhi_stop_seq < mhi_quiesce_seq, "pcie=6 pcie_keep=0 tore down cleanly in order");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5i: peach_wifi_start failure rolls back in strict order */
	} else if (!strcmp(scenario, "fault_wifi_start_rollback")) {
		fake_delay_divisor = 50u;
		fault_wifi_start = true;
		boot_args = "pcie=5";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "fault_wifi_start_rollback finished");
		CHECK(pcie_result == -29, "peach_wifi_start failure returned -29 (got %d)", pcie_result);
		CHECK(wifi_stop_calls == 1u && wlfw_stop_calls == 1u && mhi_stop_calls == 1u &&
		    mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u && mhi_free_calls == 1u,
		    "rollback stopped Wi-Fi/WLFW/MHI and freed DMA");
		CHECK(wifi_stop_seq < wlfw_stop_seq && wlfw_stop_seq < mhi_stop_seq &&
		    mhi_stop_seq < mhi_quiesce_seq && mhi_quiesce_seq < perst_quiesce_low_seq &&
		    perst_quiesce_low_seq < mhi_quiesce_smmu_seq, "rollback followed strict teardown order");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 5j: transient MHI CMD_START rc=-27 triggers clean rollback + single retry */
	} else if (!strcmp(scenario, "mhi_retry_once_on_rc27")) {
		fake_delay_divisor = 50u;
		mock_amss_present = true;
		fault_mhi_start_fail_count = 1u;
		boot_args = "wifi=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 4000, "mhi_retry_once_on_rc27 finished");
		CHECK(pcie_result == 0, "transient MHI rc=-27 recovered on retry (rc=%d)", pcie_result);
		CHECK(mhi_start_calls == 2u && wlfw_start_calls == 1u && wifi_start_calls == 1u,
		    "MHI tried twice, WLFW/Wi-Fi started once (mhi=%u wlfw=%u wifi=%u)",
		    mhi_start_calls, wlfw_start_calls, wifi_start_calls);
		CHECK(mhi_stop_calls == 1u && mhi_free_calls == 1u,
		    "first attempt rolled back MHI cleanly (stop=%u free=%u)", mhi_stop_calls, mhi_free_calls);
		CHECK(logged("MHI bring-up failed (rc=-27); rolling back cleanly and retrying once"),
		    "logged clean rc=-27 retry:\n%s", log_text);
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(lock_at_return == 0u, "ZERO locks during loader_return quiesce");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6a: shared-rail protection on quiesce (bt=0) */
	} else if (!strcmp(scenario, "quiesce_shared_rails")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=2 finished");
		CHECK(pcie_result == 0, "pcie=2 ok");
		/* Exclusive & BT-shared rails dropped when bt=0 */
		CHECK(rpmh_saw_write(0x41604u, 0u), "L8B_E0 dropped");
		CHECK(rpmh_saw_write(0x46004u, 0u), "C1A_E0 dropped when bt=0");
		CHECK(rpmh_saw_write(0x40504u, 0u), "S2J_E1 dropped when bt=0");
		CHECK(rpmh_saw_write(0x44c04u, 0u), "S1J_E1 dropped when bt=0");
		CHECK(rpmh_saw_write(0x42204u, 0u), "L3G_E0 dropped when bt=0");
		CHECK(rpmh_saw_write(0x40d04u, 0u), "L2G_E0 dropped when bt=0");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6b: bt=2 coexistence keeps L2G/L3G/S1J/S2J/C1A ON during quiesce */
	} else if (!strcmp(scenario, "quiesce_bt_coex")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=2 bt=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=2 bt=2 finished");
		CHECK(pcie_result == 0, "pcie=2 bt=2 ok");
		CHECK(rpmh_saw_write(0x41604u, 0u), "exclusive L8B_E0 still dropped");
		CHECK(!rpmh_saw_write(0x40d04u, 0u), "L2G_E0 kept ON when bt=2");
		CHECK(!rpmh_saw_write(0x42204u, 0u), "L3G_E0 kept ON when bt=2");
		CHECK(!rpmh_saw_write(0x44c04u, 0u), "S1J_E1 kept ON when bt=2");
		CHECK(!rpmh_saw_write(0x40504u, 0u), "S2J_E1 kept ON when bt=2");
		CHECK(!rpmh_saw_write(0x46004u, 0u), "C1A_E0 kept ON when bt=2");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6c: lock-free / sleep-free loader_return quiesce with pcie_keep=1 */
	} else if (!strcmp(scenario, "quiesce_loader_return")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=2 pcie_keep=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=2 pcie_keep=1 finished");
		CHECK(pcie_result == 0, "pcie_keep=1 ok");
		CHECK((parf_regs[0x1b0u / 4] & (1u << 8)) != 0u, "link still up before loader_return quiesce");
		CHECK(sn4_zero_seq == 0u, "SN4 still active before loader_return quiesce");
		in_return = true;
		hakios_pcie_quiesce();
		hakios_pcie_quiesce(); /* idempotent second call */
		in_return = false;
		CHECK(lock_at_return == 0u, "ZERO locks taken during loader_return quiesce (%u)", lock_at_return);
		CHECK(!(parf_regs[0x1b0u / 4] & (1u << 8)), "LTSSM stopped on loader_return quiesce");
		CHECK((gcc_collapse & 5u) == 5u && sn4_zero_seq > 0u, "GDSCs collapsed & SN4 zeroed");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6d: hakios_pcie_stop() cleanly stops Wi-Fi in normal context before loader_return quiesce */
	} else if (!strcmp(scenario, "pcie_stop_wifi_keep_up")) {
		fake_delay_divisor = 50u;
		mock_amss_present = true;
		boot_args = "wifi=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "wifi=1 bring-up finished");
		CHECK(pcie_result == 0, "wifi=1 ok (rc=%d)", pcie_result);
		CHECK(__atomic_load_n(&peach_wifi_active, __ATOMIC_ACQUIRE), "Wi-Fi active before hakios_pcie_stop()");
		CHECK(wifi_stop_calls == 0u && wifi_quiesce_calls == 0u, "Wi-Fi not stopped yet");

		hakios_pcie_stop();
		hakios_pcie_stop(); /* idempotent second call */
		CHECK(__atomic_load_n(&pcie_quiesce_req, __ATOMIC_ACQUIRE), "pcie_quiesce_req set by hakios_pcie_stop()");
		CHECK(wifi_stop_calls == 1u && wifi_quiesce_calls == 0u,
		    "hakios_pcie_stop() called peach_wifi_stop() exactly once (%u, quiesce=%u)",
		    wifi_stop_calls, wifi_quiesce_calls);
		CHECK(!__atomic_load_n(&peach_wifi_active, __ATOMIC_ACQUIRE), "peach_wifi_active cleared after clean stop");
		CHECK(__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE), "PCIe HW still active until quiesce");

		in_return = true;
		hakios_pcie_quiesce();
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(lock_at_return == 0u, "ZERO locks during loader_return quiesce (%u)", lock_at_return);
		CHECK(wifi_stop_calls == 1u && wifi_quiesce_calls == 0u,
		    "quiesce did not re-stop or nolock-quiesce already-stopped Wi-Fi");
		CHECK(mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u && mhi_free_calls == 0u,
		    "quiesce ran lock-free MHI EP + SMMU teardown");
		CHECK(!(parf_regs[0x1b0u / 4] & (1u << 8)), "LTSSM disabled");
		CHECK((model.io[102] & 2u) == 0u && (model.io[16] & 2u) == 0u, "PERST# and WLAN_EN LOW");
		CHECK((gcc_collapse & 5u) == 5u && tcsr_clkref_val == 0u && sn4_zero_seq > 0u,
		    "GDSCs collapsed, TCSR off, SN4 zeroed");
		CHECK(rpmh_saw_write(0x41604u, 0u) && rpmh_saw_write(0x40d04u, 0u), "exclusive rails dropped");
		CHECK(__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE) &&
		    !__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE), "teardown marked done");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6e: hakios_pcie_stop() waits for pcie_thread finishing clean teardown */
	} else if (!strcmp(scenario, "pcie_stop_waits_clean_teardown")) {
		fake_delay_divisor = 50u;
		quiesce_req_ptr = &pcie_quiesce_req;
		wait_quiesce_in_wifi_stop = true;
		boot_args = "pcie=5";
		hakios_pcie_init();
		EVENTUALLY(__atomic_load_n(&wifi_stop_entered, __ATOMIC_ACQUIRE), 3000,
		    "pcie_thread entered peach_wifi_stop() inside clean teardown");
		CHECK(!__atomic_load_n(&pcie_done, __ATOMIC_ACQUIRE), "pcie_thread still finishing teardown");

		hakios_pcie_stop();
		CHECK(__atomic_load_n(&pcie_done, __ATOMIC_ACQUIRE),
		    "hakios_pcie_stop() waited until pcie_thread finished clean teardown");
		CHECK(wifi_stop_calls == 1u && wlfw_stop_calls == 1u && mhi_stop_calls == 1u &&
		    mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u && mhi_free_calls == 1u,
		    "clean teardown completed exactly once without double-stopping Wi-Fi");
		CHECK(__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE) &&
		    !__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE), "clean teardown marked done");

		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(lock_at_return == 0u, "subsequent quiesce took zero locks");
		CHECK(wifi_quiesce_calls == 0u && mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u,
		    "subsequent quiesce was a clean no-op");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6f: CRITICAL RACE — pcie_thread frozen mid-teardown inside peach_wifi_stop() */
	} else if (!strcmp(scenario, "quiesce_mid_teardown_wifi_freeze")) {
		fake_delay_divisor = 50u;
		freeze_in_wifi_stop = true;
		boot_args = "pcie=5";
		hakios_pcie_init();
		EVENTUALLY(__atomic_load_n(&frozen_in_teardown, __ATOMIC_ACQUIRE), 3000,
		    "pcie_thread frozen mid-teardown in peach_wifi_stop()");
		/* Give thread_terminate() a moment to unwind before loader_return quiesce */
		usleep(10000);
		CHECK(__atomic_load_n(&pcie_clean_teardown_claimed, __ATOMIC_ACQUIRE),
		    "pcie_thread had already entered pcie_teardown(false)");
		CHECK(__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE) &&
		    !__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE),
		    "pcie_hw_active stays true & teardown_done false while frozen mid-teardown");
		CHECK((parf_regs[0x1b0u / 4] & (1u << 8)) != 0u && (model.io[102] & 2u) != 0u,
		    "link and PERST# still active before loader_return recovery");
		CHECK(mhi_quiesce_calls == 0u && mhi_quiesce_smmu_calls == 0u && sn4_zero_seq == 0u,
		    "remaining teardown steps not yet run");

		in_return = true;
		hakios_pcie_quiesce();
		hakios_pcie_quiesce(); /* idempotent second call */
		in_return = false;
		CHECK(lock_at_return == 0u, "ZERO locks during mid-teardown quiesce recovery (%u)", lock_at_return);
		CHECK(wifi_quiesce_calls == 1u && mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u,
		    "recovery ran peach_wifi_quiesce_nolock + peach_mhi_quiesce_ep/smmu_nolock (w=%u e=%u s=%u)",
		    wifi_quiesce_calls, mhi_quiesce_calls, mhi_quiesce_smmu_calls);
		CHECK(wlfw_stop_calls == 0u && mhi_stop_calls == 0u && mhi_free_calls == 0u,
		    "recovery never called sleeping wlfw_stop/mhi_stop/mhi_free_dma");
		CHECK(wifi_quiesce_seq > 0u && mhi_quiesce_seq > wifi_quiesce_seq &&
		    perst_quiesce_low_seq > mhi_quiesce_seq && mhi_quiesce_smmu_seq > perst_quiesce_low_seq,
		    "strict recovery order: wifi_quiesce(%u) < mhi_quiesce_ep(%u) < PERST#(%u) < smmu(%u)",
		    wifi_quiesce_seq, mhi_quiesce_seq, perst_quiesce_low_seq, mhi_quiesce_smmu_seq);
		CHECK(!(cfg0_regs[0x04u / 4] & 6u), "EP COMMAND MEM|BM cleared");
		CHECK(!(atu_regs[(0x200u + 0x04u) / 4] & (1u << 31)) && !(atu_regs[0x04u / 4] & (1u << 31)),
		    "iATU1 and iATU0 disabled");
		CHECK(!(parf_regs[0x1b0u / 4] & (1u << 8)), "LTSSM disabled");
		CHECK((model.io[102] & 2u) == 0u && (model.io[16] & 2u) == 0u, "PERST# and WLAN_EN LOW");
		CHECK((gcc_collapse & 5u) == 5u && tcsr_clkref_val == 0u && sn4_zero_seq > 0u,
		    "GDSCs collapsed, TCSR off, SN4 zeroed");
		CHECK(rpmh_saw_write(0x41604u, 0u) && rpmh_saw_write(0x40d04u, 0u) &&
		    rpmh_saw_write(0x42204u, 0u) && rpmh_saw_write(0x44c04u, 0u) &&
		    rpmh_saw_write(0x40504u, 0u) && rpmh_saw_write(0x46004u, 0u),
		    "all exclusive/BT-shared rails dropped (bt=0)");
		CHECK(__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE) &&
		    !__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE), "recovery completed teardown");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6g: CRITICAL RACE — pcie_thread frozen mid-teardown inside peach_mhi_stop() */
	} else if (!strcmp(scenario, "quiesce_mid_teardown_mhi_freeze")) {
		fake_delay_divisor = 50u;
		freeze_in_mhi_stop = true;
		boot_args = "pcie=5 bt=2";
		hakios_pcie_init();
		EVENTUALLY(__atomic_load_n(&frozen_in_teardown, __ATOMIC_ACQUIRE), 3000,
		    "pcie_thread frozen mid-teardown in peach_mhi_stop()");
		usleep(10000);
		CHECK(wifi_stop_calls == 1u && wlfw_stop_calls == 1u && mhi_stop_calls == 1u,
		    "wifi_stop & wlfw_stop already ran before freeze in mhi_stop");
		CHECK(!__atomic_load_n(&peach_wifi_active, __ATOMIC_ACQUIRE) &&
		    __atomic_load_n(&peach_mhi_active, __ATOMIC_ACQUIRE),
		    "Wi-Fi already inactive, MHI still active");
		CHECK(__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE) &&
		    !__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE),
		    "pcie_hw_active still true while frozen mid-teardown");

		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(lock_at_return == 0u, "ZERO locks during recovery (%u)", lock_at_return);
		CHECK(wifi_quiesce_calls == 0u, "Wi-Fi already stopped cleanly, skipped nolock quiesce");
		CHECK(mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u && mhi_free_calls == 0u,
		    "recovery finished MHI EP + SMMU teardown lock-free");
		CHECK(mhi_quiesce_seq > 0u && perst_quiesce_low_seq > mhi_quiesce_seq &&
		    mhi_quiesce_smmu_seq > perst_quiesce_low_seq,
		    "strict recovery order: mhi_quiesce_ep(%u) < PERST#(%u) < smmu(%u)",
		    mhi_quiesce_seq, perst_quiesce_low_seq, mhi_quiesce_smmu_seq);
		CHECK(!(parf_regs[0x1b0u / 4] & (1u << 8)) &&
		    (model.io[102] & 2u) == 0u && (model.io[16] & 2u) == 0u &&
		    (gcc_collapse & 5u) == 5u && tcsr_clkref_val == 0u && sn4_zero_seq > 0u,
		    "LTSSM/PERST#/WLAN_EN/GDSC/TCSR/SN4 all quiesced cleanly");
		/* bt=2 coexistence rails still protected during mid-teardown recovery! */
		CHECK(rpmh_saw_write(0x41604u, 0u), "exclusive L8B_E0 dropped");
		CHECK(!rpmh_saw_write(0x40d04u, 0u) && !rpmh_saw_write(0x42204u, 0u) &&
		    !rpmh_saw_write(0x44c04u, 0u) && !rpmh_saw_write(0x40504u, 0u) &&
		    !rpmh_saw_write(0x46004u, 0u), "bt=2 shared rails preserved during recovery");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6h: CRITICAL RACE — pcie_thread frozen mid-teardown AFTER clocks/GDSCs/SN4 dropped */
	} else if (!strcmp(scenario, "quiesce_mid_teardown_post_clocks_freeze")) {
		fake_delay_divisor = 50u;
		freeze_after_sn4_zero = true;
		boot_args = "pcie=5";
		hakios_pcie_init();
		EVENTUALLY(__atomic_load_n(&frozen_in_teardown, __ATOMIC_ACQUIRE), 3000,
		    "pcie_thread frozen mid-teardown right after SN4 zero (clocks & GDSCs already off)");
		usleep(10000);
		CHECK(__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE) &&
		    !__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE),
		    "teardown still incomplete after post-clocks freeze");
		CHECK((gcc_collapse & 5u) == 5u && gcc_vote1 == 0u && sn4_zero_count == 1u,
		    "clocks dropped, GDSCs collapsed, SN4 zeroed once before freeze");
		CHECK((model.io[16] & 2u) != 0u && !rpmh_saw_write(0x41604u, 0u),
		    "WLAN_EN and exclusive rails still pending before recovery");

		in_return = true;
		hakios_pcie_quiesce();
		hakios_pcie_quiesce(); /* idempotent second call */
		in_return = false;
		CHECK(lock_at_return == 0u, "ZERO locks during post-clocks recovery (%u)", lock_at_return);
		CHECK(unclocked_mmio == 0u, "ZERO unclocked PARF/PHY/DBI/iATU/CFG0/BAR0 accesses (%u)", unclocked_mmio);
		CHECK(wifi_quiesce_calls == 0u && mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u,
		    "already-completed Wi-Fi/MHI/SMMU steps never double-executed (w=%u e=%u s=%u)",
		    wifi_quiesce_calls, mhi_quiesce_calls, mhi_quiesce_smmu_calls);
		CHECK(perst_quiesce_low_count == 1u && sn4_zero_count == 1u,
		    "PERST# low (%u) and SN4 zero (%u) executed exactly once",
		    perst_quiesce_low_count, sn4_zero_count);
		CHECK((model.io[16] & 2u) == 0u && model.cfg[103] == 0x3u && model.cfg[104] == 0x3u,
		    "remaining pin teardown completed by recovery");
		CHECK(rpmh_count_write(0x41604u, 0u) == 1u && rpmh_count_write(0x46004u, 0u) == 1u &&
		    rpmh_count_write(0x40504u, 0u) == 1u && rpmh_count_write(0x44c04u, 0u) == 1u &&
		    rpmh_count_write(0x42204u, 0u) == 1u && rpmh_count_write(0x40d04u, 0u) == 1u,
		    "remaining exclusive rails dropped exactly once");
		CHECK(__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE) &&
		    !__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE), "recovery finished teardown");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6i: responsive pcie_quiesce_req check cancels bring-up between MHI and WLFW/Wi-Fi */
	} else if (!strcmp(scenario, "pcie_stop_cancels_bringup")) {
		fake_delay_divisor = 50u;
		quiesce_req_ptr = &pcie_quiesce_req;
		cancel_in_mhi_start = true;
		boot_args = "pcie=5 pcie_keep=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie_thread exited cleanly on quiesce_req");
		CHECK(pcie_result == -30, "cancelled bring-up returned -30 (got %d)", pcie_result);
		CHECK(mhi_start_calls == 1u && wlfw_start_calls == 0u && wifi_start_calls == 0u,
		    "stopped before WLFW/Wi-Fi (mhi=%u wlfw=%u wifi=%u)",
		    mhi_start_calls, wlfw_start_calls, wifi_start_calls);
		CHECK(mhi_stop_calls == 1u && mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u &&
		    mhi_free_calls == 1u, "clean teardown rolled back MHI");
		CHECK(__atomic_load_n(&pcie_teardown_done, __ATOMIC_ACQUIRE) &&
		    !__atomic_load_n(&pcie_hw_active, __ATOMIC_ACQUIRE), "clean teardown completed");
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(lock_at_return == 0u && mhi_quiesce_calls == 1u && mhi_quiesce_smmu_calls == 1u,
		    "subsequent loader_return quiesce was a no-op");
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6j: Fix 3 — teardown skips CFG0 COMMAND RMW when link is NOT in L0 */
	} else if (!strcmp(scenario, "teardown_l0_guard_cfg0")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=2 pcie_keep=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=2 keep_up=1 finished");
		CHECK(pcie_result == 0, "pcie=2 keep_up=1 ok");
		/* Drop link out of L0 before teardown */
		fault_ltssm_timeout = true;
		dbi_regs[0x728u / 4] = 0x00u;
		dbi_regs[0x72cu / 4] = 0x00u;
		unsigned before_r = cfg0_reads, before_w = cfg0_writes;
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(cfg0_reads == before_r && cfg0_writes == before_w,
		    "CFG0 untouched when link is not L0 (r=%u->%u w=%u->%u)",
		    before_r, cfg0_reads, before_w, cfg0_writes);
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 6k: Fix 3 — teardown NEVER falls through to CFG0 when !dbi_base */
	} else if (!strcmp(scenario, "teardown_null_dbi_guard_cfg0")) {
		fake_delay_divisor = 50u;
		boot_args = "pcie=2 pcie_keep=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie=2 keep_up=1 finished");
		CHECK(pcie_result == 0, "pcie=2 keep_up=1 ok");
		dbi_base = 0;
		unsigned before_r = cfg0_reads, before_w = cfg0_writes;
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(cfg0_reads == before_r && cfg0_writes == before_w,
		    "CFG0 untouched when dbi_base == 0 (r=%u->%u w=%u->%u)",
		    before_r, cfg0_reads, before_w, cfg0_writes);
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 7a: pcie_stop=1..11 clean stop & rollback */
	} else if (!strncmp(scenario, "stop_", 5)) {
		unsigned n = (unsigned)atoi(scenario + 5);
		char args[64];

		fake_delay_divisor = 50u;
		snprintf(args, sizeof(args), "pcie=2 pcie_stop=%u", n);
		boot_args = args;
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "pcie_stop=%u finished", n);
		CHECK(pcie_result == 1, "pcie_stop=%u returned stopped (got %d)", n, pcie_result);
		CHECK(logged("pcie: quiesce complete"), "pcie_stop=%u quiesced cleanly", n);
		if (n < 2u) CHECK(sn4_first_vote_seq == 0u, "stop_1 never voted SN4");
		if (n < 3u) CHECK(gcc_writes == 0u, "stop_%u never wrote GCC", n);
		if (n < 5u) CHECK(parf_writes == 0u, "stop_%u never wrote PARF", n);
		if (n < 6u) CHECK(phy_writes_total == 0u, "stop_%u never wrote PHY", n);
		if (n < 8u) CHECK(!dbi_mapped && !atu_mapped, "stop_%u never mapped DBI/iATU", n);
		if (n < 10u) CHECK(!cfg0_mapped, "stop_%u never mapped CFG0", n);
		if (n < 11u) CHECK(!bar0_mapped, "stop_%u never mapped BAR0", n);
		CHECK((model.io[102] & 2u) == 0u && (model.io[16] & 2u) == 0u, "pins safe after stop_%u", n);
		check_shared_rails_never_violated();
		check_common_invariants();

	/* Test Group 7b: fault paths */
	} else if (!strcmp(scenario, "fault_phy_timeout")) {
		fake_delay_divisor = 200u;
		fault_phy_timeout = true;
		boot_args = "pcie=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 5000, "fault_phy_timeout finished");
		CHECK(pcie_result == -11, "PHY timeout returned -11 (got %d)", pcie_result);
		CHECK(logged("PHY PCS_STATUS1 timeout") && logged("quiesce complete"), "timeout & rollback logged");
		CHECK((gcc_collapse & 5u) == 5u && sn4_zero_seq > 0u, "rolled back GDSCs & SN4");
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "fault_ltssm_timeout")) {
		fake_delay_divisor = 200u;
		fault_ltssm_timeout = true;
		boot_args = "pcie=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 5000, "fault_ltssm_timeout finished");
		CHECK(pcie_result == -16, "LTSSM timeout returned -16 (got %d)", pcie_result);
		CHECK(logged("LTSSM TIMEOUT") && logged("quiesce complete"), "LTSSM timeout & rollback logged");
		CHECK(!cfg0_mapped && !bar0_mapped, "CFG0/BAR0 never mapped after LTSSM timeout");
		CHECK(!(parf_regs[0x1b0u / 4] & (1u << 8)) && (gcc_collapse & 5u) == 5u, "rolled back cleanly");
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "fault_crs_then_ok")) {
		fake_delay_divisor = 50u;
		crs_polls_left = 3u;
		boot_args = "pcie=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "fault_crs_then_ok finished");
		CHECK(pcie_result == 0, "CRS retries succeeded (rc=%d)", pcie_result);
		CHECK(crs_polls_left == 0u, "consumed all 3 CRS responses");
		CHECK(logged("endpoint 17cb:110e found (polls=4"), "retried past CRS to poll 4: %s", log_text);
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "fault_no_endpoint")) {
		fake_delay_divisor = 200u;
		fault_no_endpoint = true;
		boot_args = "pcie=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 5000, "fault_no_endpoint finished");
		CHECK(pcie_result == -19, "missing endpoint returned -19 (got %d)", pcie_result);
		CHECK(logged("endpoint enumeration failed") && logged("quiesce complete"), "missing endpoint rolled back");
		CHECK(!bar0_mapped, "BAR0 never mapped");
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "fault_bt_busy_wait")) {
		fake_delay_divisor = 50u;
		bt_busy_polls_left = 3u;
		boot_args = "pcie=2 bt=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "fault_bt_busy_wait finished");
		CHECK(pcie_result == 0, "waited for bt_uart then succeeded (rc=%d)", pcie_result);
		CHECK(bt_busy_checks >= 4u && logged("waiting for bt_uart") && logged("bt_uart finished"),
		    "waited on hakios_bt_uart_busy() before bring-up");
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "sn4_dynamic_scaling")) {
		/* Dynamic SN4 BCM scaling: active=1,000,000 kB/s, idle=50,000 kB/s (NEVER 0 while link up), ASPM L1 stays off */
		fake_delay_divisor = 50u;
		boot_args = "pcie=2 pcie_keep=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "sn4_dynamic_scaling bring-up finished");
		CHECK(pcie_result == 0, "bring-up ok (rc=%d)", pcie_result);
		CHECK(sn4_zero_seq == 0u && sn4_is_active, "SN4 starts active after bring-up");

		/* Expected BCM vote words for unit=530000, width=16, buswidth=8:
		 *   1,000,000 kB/s -> 3773 (0x0ebd) -> 0x63af4ebd
		 *      50,000 kB/s ->  188 (0x00bc) -> 0x602f00bc
		 */
		unsigned tx_before = rpmh_tx_count;
		hakios_pcie_sn4_set_active(true);
		CHECK(rpmh_tx_count == tx_before, "redundant sn4_set_active(true) sends zero RPMh votes");

		hakios_pcie_sn4_set_active(false);
		CHECK(rpmh_tx_count == tx_before + 1u && !sn4_is_active && sn4_zero_seq == 0u,
		    "sn4_set_active(false) voted non-zero idle floor (tx=%u->%u zero_seq=%u)",
		    tx_before, rpmh_tx_count, sn4_zero_seq);
		uint32_t idle_data = rpmh_tx[rpmh_tx_count - 1u].data[0];
		CHECK(rpmh_tx[rpmh_tx_count - 1u].addr[0] == 0x50020u &&
		    (idle_data & (1u << 29)) != 0u && idle_data != 0x40000000u &&
		    idle_data == (1u << 30 | 1u << 29 | 188u << 14 | 188u),
		    "SN4 idle vote is 50,000 kB/s (got %#x)", idle_data);

		/* Redundant idle call sends zero RPMh votes */
		hakios_pcie_sn4_set_active(false);
		CHECK(rpmh_tx_count == tx_before + 1u, "redundant sn4_set_active(false) sends zero RPMh votes");

		/* Raise back to active restores full negotiated Gen2x2 bandwidth (1,000,000 kB/s) */
		hakios_pcie_sn4_set_active(true);
		CHECK(rpmh_tx_count == tx_before + 2u && sn4_is_active,
		    "sn4_set_active(true) restored active SN4");
		uint32_t active_data = rpmh_tx[rpmh_tx_count - 1u].data[0];
		CHECK(active_data == (1u << 30 | 1u << 29 | 3773u << 14 | 3773u),
		    "SN4 active vote is 1,000,000 kB/s (got %#x)", active_data);

		/* Verify ASPM L1 remained disabled */
		CHECK((parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) != 0u,
		    "PARF_PM_CTRL_REQ_NOT_ENTR_L1 remained set (ASPM L1 untouched)");

		/* Quiesce zeros SN4 and blocks subsequent sn4_set_active() calls */
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(sn4_zero_seq > 0u, "quiesce zeroed SN4");
		unsigned tx_after_q = rpmh_tx_count;
		hakios_pcie_sn4_set_active(true);
		hakios_pcie_sn4_set_active(false);
		CHECK(rpmh_tx_count == tx_after_q, "sn4_set_active ignored after quiesce");
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "sn4_rejected_on_teardown")) {
		/* SN4 scaling votes must be rejected as soon as clean teardown or stop/quiesce starts. */
		fake_delay_divisor = 50u;
		boot_args = "pcie=2 pcie_keep=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "sn4_rejected_on_teardown bring-up finished");
		CHECK(pcie_result == 0, "bring-up ok (rc=%d)", pcie_result);
		CHECK(sn4_voted && sn4_is_active && sn4_zero_seq == 0u, "SN4 active after bring-up");

		/* Drop to idle floor before teardown starts */
		unsigned tx0 = rpmh_tx_count;
		hakios_pcie_sn4_set_active(false);
		CHECK(rpmh_tx_count == tx0 + 1u && !sn4_is_active, "idle floor vote succeeded before teardown");

		/* Clean teardown start (pcie_clean_teardown_claimed) rejects scaling even while sn4_voted is still true */
		__atomic_store_n(&pcie_clean_teardown_claimed, true, __ATOMIC_RELEASE);
		unsigned tx1 = rpmh_tx_count;
		hakios_pcie_sn4_set_active(true);
		CHECK(rpmh_tx_count == tx1 && !sn4_is_active,
		    "sn4_set_active rejected once clean teardown claimed (tx=%u->%u)", tx1, rpmh_tx_count);
		__atomic_store_n(&pcie_clean_teardown_claimed, false, __ATOMIC_RELEASE);

		/* Verify scaling still works before stop/teardown actually runs */
		hakios_pcie_sn4_set_active(true);
		CHECK(rpmh_tx_count == tx1 + 1u && sn4_is_active, "active vote works again before stop");

		/* Holding pcie_sn4_lock across hakios_pcie_stop() / teardown serializes stop against votes */
		hakios_pcie_stop();
		unsigned tx2 = rpmh_tx_count;
		hakios_pcie_sn4_set_active(false);
		CHECK(rpmh_tx_count == tx2 && sn4_is_active,
		    "sn4_set_active rejected once hakios_pcie_stop() sets pcie_quiesce_req (tx=%u->%u)",
		    tx2, rpmh_tx_count);

		/* Reset quiesce_req and race a concurrent SN4 toggling thread against clean teardown */
		__atomic_store_n(&pcie_quiesce_req, false, __ATOMIC_RELEASE);
		__atomic_store_n(&sn4_racer_stop, false, __ATOMIC_RELEASE);
		__atomic_store_n(&sn4_racer_iters, 0u, __ATOMIC_RELEASE);
		pthread_t racer;
		CHECK(pthread_create(&racer, NULL, sn4_racer_thread, NULL) == 0, "spawned SN4 racer thread");
		WAIT_FOR(__atomic_load_n(&sn4_racer_iters, __ATOMIC_ACQUIRE) >= 2u, 1000);
		pcie_teardown(false);
		__atomic_store_n(&sn4_racer_stop, true, __ATOMIC_RELEASE);
		pthread_join(racer, NULL);
		CHECK(sn4_zero_seq > 0u && !sn4_voted && !sn4_is_active,
		    "clean teardown zeroed SN4 (zero_seq=%u voted=%u active=%u)",
		    sn4_zero_seq, sn4_voted ? 1u : 0u, sn4_is_active ? 1u : 0u);
		unsigned tx_after = rpmh_tx_count;
		hakios_pcie_sn4_set_active(true);
		hakios_pcie_sn4_set_active(false);
		CHECK(rpmh_tx_count == tx_after, "sn4_set_active ignored after clean teardown");
		/* Confirm the last SN4 transaction in the log is the zero vote */
		uint32_t last_sn4_data = 0;
		for (unsigned i = 0; i < rpmh_tx_count; i++) {
			for (unsigned c = 0; c < rpmh_tx[i].count; c++) {
				if (rpmh_tx[i].addr[c] == 0x50020u) {
					last_sn4_data = rpmh_tx[i].data[c];
				}
			}
		}
		CHECK(last_sn4_data == 0x40000000u, "final SN4 RPMh transaction is zero vote (got %#x)", last_sn4_data);
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "aspm_l1_optin_and_quiesce")) {
		/* Opt-in pcie_aspm=1 enables L1-only on RC0 & EP, clears REQ_NOT_ENTR_L1, and quiesce restores L0 & LNKCTL. */
		fake_delay_divisor = 50u;
		dbi_regs[(0x70u + 0x0cu) / 4] = 0x00000c23u; /* RC0 advertises ASPM L0s+L1 (bit 11) */
		dbi_regs[(0x70u + 0x10u) / 4] = 0x00000040u; /* Common Clock Config bit preserved */
		cfg0_regs[(0x70u + 0x0cu) / 4] = 0x00000823u; /* EP advertises ASPM L1 (bit 11) */
		cfg0_regs[(0x70u + 0x10u) / 4] = 0x10220043u; /* Step 10 clears ASPM -> 0x40; then L1 enables 0x42 */
		boot_args = "pcie=2 pcie_keep=1 pcie_aspm=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "aspm_l1_optin_and_quiesce bring-up finished");
		CHECK(pcie_result == 0, "bring-up ok (rc=%d)", pcie_result);
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_ON, "pcie_aspm_state == PCIE_ASPM_ON");
		CHECK((dbi_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0042u,
		    "RC0 LNKCTL has ASPM L1-only (got %#x)", dbi_regs[(0x70u + 0x10u) / 4] & 0xffffu);
		CHECK((cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0042u,
		    "EP LNKCTL has ASPM L1-only (got %#x)", cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu);
		CHECK((parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) == 0u,
		    "PARF_PM_CTRL_REQ_NOT_ENTR_L1 cleared to allow L1");
		CHECK(logged("ASPM L1 enabled"), "ASPM L1 enable logged");

		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_QUIESCED,
		    "quiesce transitioned pcie_aspm_state to PCIE_ASPM_QUIESCED");
		CHECK((dbi_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u,
		    "quiesce restored RC0 LNKCTL (got %#x)", dbi_regs[(0x70u + 0x10u) / 4] & 0xffffu);
		CHECK((cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u,
		    "quiesce restored EP LNKCTL (got %#x)", cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu);
		CHECK((parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) != 0u,
		    "quiesce restored PARF_PM_CTRL_REQ_NOT_ENTR_L1");
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "aspm_l1_refused_without_cap")) {
		/* If either RC0 or EP lacks LINK_CAP ASPM L1 (bit 11), pcie_aspm=1 refuses safely. */
		fake_delay_divisor = 50u;
		dbi_regs[(0x70u + 0x0cu) / 4] = 0x00000c23u; /* RC0 has L1 */
		cfg0_regs[(0x70u + 0x0cu) / 4] = 0x00000423u; /* EP has L0s only, NO L1 */
		boot_args = "pcie=2 pcie_keep=1 pcie_aspm=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "aspm_l1_refused_without_cap bring-up finished");
		CHECK(pcie_result == 0, "bring-up ok (rc=%d)", pcie_result);
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_OFF,
		    "ASPM L1 stays PCIE_ASPM_OFF when EP lacks bit 11");
		CHECK((dbi_regs[(0x70u + 0x10u) / 4] & 0x3u) == 0u &&
		    (cfg0_regs[(0x70u + 0x10u) / 4] & 0x3u) == 0u,
		    "RC0 and EP ASPM remain off");
		CHECK((parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) != 0u,
		    "PARF_PM_CTRL_REQ_NOT_ENTR_L1 kept set");
		CHECK(logged("L1 unsupported"), "logged L1 unsupported reason");
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "aspm_l1_after_amss_clean_teardown")) {
		/* Full pcie=6 with pcie_aspm=1 enables L1 after AMSS/WLFW/Wi-Fi and restores cleanly on teardown. */
		fake_delay_divisor = 50u;
		dbi_regs[(0x70u + 0x0cu) / 4] = 0x00000823u;
		cfg0_regs[(0x70u + 0x0cu) / 4] = 0x00000823u;
		boot_args = "pcie=6 pcie_keep=0 pcie_aspm=1";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 4000, "aspm_l1_after_amss_clean_teardown finished");
		CHECK(pcie_result == 0 && mhi_start_calls == 1u && wlfw_start_calls == 1u && wifi_start_calls == 1u,
		    "full Wi-Fi bring-up completed before ASPM L1 (rc=%d)", pcie_result);
		CHECK(logged("ASPM L1 enabled") &&
		    __atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_QUIESCED,
		    "ASPM L1 enabled then cleanly disabled on teardown");
		CHECK((dbi_regs[(0x70u + 0x10u) / 4] & 0x3u) == 0u &&
		    (cfg0_regs[(0x70u + 0x10u) / 4] & 0x3u) == 0u &&
		    (parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) != 0u,
		    "clean teardown restored RC0/EP LNKCTL and PARF_PM_CTRL");
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "aspm_l1_enable_quiesce_race")) {
		/* Astra 6.3 #4 / Fix 2: atomic spinlock pcie_aspm_mmio_lock synchronizes pcie_aspm_enable() with teardown. */
		fake_delay_divisor = 50u;
		dbi_regs[(0x70u + 0x0cu) / 4] = 0x00000c23u;
		dbi_regs[(0x70u + 0x10u) / 4] = 0x00000040u;
		cfg0_regs[(0x70u + 0x0cu) / 4] = 0x00000823u;
		cfg0_regs[(0x70u + 0x10u) / 4] = 0x10220040u;
		boot_args = "pcie=2 pcie_keep=1 pcie_aspm=0";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "aspm_l1_enable_quiesce_race bring-up finished");
		CHECK(pcie_result == 0, "bring-up ok (rc=%d)", pcie_result);
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_OFF, "starts PCIE_ASPM_OFF");

		/* Case 1: clean disable (!leaving) transitions ON -> QUIESCED and restores L0 + LNKCTL,
		 * and blocks subsequent pcie_aspm_enable() with ZERO MMIO writes. */
		pcie_aspm_enable();
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_ON,
		    "pcie_aspm_enable() armed L1");
		pcie_aspm_disable_nolock(false);
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_QUIESCED &&
		    __atomic_load_n(&pcie_aspm_mmio_lock, __ATOMIC_ACQUIRE) == 0u,
		    "clean pcie_aspm_disable_nolock(false) transitioned to QUIESCED and released lock");
		CHECK((dbi_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u &&
		    (cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u &&
		    (parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) != 0u,
		    "clean disable restored RC0/EP LNKCTL and PARF_PM_CTRL");
		unsigned dbi_w = dbi_writes, cfg_w = cfg0_writes, parf_w = parf_writes;
		pcie_aspm_enable();
		CHECK(dbi_writes == dbi_w && cfg0_writes == cfg_w && parf_writes == parf_w &&
		    __atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_QUIESCED,
		    "pcie_aspm_enable() rejected after clean teardown start with zero MMIO writes");

		/* Case 2: reset ASPM state and simulate a halted CPU holding pcie_aspm_mmio_lock while
		 * in PCIE_ASPM_ENABLING -> leaving=true quiesce finishes via bounded spin, transitions
		 * to QUIESCED, and restores L0 + saved LNKCTL without deadlocking or hanging. */
		__atomic_store_n(&pcie_aspm_quiesce_req, false, __ATOMIC_RELEASE);
		__atomic_store_n(&pcie_aspm_state, PCIE_ASPM_ENABLING, __ATOMIC_RELEASE);
		saved_rc_lctl = 0x0040u;
		saved_ep_lctl = 0x0040u;
		__atomic_store_n(&pcie_aspm_lctl_saved, true, __ATOMIC_RELEASE);
		dbi_regs[(0x70u + 0x10u) / 4] = 0x0042u;
		cfg0_regs[(0x70u + 0x10u) / 4] = 0x0042u;
		parf_regs[PARF_PM_CTRL / 4] &= ~PARF_PM_CTRL_REQ_NOT_ENTR_L1;
		__atomic_store_n(&pcie_aspm_mmio_lock, 1u, __ATOMIC_RELEASE);

		/* Competing pcie_aspm_enable() sees state != OFF and aborts immediately with zero MMIO writes */
		dbi_w = dbi_writes; cfg_w = cfg0_writes; parf_w = parf_writes;
		pcie_aspm_enable();
		CHECK(dbi_writes == dbi_w && cfg0_writes == cfg_w && parf_writes == parf_w,
		    "concurrent pcie_aspm_enable() aborted with zero MMIO writes while ENABLING");

		/* Leaving quiesce breaks bounded 50 ms spin cleanly, transitions to QUIESCED, and restores L0 */
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		/* Clear simulated halted-CPU lock bit before post-quiesce late-enable check */
		__atomic_store_n(&pcie_aspm_mmio_lock, 0u, __ATOMIC_RELEASE);
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_QUIESCED,
		    "leaving quiesce ended in PCIE_ASPM_QUIESCED");
		CHECK((dbi_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u &&
		    (cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u &&
		    (parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) != 0u,
		    "leaving quiesce restored RC0/EP LNKCTL and PARF_PM_CTRL safely from halted-lock ENABLING");

		/* Case 3: late pcie_aspm_enable() after QUIESCED performs ZERO MMIO writes (no unclocked access) */
		dbi_w = dbi_writes; cfg_w = cfg0_writes; parf_w = parf_writes;
		pcie_aspm_enable();
		CHECK(dbi_writes == dbi_w && cfg0_writes == cfg_w && parf_writes == parf_w &&
		    unclocked_mmio == 0u,
		    "late pcie_aspm_enable() after quiesce performs zero MMIO writes");
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "aspm_l1_exit_allow_and_l1ss")) {
		/* Phase 3C: pcie_aspm=2 enables L1 + L1SS, pcie0_request_exit_l1/allow_l1 toggle PARF_PM_CTRL,
		 * and quiesce restores LNKCTL + L1SS_CTL1 in reverse order with zero post-quiesce MMIO. */
		fake_delay_divisor = 50u;
		dbi_regs[(0x70u + 0x0cu) / 4] = 0x00000c23u;
		dbi_regs[(0x70u + 0x10u) / 4] = 0x00000040u;
		cfg0_regs[(0x70u + 0x0cu) / 4] = 0x00000823u;
		cfg0_regs[(0x70u + 0x10u) / 4] = 0x10220040u;
		/* Extended cap chain: 0x100 (dummy ID 0x0001 -> next 0x160), 0x160 (L1SS 0x001e -> next 0). */
		dbi_regs[0x100u / 4] = (0x160u << 20) | (1u << 16) | 0x0001u;
		dbi_regs[0x160u / 4] = (1u << 16) | 0x001eu;
		dbi_regs[(0x160u + 0x04u) / 4] = 0x0000001fu; /* L1SS cap: PM+ASPM L1.1/L1.2 + supported */
		dbi_regs[(0x160u + 0x08u) / 4] = 0x00000000u; /* L1SS_CTL1 initially 0 */
		cfg0_regs[0x100u / 4] = (0x160u << 20) | (1u << 16) | 0x0001u;
		cfg0_regs[0x160u / 4] = (1u << 16) | 0x001eu;
		cfg0_regs[(0x160u + 0x04u) / 4] = 0x0000001fu;
		cfg0_regs[(0x160u + 0x08u) / 4] = 0x00000000u;
		boot_args = "pcie=2 pcie_keep=1 pcie_aspm=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 3000, "aspm_l1_exit_allow_and_l1ss bring-up finished");
		CHECK(pcie_result == 0, "bring-up ok (rc=%d)", pcie_result);
		CHECK(pcie0_aspm_mode() == 2u, "pcie0_aspm_mode() == 2 (got %u)", pcie0_aspm_mode());
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_ON,
		    "pcie_aspm_state == PCIE_ASPM_ON");
		CHECK((dbi_regs[(0x160u + 0x08u) / 4] & 0x0fu) == 0x0cu &&
		    (cfg0_regs[(0x160u + 0x08u) / 4] & 0x0fu) == 0x0cu,
		    "RC0 and EP L1SS_CTL1 enabled ASPM L1.1/L1.2 (rc=%#x ep=%#x)",
		    dbi_regs[(0x160u + 0x08u) / 4], cfg0_regs[(0x160u + 0x08u) / 4]);
		CHECK((parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) == 0u,
		    "L1 allowed after pcie_aspm=2 bring-up");

		/* Simulate link entering L1_IDLE (0x14), then request exit L1 -> sets REQ_NOT_ENTR_L1 and returns L0 */
		dbi_regs[0x728u / 4] = 0x14u;
		CHECK(pcie0_request_exit_l1(), "pcie0_request_exit_l1() succeeded");
		CHECK((parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) != 0u,
		    "pcie0_request_exit_l1() set PARF_PM_CTRL_REQ_NOT_ENTR_L1");
		CHECK((dbi_regs[0x728u / 4] & 0x1fu) == 0x11u, "link returned to L0 (0x11)");

		/* Asymmetric CLKPM (EP has CLKPM bit 18, RC does not) must NOT asymmetrically set CLKREQ_EN */
		CHECK((dbi_regs[(0x70u + 0x10u) / 4] & (1u << 8)) == 0u &&
		    (cfg0_regs[(0x70u + 0x10u) / 4] & (1u << 8)) == 0u,
		    "CLKREQ_EN not enabled asymmetrically when RC lacks CLKPM");

		/* Allow L1 again clears PARF_PM_CTRL_REQ_NOT_ENTR_L1 */
		pcie0_allow_l1();
		CHECK((parf_regs[PARF_PM_CTRL / 4] & PARF_PM_CTRL_REQ_NOT_ENTR_L1) == 0u,
		    "pcie0_allow_l1() cleared PARF_PM_CTRL_REQ_NOT_ENTR_L1");

		/* Quiesce restores L0, LNKCTL, and L1SS_CTL1 cleanly */
		in_return = true;
		hakios_pcie_quiesce();
		in_return = false;
		CHECK(__atomic_load_n(&pcie_aspm_state, __ATOMIC_ACQUIRE) == PCIE_ASPM_QUIESCED,
		    "quiesce moved state to PCIE_ASPM_QUIESCED");
		CHECK((dbi_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u &&
		    (cfg0_regs[(0x70u + 0x10u) / 4] & 0xffffu) == 0x0040u,
		    "quiesce restored RC0/EP LNKCTL");
		CHECK((dbi_regs[(0x160u + 0x08u) / 4] & 0x0fu) == 0u &&
		    (cfg0_regs[(0x160u + 0x08u) / 4] & 0x0fu) == 0u,
		    "quiesce restored RC0/EP L1SS_CTL1 (rc=%#x ep=%#x)",
		    dbi_regs[(0x160u + 0x08u) / 4], cfg0_regs[(0x160u + 0x08u) / 4]);

		/* Post-quiesce calls to pcie0_request_exit_l1/pcie0_allow_l1 perform ZERO unclocked MMIO */
		unsigned parf_w0 = parf_writes;
		CHECK(!pcie0_request_exit_l1(), "post-quiesce pcie0_request_exit_l1() returns false");
		pcie0_allow_l1();
		CHECK(parf_writes == parf_w0 && unclocked_mmio == 0u,
		    "post-quiesce L1 helpers perform zero MMIO (parf=%u->%u unclocked=%u)",
		    parf_w0, parf_writes, unclocked_mmio);
		check_shared_rails_never_violated();
		check_common_invariants();

	} else if (!strcmp(scenario, "fault_bt_busy_timeout")) {
		fake_delay_divisor = 200u;
		bt_busy_forever = true;
		boot_args = "pcie=2 bt=2";
		hakios_pcie_init();
		EVENTUALLY(pcie_done, 5000, "fault_bt_busy_timeout finished");
		CHECK(pcie_result == -102, "bt_uart timeout returned -102 (got %d)", pcie_result);
		CHECK(logged("bt_uart still busy"), "bt_uart timeout logged");
		CHECK(rpmh_tx_count == 0u && model.writes == 0u && gcc_writes == 0u,
		    "zero hardware writes when bt_uart stays busy");
		check_common_invariants();

	} else {
		fprintf(stderr, "unknown scenario: %s\n", scenario);
		return 1;
	}

	fprintf(stderr, "%-24s %s\n", scenario, failures ? "FAILED" : "ok");
	return failures ? 1 : 0;
}
