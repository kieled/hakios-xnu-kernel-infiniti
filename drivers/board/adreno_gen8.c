/*
 * Gen8 Adreno GPU (Adreno 840v2 / SM8850) support: GMU offset translation, OOB/IFPC/keepalive
 * helpers, hardware bring-up steps, LLCC activation, unified MBN zap authentication, 3D core
 * register initialization and pwrup_reglist patching, clean GMU power-off, runtime single-ring
 * BR/BV submission, 2-ring hardware preemption, and crash/hang diagnostics.
 *
 * Gen8 boot-args read in this module:
 *   gpu_hub_mhz=MHZ    SM8850 gpu_cc_hub_clk_src rate: 150, 200, 300 (default), or 400 MHz
 *   gpu_llcc=1         activate SM8850 LLCC slices and program GBIF SCACHE_CNTL (default 0)
 *   gpu_llcc_scid=N    LLCC slice ID for GPU (default 9 = LLCC_GPU)
 *   gpu_llcc_htw_scid=N  LLCC slice ID for GPU HTW (default 11 = LLCC_GPUHTW)
 *   gpu_gov=1          enable Gen8 GPU DVFS governor between default_speed and active ceiling (default 1; 0: fixed)
 *   gpu_ifpc=1         enable Gen8 GMU Inter-Frame Power Collapse (IFPC) via HFI_FEATURE_CTRL (default 0)
 *   adreno_speed=N     step 17 asks the GMU for the 3D core's Nth speed (with DVFS on, caps the active ceiling)
 *   adreno_protect=0   leave Gen8 CP register protection off (default 1: enabled)
 *   adreno_blind=1     step 20 starts Gen8 SQE with its microcode nowhere to verify SMMU fault reporting
 *   gpu8_preempt_ib=1  emit mid-submission IB1LIST preemption markers (default 0: yield at end of submission)
 *   gpu8_preempt_post=1  enable perfctr SRAM clear postamble on Gen8 ring switches (default 1)
 */
#include "adreno_internal.h"

/* ---- Gen8 GMU checked helpers, OOB, IFPC keepalive, aperture, fenced writes ------------------------ */

/*
 * Boot-arg gpu_ifpc=1 (default 0 on Gen8): enable Gen8 GMU Inter-Frame Power Collapse (IFPC)
 * via HFI_FEATURE_CTRL before HFI_CORE_FW_START (matching msm_kgsl.ko:gen8_hfi_start) and
 * release OOB_BOOT_SLUMBER after the boot self-test.
 * 0 keeps GX powered continuously while the GPU is kept.
 */
uint32_t gpu_ifpc;
bool gen8_boot_slumber_held;
static LCK_GRP_DECLARE(g8_keepalive_lock_group, "hakios-adreno-keepalive");
static LCK_MTX_DECLARE(g8_keepalive_lock, &g8_keepalive_lock_group);
static uint32_t g8_gx_keepalive_refs;

uint32_t gen8_cpr_rev;
uint32_t gen8_slice_mask = 0x7u, gen8_first_slice, gen8_gmem_bytes;
static uint32_t gen8_saved_gen9;
uint32_t gen8_active_perf_idx = 3u, gen8_active_bw_vote = 0xffff0001u;
static bool gen8_gcc_cfg_ahb_ours, gen8_gcc_ahb_ours;
bool gen8_smmu_unsafe;                  /* set when gen8_gmu_power_off() preserved SMMU to avoid a bus hang */

/* Translate a unified GPU-relative Gen8 word offset into a byte offset inside the mapped `gmu` block. */
bool
g8_gmu_off(uint32_t word, uint32_t *byte_off)
{
	uint64_t byte_pos, delta, rel;

	if (adreno_gmu.phys < adreno_gpu.phys || adreno_gmu.size < 4u) {
		return false;
	}
	byte_pos = (uint64_t)word * 4u;
	delta = (uint64_t)(adreno_gmu.phys - adreno_gpu.phys);
	if (byte_pos < delta) {
		return false;
	}
	rel = byte_pos - delta;
	if (rel + 4u > adreno_gmu.size) {
		return false;
	}
	*byte_off = (uint32_t)rel;
	return true;
}

uint32_t
g8_gmu_rd(uint32_t word)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		printf("adreno: %u: g8_gmu_rd out of bounds word %#x\n", adreno_step, word);
		return 0;
	}
	adreno_need(&adreno_gmu);
	return rd(adreno_gmu.base + off);
}

void
g8_gmu_wr(uint32_t word, uint32_t value)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		printf("adreno: %u: g8_gmu_wr out of bounds word %#x\n", adreno_step, word);
		return;
	}
	adreno_need(&adreno_gmu);
	wr(adreno_gmu.base + off, value);
}

uint32_t
g8_gmu_get(const char *name, uint32_t word)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		printf("adreno: %u: g8_gmu_get out of bounds %s (%#x)\n", adreno_step, name, word);
		return 0;
	}
	return adreno_get(&adreno_gmu, name, off);
}

void
g8_gmu_put(const char *name, uint32_t word, uint32_t value)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		printf("adreno: %u: g8_gmu_put out of bounds %s (%#x)\n", adreno_step, name, word);
		return;
	}
	adreno_put(&adreno_gmu, name, off, value);
}

bool
g8_gmu_wait(uint32_t word, uint32_t mask, uint32_t value, uint32_t ms)
{
	uint32_t off = 0;

	if (!g8_gmu_off(word, &off)) {
		return false;
	}
	adreno_need(&adreno_gmu);
	return adreno_wait_for(&adreno_gmu, off, mask, value, ms);
}

bool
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

void
g8_oob_clear(unsigned type)
{
	uint32_t clr_bit = g8_oob_clr_bit(type);

	if (clr_bit != 0) {
		g8_gmu_put("host2gmu_intr_set (oob clr)", G8_GMU_HOST2GMU_INTR_SET_W, clr_bit);
	}
}

bool
g8_gx_is_on(void)
{
	return (g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W) & 3u) == 0;
}

/*
 * Matches msm_kgsl.ko:gen8_gmu_wait_for_active_transition (0x59824-0x598c8):
 * poll (RPMH_POWER_STATE & 0xf) == GPU_HW_ACTIVE (0) for up to 100 ms.
 */
bool
g8_wait_for_active_transition(void)
{
	return g8_gmu_wait(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE, G8_GMU_PWR_STATE_MASK,
	    G8_GMU_PWR_STATE_ACTIVE, 100);
}

void
g8_aperture(uint32_t slice, uint32_t pipe)
{
	adreno_need(&adreno_gpu);
	wr(adreno_gpu.base + 4u * G8_CP_APERTURE_CNTL_HOST, GEN8_APERTURE(slice, pipe));
	hakios_barrier();
}

void
g8_aperture_default(void)
{
	g8_aperture(gen8_first_slice, 0);
}

bool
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

void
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
bool
g8_fenced_write(uint32_t gpu_word_reg, uint32_t value, uint32_t fence_mask)
{
	uint32_t status = 0;

	adreno_need(&adreno_gpu);
	wr(adreno_gpu.base + 4u * gpu_word_reg, value);
	for (int i = 0; i < 200; i++) {
		hakios_barrier();
		status = g8_gmu_rd(G8_GMU_AHB_FENCE_STATUS_W);
		if ((status & fence_mask) == 0) {
			return true;
		}
		spin_us(10);
		wr(adreno_gpu.base + 4u * gpu_word_reg, value);
	}
	printf("adreno: %u: fenced write %#x = %#x blocked (ahb_fence_status %#x, fence_ctrl %#x, pwr_state %#x, pwr_clk %#x)\n",
	    adreno_step, gpu_word_reg, value, status, g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W),
	    g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE), g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W));
	return false;
}

/* ---- Gen8 bring-up steps 1..10 --------------------------------------------------------------------- */

bool
gen8_step_outside(void)
{
	adreno_get(&adreno_gcc, "gpu_cfg_ahb", G8_GCC_GPU_CFG_AHB_CBCR);
	adreno_get(&adreno_gcc, "qmip_gpu_ahb", G8_GCC_QMIP_GPU_AHB_CBCR);
	adreno_get(&adreno_gcc, "gpu_gemnoc_gfx", G8_GCC_GPU_GEMNOC_GFX_CBCR);
	adreno_announce("look up the Gen8 GPU's supply rails and BCMs in the command database");
	adreno_show_rpmh_resource("gfx.lvl");
	adreno_show_rpmh_resource("gmxc.lvl");
	adreno_show_rpmh_resource("cx.lvl");
	adreno_show_rpmh_resource("mx.lvl");
	adreno_show_rpmh_resource("SH0");
	adreno_show_rpmh_resource("MC0");
	adreno_show_rpmh_resource("ACV");
	adreno_show_rpmh_resource("CN0");
	return true;
}

/* SM8850 qcom,canoe-qfprom (nvmem_qfprom.ko: qfprom_reg_read) requires 32-bit aligned readl(); ldrb faults into 900E. */
bool
g8_qfprom_u16(const char *name, uint32_t offset, uint32_t *out)
{
	uint32_t aligned = offset & ~3u;
	uint32_t shift = (offset & 3u) * 8u;
	uint32_t span = (offset & 3u) == 3u ? 8u : 4u;
	uint32_t lo;

	if (aligned > adreno_qfprom.size || adreno_qfprom.size - aligned < span) {
		printf("adreno: %u: qfprom %s offset %#x out of range (%#x)\n", adreno_step, name, offset, adreno_qfprom.size);
		return false;
	}
	lo = adreno_get(&adreno_qfprom, name, aligned);
	if ((offset & 3u) == 3u) {
		uint32_t hi = adreno_get(&adreno_qfprom, name, aligned + 4u);

		*out = ((lo >> 24) & 0xffu) | ((hi & 0xffu) << 8);
		return true;
	}
	*out = (lo >> shift) & 0xffffu;
	return true;
}

bool
gen8_step_fuses(void)
{
	uint32_t bin = 0;

	adreno_announce("read the Gen8 GPU's QFPROM speed bin and CPR revision fuses (32-bit aligned)");
	if (!g8_qfprom_u16("speed bin", adreno_gpu_profile ? adreno_gpu_profile->speed_fuse : 0x1e9, &bin)) {
		return false;
	}
	adreno_speed_bin = (bin >> 3) & 0x1ffu;
	if (adreno_gpu_profile->cpr_fuse != 0) {
		uint32_t cpr = 0;

		if (!g8_qfprom_u16("cpr_rev", adreno_gpu_profile->cpr_fuse, &cpr)) {
			return false;
		}
		gen8_cpr_rev = (cpr >> 6) & 0xfu;
	} else {
		gen8_cpr_rev = 0;
	}
	printf("adreno: %u: Gen8 speed bin %#x (%u): %s; cpr_rev %u\n", adreno_step, adreno_speed_bin, adreno_speed_bin,
	    adreno_gpu_profile->model, gen8_cpr_rev);
	return true;
}

static bool
g8_gcc_cbcr_enable(const char *name, uint32_t cbcr, bool *ours)
{
	uint32_t v;

	adreno_need(&adreno_gcc);
	*ours = *ours || !(rd(adreno_gcc.base + cbcr) & CBCR_ENABLE);
	v = adreno_set(&adreno_gcc, name, cbcr, CBCR_ENABLE);
	if ((v & CBCR_OFF) && !(v & CBCR_HWCG) && !adreno_wait_for(&adreno_gcc, cbcr, CBCR_OFF, 0, 10)) {
		printf("adreno: %u: %s stays off (%#x): SM8850 gpucc would not answer\n", adreno_step, name,
		    rd(adreno_gcc.base + cbcr));
		return false;
	}
	if (v & CBCR_HWCG) {
		sleep_us(10);
		if (!(rd(adreno_gcc.base + cbcr) & CBCR_ENABLE)) {
			return false;
		}
	}
	return true;
}

bool
gen8_step_gpucc(void)
{
	adreno_announce("enable gcc_gpu_cfg_ahb_clk (0x71004) and gcc_qmip_gpu_ahb_clk (0x71008) so SM8850 gpucc answers");
	if (!g8_gcc_cbcr_enable("gpu_cfg_ahb", G8_GCC_GPU_CFG_AHB_CBCR, &gen8_gcc_cfg_ahb_ours) ||
	    !g8_gcc_cbcr_enable("qmip_gpu_ahb", G8_GCC_QMIP_GPU_AHB_CBCR, &gen8_gcc_ahb_ours)) {
		return false;
	}
	adreno_announce("read the SM8850 GPU clock controller as the boot loader left it");
	adreno_get(&adreno_gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR);
	adreno_get(&adreno_gpucc, "cx_hw_ctrl", G8_GPUCC_CX_HW_CTRL);
	adreno_get(&adreno_gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE);
	adreno_get(&adreno_gpucc, "pll0 opmode", G8_GPUCC_PLL0_OPMODE);
	adreno_get(&adreno_gpucc, "pll0 l_val", G8_GPUCC_PLL0_L_VAL);
	adreno_get(&adreno_gpucc, "gmu_clk_src cmd", G8_GPUCC_GMU_RCGR);
	adreno_get(&adreno_gpucc, "gmu_clk_src cfg", G8_GPUCC_GMU_RCGR + 4);
	adreno_get(&adreno_gpucc, "hub_clk_src cmd", G8_GPUCC_HUB_RCGR);
	adreno_get(&adreno_gpucc, "hub_clk_src cfg", G8_GPUCC_HUB_RCGR + 4);
	adreno_get(&adreno_gpucc, "rscc_xo_aon", G8_GPUCC_RSCC_XO_AON_CBCR);
	adreno_get(&adreno_gpucc, "cxo_aon", G8_GPUCC_CXO_AON_CBCR);
	adreno_get(&adreno_gpucc, "rscc_hub_aon", G8_GPUCC_RSCC_HUB_AON_CBCR);
	adreno_get(&adreno_gpucc, "ahb", G8_GPUCC_AHB_CBCR);
	adreno_get(&adreno_gpucc, "cx_gmu", G8_GPUCC_CX_GMU_CBCR);
	adreno_get(&adreno_gpucc, "cxo", G8_GPUCC_CXO_CBCR);
	adreno_get(&adreno_gpucc, "hub_cx_int", G8_GPUCC_HUB_CX_INT_CBCR);
	adreno_get(&adreno_gpucc, "memnoc_gfx", G8_GPUCC_MEMNOC_GFX_CBCR);
	adreno_get(&adreno_gpucc, "hub_aon", G8_GPUCC_HUB_AON_CBCR);
	adreno_get(&adreno_gpucc, "smmu vote", G8_GPUCC_SMMU_VOTE_CBCR);
	return true;
}

/* Configure and lock SM8850 gpu_cc_pll0 (Taycan Eko T: 950 MHz VCO -> OUT_EVEN 475 MHz) if not already locked. */
static bool
gen8_pll0_up(void)
{
	uint32_t mode = adreno_get(&adreno_gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE);
	uint32_t opmode = adreno_get(&adreno_gpucc, "pll0 opmode", G8_GPUCC_PLL0_OPMODE);

	if ((mode & (1u << 31)) && (mode & 1u) && (opmode & 1u)) {
		adreno_set(&adreno_gpucc, "pll0 user_ctl", G8_GPUCC_PLL0_USER_CTL, 0x3u);
		return true;
	}
	adreno_put(&adreno_gpucc, "pll0 l_val", G8_GPUCC_PLL0_L_VAL, (0x48u << 16) | 0x31u);
	adreno_put(&adreno_gpucc, "pll0 alpha_val", G8_GPUCC_PLL0_ALPHA_VAL, 0x7aaau);
	adreno_put(&adreno_gpucc, "pll0 config_ctl", G8_GPUCC_PLL0_CONFIG_CTL, 0x25c400e7u);
	adreno_put(&adreno_gpucc, "pll0 config_ctl_u", G8_GPUCC_PLL0_CONFIG_CTL_U, 0x0a8062e0u);
	adreno_put(&adreno_gpucc, "pll0 config_ctl_u1", G8_GPUCC_PLL0_CONFIG_CTL_U1, 0xf51dea20u);
	adreno_put(&adreno_gpucc, "pll0 user_ctl", G8_GPUCC_PLL0_USER_CTL, 0x00000408u);
	adreno_put(&adreno_gpucc, "pll0 user_ctl_u", G8_GPUCC_PLL0_USER_CTL_U, 0x00000002u);
	adreno_put(&adreno_gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE, mode & ~1u);
	adreno_put(&adreno_gpucc, "pll0 opmode", G8_GPUCC_PLL0_OPMODE, 0);
	adreno_put(&adreno_gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE, (mode & ~1u) | (1u << 2));
	adreno_put(&adreno_gpucc, "pll0 opmode", G8_GPUCC_PLL0_OPMODE, 1);
	if (!adreno_wait_for(&adreno_gpucc, G8_GPUCC_PLL0_MODE, 1u << 31, 1u << 31, 10)) {
		printf("adreno: %u: SM8850 gpu_cc_pll0 did not lock (mode %#x)\n", adreno_step,
		    rd(adreno_gpucc.base + G8_GPUCC_PLL0_MODE));
		return false;
	}
	adreno_set(&adreno_gpucc, "pll0 user_ctl", G8_GPUCC_PLL0_USER_CTL, 0x7u);
	adreno_set(&adreno_gpucc, "pll0 mode", G8_GPUCC_PLL0_MODE, 1u);
	return true;
}

static void
gen8_update_slices(void)
{
	uint32_t raw = adreno_get(&adreno_cx_misc, "slice_enable_final", G8_CX_MISC_SLICE_ENABLE);
	uint32_t mask = raw & 0xfu;
	uint32_t slices;

	gen8_slice_mask = mask != 0 ? mask : 0x7u;
	gen8_first_slice = (uint32_t)__builtin_ctz(gen8_slice_mask);
	slices = (uint32_t)__builtin_popcount(gen8_slice_mask);
	if (slices > 3u) {
		slices = 3u;
	}
	gen8_gmem_bytes = adreno_gpu_profile != NULL ? (adreno_gpu_profile->gmem_bytes / 3u) * slices : 0;
	printf("adreno: %u: Gen8 slices mask %#x (first %u, count %u -> GMEM %#x bytes)\n", adreno_step, gen8_slice_mask,
	    gen8_first_slice, slices, gen8_gmem_bytes);
}

bool
gen8_step_clocks(void)
{
	adreno_announce("enable SM8850 GCC GPU clocks, GPUCC AON CBCRs, Taycan Eko T PLL0 (475 MHz), RCGs and branches");
	adreno_gcc_ours.pll_vote = adreno_gcc_ours.pll_vote || !(rd(adreno_gcc.base + GCC_PLL_VOTE) & GCC_PLL_VOTE_GPU_DIV);
	adreno_gcc_ours.memnoc = adreno_gcc_ours.memnoc || !(rd(adreno_gcc.base + G8_GCC_GPU_GEMNOC_GFX_CBCR) & CBCR_ENABLE);
	adreno_set(&adreno_gcc, "pll votes", GCC_PLL_VOTE, GCC_PLL_VOTE_GPU_DIV);
	if (!adreno_clock_on(&adreno_gcc, "gpu_gemnoc_gfx", G8_GCC_GPU_GEMNOC_GFX_CBCR, false)) {
		return false;
	}
	if (!adreno_clock_on(&adreno_gpucc, "rscc_xo_aon", G8_GPUCC_RSCC_XO_AON_CBCR, false) ||
	    !adreno_clock_on(&adreno_gpucc, "cxo_aon", G8_GPUCC_CXO_AON_CBCR, false) ||
	    !adreno_clock_on(&adreno_gpucc, "rscc_hub_aon", G8_GPUCC_RSCC_HUB_AON_CBCR, false)) {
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
		adreno_gcc_ours.pll_main_vote = adreno_gcc_ours.pll_main_vote ||
		    !(rd(adreno_gcc.base + GCC_PLL_VOTE) & GCC_PLL_VOTE_GPU_MAIN);
		adreno_set(&adreno_gcc, "pll main vote", GCC_PLL_VOTE, GCC_PLL_VOTE_GPU_MAIN);
	}
	if (!adreno_clock_source("gmu_clk_src", G8_GPUCC_GMU_RCGR, (2u << 8) | 1u)) {
		return false;
	}
	if (!adreno_clock_source("hub_clk_src", G8_GPUCC_HUB_RCGR, hub_cfg)) {
		if (hub_mhz != 150u) {
			printf("adreno: %u: hub_clk_src %u MHz failed; falling back to 150 MHz\n", adreno_step, hub_mhz);
			if (!adreno_clock_source("hub_clk_src", G8_GPUCC_HUB_RCGR, RCG_GPLL0_DIV(4))) {
				return false;
			}
			hub_mhz = 150u;
		} else {
			return false;
		}
	}
	printf("adreno: %u: SM8850 GPUCC hub_clk_src set to %u MHz\n", adreno_step, hub_mhz);
	if (!adreno_clock_on(&adreno_gpucc, "ahb", G8_GPUCC_AHB_CBCR, false) ||
	    !adreno_clock_on(&adreno_gpucc, "cxo", G8_GPUCC_CXO_CBCR, true) ||
	    !adreno_clock_on(&adreno_gpucc, "hub_aon", G8_GPUCC_HUB_AON_CBCR, true) ||
	    !adreno_clock_on(&adreno_gpucc, "hub_cx_int", G8_GPUCC_HUB_CX_INT_CBCR, true) ||
	    !adreno_clock_on(&adreno_gpucc, "memnoc_gfx", G8_GPUCC_MEMNOC_GFX_CBCR, false) ||
	    !adreno_clock_on(&adreno_gpucc, "cx_gmu", G8_GPUCC_CX_GMU_CBCR, true) ||
	    !adreno_clock_on(&adreno_gpucc, "smmu vote", G8_GPUCC_SMMU_VOTE_CBCR, true)) {
		return false;
	}
	gen8_update_slices();
	return true;
}

/*
 * SM8850 (kaanapali) LLCC broadcast registers (verified from OnePlus 15 dumps/phone.dts
 * cache-controller@34800000 and /proc/iomem: broadcast_or=0x34800000, broadcast_and=0x34c00000).
 * Gen8 (A8XX) GBIF SCACHE_CNTL uses 6-bit SCID fields (ported from defixoff/hakios-onyx / Linux
 * a8xx_llc_activate). Strictly opt-in via boot-arg gpu_llcc=1 (default 0); SCIDs overridable via
 * gpu_llcc_scid (default 9 = LLCC_GPU) and gpu_llcc_htw_scid (default 11 = LLCC_GPUHTW).
 */
struct block g8_llcc_or  = { "llcc_or",  0x34800000u, 0x20000u };
struct block g8_llcc_and = { "llcc_and", 0x34c00000u, 0x20000u };
#define LLCC_TRP_ACT_CTRLn(n)           ((n) * 0x1000u)
#define LLCC_TRP_STATUSn(n)             (4u + (n) * 0x1000u)
#define LLCC_ACT_CTRL_ACT_TRIG          (1u << 0)
#define LLCC_ACT_CTRL_OPCODE_ACTIVATE   (1u << 1)
#define LLCC_STATUS_ACT_COMPLETE        (1u << 0)
#define LLCC_SCID_MAX                   31u
bool gen8_llcc_active;
bool gen8_scache_saved;
static uint32_t gen8_saved_scache_cntl0;
static uint32_t gen8_saved_scache_cntl1;

static bool
gen8_llcc_activate_slice(uint32_t scid)
{
	uint32_t st;

	if (scid > LLCC_SCID_MAX) {
		return false;
	}
	adreno_need(&g8_llcc_or);
	adreno_need(&g8_llcc_and);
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

void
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

		adreno_need(&adreno_gbif);
		if (!gen8_scache_saved && adreno_gbif.base != 0) {
			gen8_saved_scache_cntl0 = rd(adreno_gbif.base + GBIF_SCACHE_CNTL0);
			gen8_saved_scache_cntl1 = rd(adreno_gbif.base + GBIF_SCACHE_CNTL1);
			gen8_scache_saved = true;
		}
		adreno_put(&adreno_gbif, "scache_cntl1", GBIF_SCACHE_CNTL1, cntl1);
		adreno_put(&adreno_gbif, "scache_cntl0", GBIF_SCACHE_CNTL0, cntl0);
		gen8_llcc_active = true;
		printf("adreno: Gen8 LLCC activated (gpu_scid=%u ok=%u, htw_scid=%u ok=%u, scache_cntl0=%#x scache_cntl1=%#x)\n",
		    gpu_scid, gpu_ok ? 1u : 0u, htw_scid, htw_ok ? 1u : 0u, cntl0, cntl1);
	} else {
		printf("adreno: Gen8 LLCC activation failed (gpu_scid=%u htw_scid=%u); leaving GBIF scache off\n",
		    gpu_scid, htw_scid);
	}
}

void
gen8_llcc_teardown(void)
{
	if (gen8_llcc_active && adreno_gbif.base != 0) {
		if (gen8_scache_saved) {
			wr(adreno_gbif.base + GBIF_SCACHE_CNTL0, gen8_saved_scache_cntl0);
			wr(adreno_gbif.base + GBIF_SCACHE_CNTL1, gen8_saved_scache_cntl1);
			gen8_scache_saved = false;
		}
		gen8_llcc_active = false;
	}
}

bool
gen8_step_first_words(void)
{
	uint64_t start, nanos;
	uint32_t before, hz;

	adreno_announce("read Gen8 GMU CX/AO registers, always-on counter (0x1f840), GBIF and slice mask");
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
	printf("adreno: %u: Gen8 always-on counter runs at %u Hz\n", adreno_step, hz);
	adreno_get(&adreno_gbif, "cx_config", 0);
	adreno_get(&adreno_gbif, "halt", GBIF_HALT);
	adreno_get(&adreno_gbif, "halt_ack", GBIF_HALT_ACK);
	gen8_update_slices();
	return true;
}

bool
gen8_step_rscc(void)
{
	adreno_get(&adreno_rscc, "rsc_status0_drv0", G8_RSCC_STATUS0_DRV0);
	adreno_get(&adreno_rscc, "seq_busy_drv0", G8_RSCC_SEQ_BUSY_DRV0);
	adreno_get(&adreno_rscc, "tcs0_drv0_status", G8_RSCC_TCS_STATUS(0));
	g8_gmu_get("rscc_control_ack", G8_GMU_RSCC_CONTROL_ACK_W);
	return true;
}

bool
gen8_step_gmu_memory(void)
{
	static const uint32_t pattern[2] = { 0x600d0001, 0x0a110002 };
	uint32_t was[2], back[2], dtcm_off = 0;

	adreno_announce("hold the Gen8 GMU processor in reset, write two words into DTCM (word 0x1c400), read them back");
	if ((g8_gmu_get("cm3_fw_init_result", G8_GMU_CM3_FW_INIT_RESULT_W) & 0x1ffu) == 0x100u) {
		printf("adreno: %u: firmware is running in the Gen8 GMU: leaving its memory alone\n", adreno_step);
		return false;
	}
	if (!g8_gmu_off(G8_GMU_DTCM_WORD, &dtcm_off)) {
		return false;
	}
	g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 1);
	g8_gmu_get("cm3_sysreset", G8_GMU_CM3_SYSRESET_W);
	for (int i = 0; i < 2; i++) {
		was[i] = adreno_get(&adreno_gmu, "dtcm", dtcm_off + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		adreno_put(&adreno_gmu, "dtcm", dtcm_off + 4 * i, pattern[i]);
	}
	for (int i = 0; i < 2; i++) {
		back[i] = adreno_get(&adreno_gmu, "dtcm", dtcm_off + 4 * i);
	}
	for (int i = 0; i < 2; i++) {
		adreno_put(&adreno_gmu, "dtcm", dtcm_off + 4 * i, was[i]);
	}
	return back[0] == pattern[0] && back[1] == pattern[1];
}

/* ---- Gen8 unified ELF32 MBN zap parser & loader ---------------------------------------------------- */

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
bool
gen8_zap_parse(const uint8_t *file, uint64_t size, uint64_t *meta_pa_out, uint32_t *min_paddr_out, uint32_t *setup_size_out)
{
	uint32_t phoff = 0, hdr_end = 0, hash_off = 0, hash_sz = 0;
	uint16_t phentsize = 0, phnum = 0;
	uint64_t min_paddr = UINT64_MAX, max_end = 0;
	bool found_hash = false, found_load = false;

	if (file == NULL || size < 52u || memcmp(file, "\177ELF\1", 5) != 0) {
		printf("adreno: %u: that is not a 32-bit ELF MBN (%llu bytes)\n", adreno_step, size);
		return false;
	}
	memcpy(&phoff, file + 28, sizeof(phoff));
	memcpy(&phentsize, file + 42, sizeof(phentsize));
	memcpy(&phnum, file + 44, sizeof(phnum));
	if (phentsize != 32u || phnum < 2u || phnum > 32u ||
	    (uint64_t)phoff + (uint64_t)phnum * 32u > size) {
		printf("adreno: %u: invalid MBN program header table (off %#x, ent %u, num %u, size %llu)\n", adreno_step, phoff,
		    phentsize, phnum, size);
		return false;
	}
	for (uint16_t i = 0; i < phnum; i++) {
		struct elf32_phdr_qcom ph;

		memcpy(&ph, file + phoff + (uint64_t)i * 32u, sizeof(ph));
		if (i == 0) {
			hdr_end = ph.filesz != 0 ? ph.filesz : (uint32_t)(phoff + (uint32_t)phnum * 32u);
			if (ph.offset != 0 || hdr_end < (uint32_t)(phoff + (uint32_t)phnum * 32u) || (uint64_t)hdr_end > size) {
				printf("adreno: %u: invalid MBN PHDR[0] (off %#x, filesz %#x)\n", adreno_step, ph.offset, hdr_end);
				return false;
			}
		}
		if (gen8_zap_is_hash_segment(&ph)) {
			if (found_hash || ph.filesz == 0 || (uint64_t)ph.offset + ph.filesz > size) {
				printf("adreno: %u: invalid MBN hash segment (off %#x, sz %#x)\n", adreno_step, ph.offset, ph.filesz);
				return false;
			}
			hash_off = ph.offset;
			hash_sz = ph.filesz;
			found_hash = true;
		} else if (gen8_zap_is_load_segment(&ph)) {
			if (ph.filesz > ph.memsz || (uint64_t)ph.offset + ph.filesz > size ||
			    (uint64_t)ph.paddr + ph.memsz > 0x100000000ull) {
				printf("adreno: %u: invalid MBN PT_LOAD segment %u\n", adreno_step, i);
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
		printf("adreno: %u: MBN missing hash/load or metadata exceeds page (%u + %u)\n", adreno_step, hdr_end, hash_sz);
		return false;
	}
	{
		uint64_t span = max_end - min_paddr;
		uint64_t aligned = (span + 4095ull) & ~4095ull;

		if (aligned == 0 || aligned > UINT32_MAX ||
		    (adreno_gpu_profile != NULL && adreno_gpu_profile->zap_size != 0 && aligned > adreno_gpu_profile->zap_size)) {
			printf("adreno: %u: MBN load span %#llx exceeds zap carveout %#x\n", adreno_step, aligned,
			    adreno_gpu_profile ? adreno_gpu_profile->zap_size : 0);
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
			printf("adreno: %u: no memory for MBN metadata\n", adreno_step);
			return false;
		}
		memcpy((void *)page, file, hdr_end);
		memcpy((void *)(page + hdr_end), file + hash_off, hash_sz);
		adreno_to_memory(page, PAGE_SIZE);
		*meta_pa_out = kvtophys(page);
	}
	return true;
}

/* ---- Gen8 GMU firmware, start, queues, HFI tables & core power (steps 14..17) ---------------------- */

bool
gen8_step_gmu_firmware(void)
{
	uint32_t wrong = 0;

	adreno_announce("load the Gen8 GMU firmware into ITCM/DTCM MMIO and ICACHE DDR");
	g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 1);
	for (int pass = 0; pass < 2; pass++) {
		for (uint64_t at = 0; at + sizeof(struct gmu_firmware_block) <= adreno_gmu_firmware_size;) {
			struct gmu_firmware_block block;
			const uint8_t *data = adreno_gmu_firmware + at + sizeof(block);

			memcpy(&block, adreno_gmu_firmware + at, sizeof(block));
			if ((uint64_t)block.size > adreno_gmu_firmware_size - at - sizeof(block)) {
				return false;
			}
			at += sizeof(block) + block.size;
			if (block.size == 0 || block.type != GMU_DATA_TYPE_GEN8) {
				continue;       /* skip version/metadata tags (e.g. unaligned 1B/2B tags) */
			}
			if (adreno_in_tcm(block.address) && (uint64_t)block.address + block.size <= 0x100000000ull &&
			    adreno_in_tcm(block.address + block.size - 1)) {
				uint32_t base_word;

				if ((block.address & 3u) != 0 || (block.size & 3u) != 0) {
					printf("adreno: %u: unaligned Gen8 TCM block %#x+%#x\n", adreno_step, block.address, block.size);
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
						wr(adreno_gmu.base + reg_off, word);
					} else if (rd(adreno_gmu.base + reg_off) != word) {
						wrong++;
					}
				}
				continue;
			}
			for (unsigned i = 0; pass == 0 && i <= adreno_gmu_block_count; i++) {
				if (i == adreno_gmu_block_count) {
					printf("adreno: %u: Gen8 firmware has %#x bytes for %#x with no prealloc\n", adreno_step,
					    block.size, block.address);
					return false;
				}
				if (block.address >= adreno_gmu_blocks[i].address &&
				    (uint64_t)block.address + block.size <= adreno_gmu_blocks[i].address + adreno_gmu_blocks[i].size) {
					memcpy((void *)(adreno_gmu_blocks[i].memory + (block.address - adreno_gmu_blocks[i].address)), data,
					    block.size);
					adreno_to_memory(adreno_gmu_blocks[i].memory, adreno_gmu_blocks[i].size);
					break;
				}
			}
		}
	}
	hakios_barrier();
	if (wrong != 0) {
		printf("adreno: %u: %u Gen8 TCM words did not read back as written\n", adreno_step, wrong);
		return false;
	}
	printf("adreno: %u: GEN8 GMU FIRMWARE LOADED\n", adreno_step);
	return true;
}

static bool
gen8_rscc_wakeup(bool *woke_out)
{
	if (woke_out != NULL) {
		*woke_out = false;
	}
	if (!(rd(adreno_rscc.base + G8_RSCC_STATUS0_DRV0) & G8_RSCC_ASLEEP)) {
		return true;
	}
	g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 2);
	hakios_barrier();
	if (!g8_gmu_wait(G8_GMU_RSCC_CONTROL_ACK_W, 2, 2, 100) ||
	    !adreno_wait_for(&adreno_rscc, G8_RSCC_SEQ_BUSY_DRV0, ~0u, 0, 100)) {
		printf("adreno: %u: Gen8 RSCC wakeup timed out (ack %#x, busy %#x)\n", adreno_step,
		    g8_gmu_rd(G8_GMU_RSCC_CONTROL_ACK_W), rd(adreno_rscc.base + G8_RSCC_SEQ_BUSY_DRV0));
		g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 0);
		return false;
	}
	g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 0);
	if (woke_out != NULL) {
		*woke_out = true;
	}
	return true;
}

bool
gen8_step_gmu_start(void)
{
	uint64_t now = mach_absolute_time();
	uint64_t answer = ~0ull;
	int32_t scm_ret;
	uint32_t thr, result = 0;
	bool woke_rscc = false;

	adreno_announce("call TZ gpu_init_regs(0x0f), seed Gen8 CX timer, wake RSCC if asleep, program GMU boot configuration, unmask IRQs, and release CM3 reset");
	if (g8_gmu_get("cm3_sysreset", G8_GMU_CM3_SYSRESET_W) != 1) {
		printf("adreno: %u: Gen8 GMU processor is not held in reset\n", adreno_step);
		return false;
	}
	/* Matches msm_kgsl.ko gen8_gmu_first_open -> gen8_scm_gpu_init_cx_regs(0x0f) via standard SMC. */
	scm_ret = adreno_scm("gpu_init_regs(0x0f)", SCM_64 | SCM_SIP | SCM_GPU_INIT_REGS, SCM_ONE_VALUE, 0x0f, 0, 0,
	    &answer);
	if (scm_ret != 0 && scm_ret != -4) {    /* -4 == QCOM_SCM_EOPNOTSUPP, ignored by gen8_scm_gpu_init_cx_regs */
		printf("adreno: %u: TrustZone refused gpu_init_regs(0x0f) (ret %d, ans %#llx)\n", adreno_step, scm_ret, answer);
		return false;
	}
	adreno_put(&adreno_cx_misc, "ao_counter_init_l", G8_CX_MISC_AO_COUNTER_INIT_L, (uint32_t)now);
	adreno_put(&adreno_cx_misc, "ao_counter_init_h", G8_CX_MISC_AO_COUNTER_INIT_H, (uint32_t)(now >> 32));
	hakios_barrier();
	adreno_need(&adreno_rscc);
	if (!gen8_rscc_wakeup(&woke_rscc)) {
		return false;
	}
	if (woke_rscc) {
		adreno_rsc_awake = true;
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
		adreno_put(&adreno_gbif, "qsb_side", 4u * (3u + i), 0x00071e20u);
	}
	adreno_put(&adreno_gbif, "cx_config", 0, 0x20023000u);
	g8_gmu_put("cx_bus_cfg", G8_GMU_CX_BUS_CFG_W, 0x33u);
	adreno_put(&adreno_gbif, "halt", GBIF_HALT, 8);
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
	adreno_put(&adreno_cx_misc, "cx_host_intr_clr", G8_CX_MISC_HOST_INTR_CLR, 0xffffffffu);
	adreno_put(&adreno_cx_misc, "cx_host_intr_mask", G8_CX_MISC_HOST_INTR_MASK, 0x80000000u);

	adreno_gmu_runs = true;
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
	if (adreno_space_faulted(&adreno_gmu_space) || (result & GMU_STARTED_MASK) != GMU_STARTED) {
		printf("adreno: %u: Gen8 GMU firmware did not come up (init %#x)\n", adreno_step, result);
		adreno_gmu_post_mortem();
		return false;
	}
	adreno_rsc_awake = true;
	printf("adreno: %u: GEN8 GMU FIRMWARE RUNS\n", adreno_step);
	return true;
}

bool
gen8_step_gmu_queues(void)
{
	adreno_announce("start Gen8 GMU HFI message queues (no host PDC or A660 RSCC seq_mem writes)");
	g8_gmu_put("hfi_ctrl_init", G8_GMU_HFI_CTRL_INIT_W, 1);
	if (!g8_gmu_wait(G8_GMU_HFI_CTRL_STATUS_W, 1, 1, 500)) {
		g8_gmu_get("hfi_ctrl_status", G8_GMU_HFI_CTRL_STATUS_W);
		g8_gmu_get("cm3_fw_init_result", G8_GMU_CM3_FW_INIT_RESULT_W);
		adreno_space_faulted(&adreno_gmu_space);
		printf("adreno: %u: Gen8 GMU did not start HFI queues\n", adreno_step);
		return false;
	}
	g8_gmu_get("hfi_ctrl_status", G8_GMU_HFI_CTRL_STATUS_W);
	g8_gmu_get("hfi_version_info", G8_GMU_HFI_VERSION_INFO_W);
	adreno_gmu_talks = true;
	printf("adreno: %u: GEN8 GMU HFI QUEUES ARE UP\n", adreno_step);
	return !adreno_space_faulted(&adreno_gmu_space);
}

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
bool
gen8_build_perf_table(uint32_t *buf, unsigned max_words, unsigned *out_words)
{
	static const struct {
		uint32_t khz, vlvl;
	} cx_levels_tbl[5] = {
		{ 0, 0 }, { 475000, 0x38 }, { 575000, 0x40 }, { 700000, 0x80 }, { 750000, 0x100 },
	};
	uint16_t gfx[ARC_LEVELS_MAX], gmxc[ARC_LEVELS_MAX], cx[ARC_LEVELS_MAX], mx[ARC_LEVELS_MAX];
	unsigned gfx_n = 0, gmxc_n = 0, cx_n = 0, mx_n = 0, w = 0;

	if (adreno_gpu_profile == NULL || adreno_gpu_profile->speed_count < 2 ||
	    adreno_gpu_profile->speed_count > HAKIOS_GPU_SPEEDS + 1 ||
	    !adreno_rpmh_resource("gfx.lvl", gfx, &gfx_n) || !adreno_rpmh_resource("gmxc.lvl", gmxc, &gmxc_n) ||
	    !adreno_rpmh_resource("cx.lvl", cx, &cx_n) || !adreno_rpmh_resource("mx.lvl", mx, &mx_n)) {
		printf("adreno: %u: Gen8 perf table missing ARC rail(s) (gfx %u, gmxc %u, cx %u, mx %u)\n", adreno_step,
		    gfx_n, gmxc_n, cx_n, mx_n);
		return false;
	}
	if (5u + adreno_gpu_profile->speed_count * 3u + 2u + 5u * 2u > max_words) {
		return false;
	}
	buf[w++] = 0;                                   /* header filled by hfi_send */
	buf[w++] = 0;                                   /* reserved */
	buf[w++] = 1;                                   /* version 1 */
	buf[w++] = adreno_gpu_profile->speed_count;     /* num_gx (including off entry 0) */
	buf[w++] = 3;                                   /* gx entry stride in dwords */
	buf[w++] = 0;                                   /* entry 0: off vote0 */
	buf[w++] = 0xffffffffu;                         /* entry 0: off vote1 */
	buf[w++] = 0;                                   /* entry 0: off freq_khz */
	for (unsigned i = 1; i < adreno_gpu_profile->speed_count; i++) {
		uint32_t vlvl = adreno_gpu_profile->speeds[i].level;
		unsigned gfx_i = 0, gmxc_i = 0, mx_i = 0;

		if (gen8_cpr_rev == 0 && (vlvl == 0x32u || vlvl == 0x33u)) {
			vlvl = 0x34u;           /* gen8_setup_gx_arc_votes: promote SVS min when CPR rev 0 */
		}
		if (!gen8_arc_index(vlvl, gfx, gfx_n, &gfx_i) ||
		    !gen8_arc_index(vlvl, gmxc, gmxc_n, &gmxc_i) ||
		    !gen8_arc_index(vlvl, mx, mx_n, &mx_i)) {
			printf("adreno: %u: Gen8 ARC lookup failed for vlvl %#x (level %u)\n", adreno_step, vlvl, i);
			return false;
		}
		buf[w++] = (vlvl << 16) | (gmxc_i << 8) | gfx_i;
		buf[w++] = 0xffffc000u | (mx_i << 8) | 0xffu;
		buf[w++] = adreno_gpu_profile->speeds[i].khz;
	}
	buf[w++] = 5u;                          /* num_cx */
	buf[w++] = 2u;                          /* cx entry stride in dwords */
	buf[w++] = 0;
	buf[w++] = 0;
	for (unsigned i = 1; i < 5u; i++) {
		unsigned cx_i = 0, mx_i = 0;

		if (!gen8_arc_index(cx_levels_tbl[i].vlvl, cx, cx_n, &cx_i) ||
		    !gen8_arc_index(cx_levels_tbl[i].vlvl, mx, mx_n, &mx_i)) {
			printf("adreno: %u: Gen8 CX ARC lookup failed for vlvl %#x\n", adreno_step, cx_levels_tbl[i].vlvl);
			return false;
		}
		buf[w++] = (cx_levels_tbl[i].vlvl << 16) | (mx_i << 8) | cx_i;
		buf[w++] = cx_levels_tbl[i].khz;
	}
	*out_words = w;
	return true;
}

/* Build Gen8 640-byte HFI_H2F_MSG_BW_TABLE (id 0x03) from cmd-db BCM aux data and SM8850 bus tables. */
bool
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
		if (!adreno_rpmh_bcm(ddr_bcms[i].name, &bw->ddr_address[i], &ddr_unit[i], &ddr_width[i], &ddr_vcd[i])) {
			printf("adreno: %u: Gen8 BW table missing BCM \"%s\"\n", adreno_step, ddr_bcms[i].name);
			return false;
		}
		if (!ddr_bcms[i].fixed && ddr_unit[i] == 0) {
			printf("adreno: %u: Gen8 BCM \"%s\" has unit 0\n", adreno_step, ddr_bcms[i].name);
			return false;
		}
	}
	if (!adreno_rpmh_bcm("CN0", &bw->cnoc_address[0], &cn0_unit, &cn0_width, &cn0_vcd) || cn0_unit == 0) {
		printf("adreno: %u: Gen8 BW table missing or invalid BCM \"CN0\"\n", adreno_step);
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
uint32_t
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
bool
gen8_hfi_send_ifpc_ctrl(bool enable, uint32_t data_word)
{
	volatile struct hfi_queue *queue = &adreno_hfi->queue[0];
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(0));
	uint32_t msg[4] = { 0, HFI_FEATURE_IFPC, enable ? 1u : 0u, data_word };
	uint32_t reply[8] = { 0 }, reply_words = 0, verdict = ~0u, waiting = 0;
	uint32_t at = queue->write % HFI_QUEUE_WORDS, number = ++adreno_hfi_number & 0xfff;
	bool answered = false;

	msg[0] = HFI_FEATURE_CTRL | (4u << 8) | (number << 20);
	printf("adreno: %u: sending Gen8 HFI_FEATURE_CTRL (IFPC enable=%u, data=%#x, number=%u)\n", adreno_step,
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
		if ((waiting & 1u) || adreno_hfi->queue[1].read != adreno_hfi->queue[1].write) {
			hakios_barrier();
			answered = adreno_hfi_receive_match_ex(1, number, msg[0], true, &verdict, reply, &reply_words);
		}
		if (g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) & GMU_FAILED) {
			break;
		}
	}
	if (!answered || reply_words < 4u || reply[2] != 0u || reply[3] != 0u) {
		printf("adreno: %u: Gen8 HFI_FEATURE_CTRL(IFPC) rejected (answered=%u words=%u w2=%#x w3=%#x)\n",
		    adreno_step, answered ? 1u : 0u, reply_words, reply[2], reply[3]);
		return false;
	}
	printf("adreno: %u: Gen8 HFI_FEATURE_CTRL(IFPC) accepted\n", adreno_step);
	return true;
}

bool
gen8_step_core_power(void)
{
	static struct hfi_bw_table bw;
	static uint32_t perf_v1[128];
	const struct adreno_speed *speeds = adreno_gpu_profile->speeds;
	uint32_t core_start[2] = { 0, 0 }, start[1] = { 0 }, vote[4] = { 0, 1, 3, HFI_NO_INDEX }, speed = 0;
	unsigned perf_words = 0;
	uint32_t gov_arg = 1, ifpc_arg = 0;
	bool explicit_speed = false;

	if (!gen8_build_perf_table(perf_v1, (unsigned)(sizeof(perf_v1) / sizeof(perf_v1[0])), &perf_words) ||
	    !gen8_build_bw_table(&bw)) {
		return false;
	}
	PE_parse_boot_argn("gpu_gov", &gov_arg, sizeof(gov_arg));
	gpu_gov = gov_arg;
	PE_parse_boot_argn("gpu_ifpc", &ifpc_arg, sizeof(ifpc_arg));
	gpu_ifpc = ifpc_arg;
	vote[2] = adreno_gpu_profile->default_speed;
	if (PE_parse_boot_argn("adreno_speed", &speed, sizeof(speed)) && speed >= 1 && speed < adreno_gpu_profile->speed_count) {
		vote[2] = speed;
		explicit_speed = true;
	}
	if (gpu_gov != 0) {
		gpu_gov_max_idx = explicit_speed ? vote[2] :
		    (uint32_t)(adreno_gpu_profile->speed_count - 1);
		if (gpu_gov_max_idx < adreno_gpu_profile->default_speed) {
			gpu_gov_max_idx = adreno_gpu_profile->default_speed;
		}
	} else {
		gpu_gov_max_idx = vote[2];
	}
	adreno_core_khz = speeds[vote[2]].khz;
	vote[3] = 0xffff0000u | gen8_bw_idx_for_khz(adreno_core_khz);  /* AB disabled (0xffff << 16) | OPP DDR bus idx */
	gen8_active_perf_idx = vote[2];
	gen8_active_bw_vote = vote[3];
	printf("adreno: %u: Gen8 speed wanted: %u MHz (perf_idx %u, bw_vote %#x%s%s)\n", adreno_step, adreno_core_khz / 1000,
	    vote[2], vote[3], gpu_gov ? ", gpu_gov=1" : "", gpu_ifpc ? ", gpu_ifpc=1" : "");
	adreno_announce("send Gen8 HFI PERF_TABLE v1, 640-byte BW_TABLE, optional IFPC FEATURE_CTRL, CORE_FW_START, and GX_BW_PERF_VOTE");
	if (!adreno_hfi_send("Gen8 perf table v1", HFI_PERF_TABLE_GEN8, perf_v1, perf_words) ||
	    !adreno_hfi_send("Gen8 bw table", HFI_BW_TABLE, &bw.header, sizeof(bw) / 4)) {
		return false;
	}
	/*
	 * msm_kgsl.ko:gen8_hfi_start (0x5cbb4 -> 0x5cbf8): HFI_FEATURE_CTRL(IFPC) MUST be sent
	 * strictly BEFORE HFI_CORE_FW_START so the GMU firmware latches IFPC during core FW init.
	 */
	if (gpu_ifpc != 0 && !gen8_hfi_send_ifpc_ctrl(true, HFI_IFPC_HYST_DEFAULT)) {
		return false;
	}
	if (!adreno_hfi_send("Gen8 core fw start", HFI_CORE_FW_START, core_start, 2) ||
	    !adreno_hfi_send("Gen8 gx bw/perf vote", HFI_GX_BW_PERF_VOTE, vote, 4)) {
		return false;
	}
	adreno_announce("request GX power via Gen8 OOB_BOOT_SLUMBER and send HFI_START");
	g8_gmu_get("pwr_clk_status", G8_GMU_PWR_CLK_STATUS_W);
	if (!g8_oob_set(G8_OOB_BOOT_SLUMBER)) {
		printf("adreno: %u: Gen8 OOB_BOOT_SLUMBER timed out (intr %#x)\n", adreno_step,
		    g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W));
		return false;
	}
	adreno_core_is_on = true;
	gen8_boot_slumber_held = true;
	if (gpu_ifpc != 0) {
		g8_gmu_put("cx_pwr_ctr_select_xoclk_1", G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_1,
		    G8_GMU_XOCLK_POWER_OFF_CYCLES);
		g8_gmu_put("cx_pwr_ctr_en", G8_GMU_CX_GMU_POWER_COUNTER_ENABLE, 1u);
	}
	if (!adreno_hfi_send("Gen8 start", HFI_START, start, 1)) {
		return false;
	}
	for (int i = 0; i < 500 && !g8_gx_is_on(); i++) {
		sleep_us(100);
	}
	g8_gmu_get("pwr_clk_status", G8_GMU_PWR_CLK_STATUS_W);
	if (!g8_gx_is_on()) {
		printf("adreno: %u: Gen8 GX did not come on (pwr_clk_status %#x)\n", adreno_step,
		    g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W));
		adreno_space_faulted(&adreno_gmu_space);
		return false;
	}
	adreno_announce("read Gen8 3D core registers now that GX has power");
	gen8_update_slices();
	adreno_get(&adreno_gpu, "rbbm_status", GPU_WORD(G8_RBBM_STATUS));
	adreno_get(&adreno_gpu, "rbbm_int_0_status", GPU_WORD(G8_RBBM_INT_0_STATUS));
	adreno_get(&adreno_gpu, "cp_rb_base", GPU_WORD(G8_CP_RB_BASE));
	printf("adreno: %u: GEN8 3D CORE HAS POWER AND ANSWERS\n", adreno_step);
	return !adreno_space_faulted(&adreno_gmu_space);
}

/* ---- Gen8 3D core space, zap load, register tables & bring-up (steps 18..21) ----------------------- */

bool
gen8_step_core_space(uint32_t stream1, uint64_t kernels)
{
	const uint8_t *microcode;
	uint64_t size = 0, answer = 0;

	adreno_announce("allocate Gen8 3D core ring, SQE microcode (gen80200_sqe.fw), scratch and pwrup_reglist, and enable CB0");
	microcode = adreno_image_file(adreno_gpu_profile ? adreno_gpu_profile->firmware_directory : "fw", "gen80200_sqe.fw", &size);
	if (microcode == NULL || size < 8 || size > 0x40000 ||
	    !adreno_block_new(&adreno_core_space, &adreno_core_ring, CORE_RING_ADDRESS, CORE_RING_SIZE, kernels) ||
	    !adreno_block_new(&adreno_core_space, &adreno_core_sqe, CORE_SQE_ADDRESS, (uint32_t)size - 4,
	    adreno_pte_core() | PTE_READ_ONLY) ||
	    !adreno_block_new(&adreno_core_space, &adreno_core_scratch, CORE_SCRATCH_ADDRESS, 4096, kernels) ||
	    !adreno_block_new(&adreno_core_space, &adreno_core_pwrup, CORE_PWRUP_ADDRESS, 4096, kernels)) {
		return false;
	}
	memcpy((void *)adreno_core_sqe.memory, microcode + 4, size - 4);
	adreno_to_memory(adreno_core_sqe.memory, adreno_core_sqe.size);

	/* Best-effort QSMMU-v500 WAIT_FOR_SAFE toggle + required SMMU aperture assignment for CB0. */
	if (adreno_scm("qsmmu500_wait_safe_toggle(0)", SCM_FAST | SCM_64 | SCM_SIP | SCM_QSMMU500_WAIT_SAFE, SCM_TWO_VALUES, 2,
	    0, 0, &answer) != 0) {
		printf("adreno: %u: qsmmu500_wait_safe_toggle returned non-zero (continuing)\n", adreno_step);
	}
	answer = ~0ull;
	if (adreno_scm4("set_smmu_aperture(CB0)", SCM_64 | SCM_SIP | SCM_SET_SMMU_APERTURE, SCM_FOUR_VALUES,
	    0xffff0000u | (adreno_core_space.context & 0xffu), 0xffffffffu, 0xffffffffu, 0xffffffffu, &answer) != 0) {
		printf("adreno: %u: TrustZone refused set_smmu_aperture for CB%u\n", adreno_step, adreno_core_space.context);
		return false;
	}
	if (!adreno_smmu_layout()) {
		return false;
	}
	adreno_core_space_is_on = true;
	if (!adreno_space_on(&adreno_core_space, CORE_MATCH, CORE_STREAM)) {
		return false;
	}
	if (stream1 == 2) {
		if ((adreno_second_space.root = adreno_space_new_table(&adreno_second_space)) == NULL) {
			return false;
		}
		adreno_second_space_is_on = true;
		if (!adreno_space_on(&adreno_second_space, SECOND_MATCH, 1)) {
			return false;
		}
	} else if (stream1 == 1) {
		adreno_second_stream_is_on = true;
		if (!adreno_space_stream(&adreno_core_space, SECOND_MATCH, 1)) {
			return false;
		}
	}
	adreno_get(&adreno_gpu, "rbbm_status", GPU_WORD(G8_RBBM_STATUS));
	return !adreno_space_faulted(&adreno_core_space);
}

/*
 * Authenticate and start the Gen8 unified MBN zap shader (PAS 13).
 * In msm_kgsl.ko (`gen8_start` -> `gen8_rb_start`), RBBM_SECVID_TSB_* (`0xf800..0xf803`) are
 * written and CP_ME_INIT completes strictly BEFORE `adreno_zap_shader_load()` runs, and
 * CP_SET_SECURE_MODE(0) runs immediately after. Calling PAS_AUTH_AND_RESET(13) before writing
 * RBBM_SECVID_TSB_* locks those secure registers behind XPU and causes a 900E bus reset.
 */
bool
gen8_zap_load_now(void)
{
	const uint8_t *segment;
	volatile uint8_t *memory;
	uint64_t size = 0, header = 0, answer = ~0ull;
	uint32_t min_paddr = 0, setup_size = 0, phoff = 0;
	uint16_t phnum = 0;

	if (adreno_gpu_profile == NULL || adreno_gpu_profile->zap_memory == 0 || adreno_gpu_profile->zap_size == 0) {
		printf("adreno: %u: Gen8 board has no zap_memory/zap_size configured\n", adreno_step);
		return false;
	}
	adreno_announce("unload any previous zap shader, authenticate gen80200_zap.mbn metadata, setup carveout, copy PT_LOAD, and start PAS 13");
	printf("adreno: %u: %s\n", adreno_step, adreno_zap_unload() ? "TrustZone gave up previous zap shader" :
	    "TrustZone did not give up previous zap shader");
	segment = adreno_image_file(adreno_gpu_profile->firmware_directory, "gen80200_zap.mbn", &size);
	if (segment == NULL || !gen8_zap_parse(segment, size, &header, &min_paddr, &setup_size)) {
		return false;
	}
	if (setup_size == 0 || setup_size > adreno_gpu_profile->zap_size) {
		printf("adreno: %u: Gen8 zap setup_size %#x exceeds carveout %#x\n", adreno_step, setup_size,
		    adreno_gpu_profile->zap_size);
		return false;
	}
	if (adreno_scm("to take Gen8 zap signature", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_GPU,
	    header, 0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone refused Gen8 zap signature (%#llx)\n", adreno_step, answer);
		if (adreno_gpu_profile->zap_must_authenticate) {
			return false;
		}
		adreno_zap_is_loaded = true;
		return true;
	}
	/* XPU ordering: PAS_MEM_SETUP must succeed BEFORE mapping or touching the carveout. */
	if (adreno_scm("Gen8 zap PAS_MEM_SETUP", SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_GPU,
	    adreno_gpu_profile->zap_memory, setup_size, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone refused Gen8 PAS_MEM_SETUP (%#llx)\n", adreno_step, answer);
		if (adreno_gpu_profile->zap_must_authenticate) {
			return false;
		}
		adreno_zap_is_loaded = true;
		return true;
	}
	memory = (volatile uint8_t *)ml_io_map_wcomb(adreno_gpu_profile->zap_memory, setup_size);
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
				printf("adreno: %u: Gen8 zap segment %u out of load/file bounds\n", adreno_step, i);
				return false;
			}
			dst = (uint64_t)ph.paddr - min_paddr;
			if (dst > setup_size || ph.filesz > setup_size - dst) {
				printf("adreno: %u: Gen8 zap segment %u exceeds carveout (%#llx + %#x > %#x)\n", adreno_step, i,
				    dst, ph.filesz, setup_size);
				return false;
			}
			for (uint32_t j = 0; j < ph.filesz; j++) {
				memory[dst + j] = segment[ph.offset + j];
			}
		}
	}
	hakios_barrier();
	if (adreno_scm("Gen8 zap PAS_AUTH_AND_RESET", SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0,
	    0, &answer) != 0 || answer != 0) {
		printf("adreno: %u: TrustZone refused Gen8 PAS_AUTH_AND_RESET (%#llx)\n", adreno_step, answer);
		return false;
	}
	printf("adreno: %u: GEN8 ZAP SHADER AUTHENTICATED AND STARTED\n", adreno_step);
	adreno_zap_is_loaded = true;
	return true;
}

bool
gen8_step_zap_load(void)
{
	const uint8_t *segment;
	uint64_t size = 0, header = 0, answer = ~0ull, unload_ans = ~0ull;
	uint32_t min_paddr = 0, setup_size = 0;
	int32_t unload_rc = 0;

	if (adreno_gpu_profile == NULL || adreno_gpu_profile->zap_memory == 0 || adreno_gpu_profile->zap_size == 0) {
		printf("adreno: %u: Gen8 board has no zap_memory/zap_size configured\n", adreno_step);
		return false;
	}
	adreno_announce("unload any previous Gen8 zap shader and verify gen80200_zap.mbn (authentication deferred until after CP_ME_INIT)");
	if (adreno_zap_unload_raw(&unload_rc, &unload_ans)) {
		printf("adreno: %u: TrustZone gave up previous zap shader\n", adreno_step);
		adreno_zap_is_loaded = false;
		segment = adreno_image_file(adreno_gpu_profile->firmware_directory, "gen80200_zap.mbn", &size);
		if (segment == NULL || !gen8_zap_parse(segment, size, NULL, &min_paddr, &setup_size)) {
			return false;
		}
		if (setup_size == 0 || setup_size > adreno_gpu_profile->zap_size) {
			printf("adreno: %u: Gen8 zap setup_size %#x exceeds carveout %#x\n", adreno_step, setup_size,
			    adreno_gpu_profile->zap_size);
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
		segment = adreno_image_file(adreno_gpu_profile->firmware_directory, "gen80200_zap.mbn", &size);
		if (segment == NULL || !gen8_zap_parse(segment, size, &header, &min_paddr, &setup_size)) {
			return false;
		}
		if (setup_size == 0 || setup_size > adreno_gpu_profile->zap_size) {
			printf("adreno: %u: Gen8 zap setup_size %#x exceeds carveout %#x\n", adreno_step, setup_size,
			    adreno_gpu_profile->zap_size);
			return false;
		}
		answer = ~0ull;
		if (adreno_scm("to probe Gen8 zap signature on cold boot", SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE,
		    SCM_VALUE_AND_BUFFER, PAS_GPU, header, 0, &answer) != 0 || answer != 0 || !adreno_zap_unload()) {
			printf("adreno: %u: TrustZone cold-boot zap probe/shutdown failed: refusing to proceed to TSB setup\n",
			    adreno_step);
			adreno_zap_is_loaded = true;
			return false;
		}
		printf("adreno: %u: TrustZone accepted cold-boot zap header and confirmed PAS 13 shutdown\n", adreno_step);
		adreno_zap_is_loaded = false;
	} else {
		printf("adreno: %u: TrustZone did not give up previous Gen8 zap shader: refusing to proceed to TSB setup\n",
		    adreno_step);
		adreno_zap_is_loaded = true;
		return false;
	}
	printf("adreno: %u: Gen8 zap shader verified (%#x bytes) and deferred until step 21 (after CP_ME_INIT)\n",
	    adreno_step, setup_size);
	return true;
}

/* ---- Gen8 3D core tables (`gen8_start`, `gen8_patch_pwrup_reglist`, `gen8_hwcg_set`) --------------- */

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

bool
gen8_patch_pwrup_reglist(void)
{
	uint8_t *buf;
	uint32_t *words;
	unsigned w = 4u, ext_count = 0;

	if (adreno_core_pwrup.memory == 0 || adreno_core_pwrup.size < 4096u) {
		return false;
	}
	adreno_need(&adreno_gpu);
	buf = (uint8_t *)adreno_core_pwrup.memory;
	words = (uint32_t *)adreno_core_pwrup.memory;
	bzero(buf, 4096u);
	g8_aperture_default();
	for (unsigned i = 0; i < 73u; i++) {
		words[w++] = gen8_ifpc_pwrup_regs[i];
		words[w++] = rd(adreno_gpu.base + GPU_WORD(gen8_ifpc_pwrup_regs[i]));
	}
	for (unsigned i = 0; i < 48u; i++) {
		words[w++] = gen8_dyn_pwrup_regs[i];
		words[w++] = rd(adreno_gpu.base + GPU_WORD(gen8_dyn_pwrup_regs[i]));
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
				words[w++] = rd(adreno_gpu.base + GPU_WORD(gen8_ext_pwrup_regs[i].reg));
				ext_count++;
			}
		}
	}
	g8_aperture_default();
	buf[0x0c] = 73u;
	buf[0x0d] = 48u;
	buf[0x0e] = (uint8_t)(ext_count & 0xffu);
	buf[0x0f] = (uint8_t)((ext_count >> 8) & 0xffu);
	adreno_to_memory(adreno_core_pwrup.memory, adreno_core_pwrup.size);
	printf("adreno: %u: Gen8 pwrup_reglist patched (73 ifpc, 48 dyn, %u ext, %u bytes)\n", adreno_step, ext_count, w * 4u);
	return true;
}

static void
gen8_hwcg_set(bool on)
{
	if (!on) {
		adreno_put(&adreno_gpu, "rbbm_clock_cntl", GPU_WORD(0x009a), 0);
		return;
	}
	g8_gmu_put("ao_cgc_mode", G8_GMU_AO_CGC_MODE_W, 0x02220000u);
	g8_gmu_put("ao_cgc_delay", G8_GMU_AO_CGC_DELAY_W, 0x00110111u);
	g8_gmu_put("ao_cgc_hyst", G8_GMU_AO_CGC_HYST_W, 0x00055555u);
	adreno_put(&adreno_gpu, "hwcg_p2s_0", GPU_WORD(0x009a), 1);
	adreno_put(&adreno_gpu, "hwcg_p2s_1", GPU_WORD(0x009b), 1);
	adreno_put(&adreno_gpu, "hwcg_p2s_2", GPU_WORD(0x009c), 1);
	adreno_wait_for(&adreno_gpu, GPU_WORD(0x009f), 1, 1, 100);
	adreno_put(&adreno_gpu, "hwcg_p2s_0", GPU_WORD(0x009a), 0);
}

bool
gen8_step_core_start(void)
{
	uint32_t protect = 1, blind = 0, thr;

	if (adreno_zap_is_loaded) {
		printf("adreno: %u: refusing to write Gen8 RBBM_SECVID_TSB_* while zap shader is authenticated\n", adreno_step);
		return false;
	}
	adreno_announce("initialize Gen8 3D core, UBWC v6, nonctxt/protect regs, RB0 and SQE");
	g8_aperture_default();
	adreno_put64(&adreno_gpu, "uche_gmem_base", GPU_WORD(0x0f08), 0x04000000ull);
	adreno_put64(&adreno_gpu, "sp_gmem_base", GPU_WORD(0xae10), 0x04000000ull);
	adreno_put64(&adreno_gpu, "uche_write_thru_base", GPU_WORD(0x0e06), 0x0001fffffffff000ull);
	adreno_put64(&adreno_gpu, "uche_trap_base", GPU_WORD(0x0e08), 0x0001fffffffff000ull);
	adreno_put64(&adreno_gpu, "uche_trap_base_1", GPU_WORD(0x0f04), 0x0001fffffffff000ull);
	adreno_put64(&adreno_gpu, "uche_trap_base_2", GPU_WORD(0x0f06), 0x0001fffffffff000ull);

	adreno_put(&adreno_gpu, "rbbm_perfctr_busy", GPU_WORD(0x019e), 0xffffffffu);
	adreno_put(&adreno_gpu, "rbbm_perf_0", GPU_WORD(0x0460), 1);
	adreno_put(&adreno_gpu, "rbbm_perfctr_cntl", GPU_WORD(0x0500), 1);
	/* Preserve POWER_OFF_CYCLES (0x03) on XOCLK_4 when gpu_ifpc != 0 so IFPC dwell ms is counted. */
	g8_gmu_put("cx_pwr_ctr_select_xoclk_1", G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_1,
	    gpu_ifpc != 0 ? G8_GMU_XOCLK_POWER_OFF_CYCLES : G8_GMU_XOCLK_POWER_ON_SWITCHING_CYCLES);

	g8_aperture(0, 2);
	adreno_put(&adreno_gpu, "gras_nc_mode_cntl (BV)", GPU_WORD(0x8700), 0x00000060u);
	g8_aperture(0, 1);
	adreno_put(&adreno_gpu, "gras_nc_mode_cntl (BR)", GPU_WORD(0x8700), 0x00000060u);
	adreno_put(&adreno_gpu, "rb_ccu_nc_mode_cntl (BR)", GPU_WORD(0x8e08), 0x00000046u);
	adreno_put(&adreno_gpu, "rb_cmp_nc_mode_cntl (BR)", GPU_WORD(0x8f00), 0x00028040u);
	g8_aperture_default();
	adreno_put(&adreno_gpu, "sp_nc_mode_cntl", GPU_WORD(0xae02), 0x00000026u);
	adreno_put(&adreno_gpu, "tpl1_nc_mode_cntl", GPU_WORD(0xb604), 0x00000006u);
	for (unsigned i = 0; i < 19u; i++) {
		adreno_put(&adreno_gpu, "tpl1_bicubic", GPU_WORD(0xb607u + i), gen8_bicubic_weights[i]);
	}
	adreno_put(&adreno_gpu, "uche_mode_cntl_hbb", GPU_WORD(0x0e11), 0x00000080u);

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
			wr(adreno_gpu.base + GPU_WORD(gen8_nonctxt_regs[i].reg), gen8_nonctxt_regs[i].val);
		}
	}
	g8_aperture_default();
	adreno_put(&adreno_gpu, "rbbm_interface_hang_int_cntl", GPU_WORD(0x002f), 0x40000000u |
	    (adreno_gpu_profile && adreno_gpu_profile->hang_cycles ? adreno_gpu_profile->hang_cycles : 0x00cfffffu));
	adreno_put(&adreno_gpu, "slice_hang_detect", GPU_WORD(0x058f), 0x40000000u);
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
			wr(adreno_gpu.base + GPU_WORD(G8_CP_PROTECT_CNTL_PIPE), 0xffff000bu);
		}
		g8_aperture_default();
		for (unsigned i = 0; i < 54u; i++) {
			uint32_t enc = (gen8_protected_regs[i].start & 0x3ffffu) |
			    (((gen8_protected_regs[i].end - gen8_protected_regs[i].start) & 0x1fffu) << 18) |
			    ((gen8_protected_regs[i].no_read & 1u) << 31);

			wr(adreno_gpu.base + GPU_WORD(gen8_protected_regs[i].protect_reg), enc);
		}
		last_val = (gen8_protected_regs[53].start & 0x3ffffu) |
		    (((gen8_protected_regs[53].end - gen8_protected_regs[53].start) & 0x1fffu) << 18) |
		    ((gen8_protected_regs[53].no_read & 1u) << 31);
		for (unsigned p = 1u; p <= 2u; p++) {
			g8_aperture(0, p);
			wr(adreno_gpu.base + GPU_WORD(0x08af), last_val);
		}
	}
	g8_aperture(0, 1);
	wr(adreno_gpu.base + GPU_WORD(G8_CP_APRIV_CNTL_PIPE), 0x6fu);
	for (unsigned p = 2u; p <= 7u; p++) {
		g8_aperture(0, p);
		wr(adreno_gpu.base + GPU_WORD(G8_CP_APRIV_CNTL_PIPE), 0x0fu);
	}
	for (unsigned p = 1u; p <= 7u; p++) {
		g8_aperture(0, p);
		wr(adreno_gpu.base + GPU_WORD(0x08b8), 0x07e83f7fu);
		wr(adreno_gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_MASK_PIPE), 0x0000077fu);
	}
	g8_aperture_default();
	adreno_put(&adreno_gpu, "cp_int_mask_global", GPU_WORD(0x08b6), 0x007f007fu);

	/* Secure TSB [0xf0000000, +0x10000000), written strictly BEFORE zap authentication. */
	adreno_put(&adreno_gpu, "rbbm_secvid_tsb_cntl", GPU_WORD(G8_RBBM_SECVID_TSB_CNTL), 0);
	adreno_put64(&adreno_gpu, "rbbm_secvid_tsb_trusted_base", GPU_WORD(G8_RBBM_SECVID_TSB_TRUSTED_BASE), 0xf0000000ull);
	adreno_put(&adreno_gpu, "rbbm_secvid_tsb_trusted_size", GPU_WORD(G8_RBBM_SECVID_TSB_TRUSTED_SIZE), 0x10000000u);

	PE_parse_boot_argn("adreno_blind", &blind, sizeof(blind));
	adreno_ring_at = 0;
	adreno_ring_sent = 0;
	if (adreno_core_scratch.memory != 0) {
		bzero((void *)adreno_core_scratch.memory, 64);
		adreno_to_memory(adreno_core_scratch.memory, 64);
	}
	adreno_put64(&adreno_gpu, "cp_rb_rptr_addr", GPU_WORD(G8_CP_RB_RPTR_ADDR), CORE_SCRATCH_ADDRESS);
	adreno_put64(&adreno_gpu, "cp_rb_rptr_addr_bv", GPU_WORD(G8_CP_RB_RPTR_ADDR_BV), CORE_SCRATCH_ADDRESS + 4u);
	adreno_put(&adreno_gpu, "cp_rb_cntl", GPU_WORD(G8_CP_RB_CNTL), 0x0000020cu);
	adreno_put64(&adreno_gpu, "cp_rb_base", GPU_WORD(G8_CP_RB_BASE), CORE_RING_ADDRESS);
	adreno_put64(&adreno_gpu, "cp_sqe_instr_base", GPU_WORD(G8_CP_SQE_INSTR_BASE), blind ? CORE_NOWHERE : CORE_SQE_ADDRESS);
	adreno_core_runs = true;
	adreno_announce(blind ? "start Gen8 SQE with microcode nowhere" : "start Gen8 SQE");
	adreno_put(&adreno_gpu, "cp_sqe_cntl", GPU_WORD(0x0815), 1);
	sleep_ms(20);
	{
		uint32_t fault, protect_st;

		g8_aperture(0, 1);
		fault = rd(adreno_gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE));
		protect_st = rd(adreno_gpu.base + GPU_WORD(G8_CP_PROTECT_STATUS_PIPE));
		g8_aperture_default();
		printf("adreno: %u: Gen8 SQE alive: status %#x, rbbm_int %#x, cp_fault %#x, cp_protect %#x, rptr %u\n",
		    adreno_step, rd(adreno_gpu.base + GPU_WORD(G8_RBBM_STATUS)),
		    rd(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS)),
		    fault, protect_st, rd(adreno_gpu.base + GPU_WORD(G8_CP_RB_RPTR)));
	}
	if (blind) {
		return adreno_space_faulted(&adreno_core_space);
	}
	if (adreno_second_space_is_on) {
		bool second_fault, core_fault;

		sleep_ms(200);
		second_fault = adreno_space_faulted(&adreno_second_space);
		core_fault = adreno_space_faulted(&adreno_core_space);
		return second_fault || !core_fault;
	}
	if (adreno_space_faulted(&adreno_core_space)) {
		return false;
	}
	adreno_announce("submit Gen8 10-dword CP_ME_INIT + CP_BOOTSTRAP_UCODE sequence");
	adreno_ring(0x70970001u);
	adreno_ring(0x08000000u);
	adreno_ring(0x70c80007u);
	adreno_ring(0x0000014bu);
	adreno_ring(0x00000003u);
	adreno_ring(0x20000000u);
	adreno_ring(0x00000002u);
	adreno_ring((uint32_t)(CORE_PWRUP_ADDRESS & 0xffffffffu));
	adreno_ring(0u);
	adreno_ring(0x80000000u);
	if (!adreno_ring_run("bootstrap Gen8 SQE")) {
		return false;
	}
	gen8_llcc_setup();
	printf("adreno: %u: GEN8 3D CORE TAKES COMMANDS\n", adreno_step);
	return true;
}

bool
gen8_step_core_commands(void)
{
	volatile uint32_t *scratch = (volatile uint32_t *)adreno_core_scratch.memory;

	if (!adreno_zap_is_loaded && !gen8_zap_load_now()) {
		return false;
	}
	adreno_announce("exit secure mode, set GMEM protect, patch pwrup_reglist, enable HWCG, and run CP_MEM_WRITE smoke test");
	adreno_ring(0x70e60001u);
	adreno_ring(0u);
	if (!adreno_ring_run("leave secure mode")) {
		return false;
	}
	g8_aperture(0, 1);
	adreno_put(&adreno_gpu, "rb_gmem_protect (BR)", GPU_WORD(0x8e09), 0x12000000u);
	g8_aperture_default();
	if (!gen8_patch_pwrup_reglist()) {
		return false;
	}
	gen8_hwcg_set(true);
	/* Write to +0x10 so we do not clobber RB RPTR shadows at +0x0 / +0x4. */
	adreno_ring_command(CP_MEM_WRITE, 3);
	adreno_ring(CORE_SCRATCH_ADDRESS + 0x10u);
	adreno_ring(0);
	adreno_ring(0x600dc0deu);
	if (!adreno_ring_run("write Gen8 smoke word to memory")) {
		return false;
	}
	adreno_to_memory(adreno_core_scratch.memory, 64);
	printf("adreno: %u: Gen8 scratch[4] reads %#x: %s\n", adreno_step, scratch[4], scratch[4] == 0x600dc0deu ?
	    "GEN8 3D CORE WRITES OUR MEMORY ON COMMAND" : "not what it was told to write");
	return scratch[4] == 0x600dc0deu;
}

/* ---- Gen8 shutdown, stale cleanup, quiesce check, and GX health ------------------------------------ */

bool
gen8_stale_stop(void)
{
	bool rscc_asleep;
	uint32_t cm3_reset, fw_init, rscc_status;

	if (!adreno_gpucc_running(G8_GPUCC_CX_GMU_CBCR) || !adreno_gpucc_running(G8_GPUCC_HUB_CX_INT_CBCR) ||
	    !adreno_gpucc_unhalted(G8_GPUCC_HUB_AON_CBCR) || !adreno_gpucc_unhalted(G8_GPUCC_AHB_CBCR)) {
		printf("adreno: %u: Gen8 GMU clocks are off: CX alone switched off\n", adreno_step);
		adreno_put(&adreno_gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR,
		    rd(adreno_gpucc.base + G8_GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && adreno_cx_is_on(); i++) {
			sleep_us(100);
		}
		adreno_get(&adreno_gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR);
		return true;
	}
	adreno_need(&adreno_gmu);
	adreno_need(&adreno_rscc);
	cm3_reset = g8_gmu_rd(G8_GMU_CM3_SYSRESET_W);
	fw_init = g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W);
	rscc_status = rd(adreno_rscc.base + G8_RSCC_STATUS0_DRV0);
	g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 1);
	rscc_asleep = (rscc_status & G8_RSCC_ASLEEP) != 0;
	if (!rscc_asleep && (cm3_reset == 1u && fw_init == 0u)) {
		/* Cold-reset GMU never booted on this CX cycle (matching gen8_rscc_sleep_sequence bit 0 check). */
		rscc_asleep = true;
	} else if (!rscc_asleep) {
		g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 1);
		hakios_barrier();
		rscc_asleep = adreno_wait_for(&adreno_rscc, G8_RSCC_STATUS0_DRV0, G8_RSCC_ASLEEP, G8_RSCC_ASLEEP, 100);
		g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 0);
	}
	if (!rscc_asleep) {
		printf("adreno: %u: Gen8 stale RSCC did not acknowledge sleep (%#x): leaving SMMU and CX intact\n", adreno_step,
		    rd(adreno_rscc.base + G8_RSCC_STATUS0_DRV0));
		return false;
	}
	/* Halt CX GBIF before touching SMMU or collapsing CX so live DMA cannot hang the bus. */
	adreno_need(&adreno_gbif);
	if (!adreno_core_bus_halt(false)) {
		printf("adreno: %u: Gen8 stale GBIF halt did not acknowledge (%#x): leaving SMMU and CX intact\n", adreno_step,
		    rd(adreno_gbif.base + GBIF_HALT_ACK));
		return false;
	}
	if (adreno_gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR)) {
		if (adreno_smmu_layout()) {
			uint32_t cb_mask = 0x3u;        /* always disable CB0 (3D core) and CB1 (GMU) */

			/* Pass 1: detach all stream matches (incl. Stream 1 on SMR2 -> CB0) BEFORE disabling any CB. */
			for (uint32_t match = 0; match < 3u && match < adreno_smmu_matches; match++) {
				uint32_t smr = rd(adreno_smmu.base + SMMU_SMR(match));
				uint32_t s2cr = rd(adreno_smmu.base + SMMU_S2CR(match));

				if ((smr & SMMU_SMR_VALID) && (s2cr & (3u << 16)) == 0 && (s2cr & 0xffu) < 32u) {
					cb_mask |= 1u << (s2cr & 0xffu);
				}
				adreno_put(&adreno_smmu, "smr", SMMU_SMR(match), 0);
				adreno_put(&adreno_smmu, "s2cr", SMMU_S2CR(match), SMMU_S2CR_FAULT);
			}
			hakios_barrier();
			/* Pass 2: disable CB0, CB1, and any other CB that a valid SMR[0..2] actually targeted. */
			for (uint32_t cb = 0; cb < 32u && cb < adreno_smmu_contexts; cb++) {
				if (cb_mask & (1u << cb)) {
					adreno_put(&adreno_smmu, "cb sctlr",
					    (adreno_smmu_pages + cb) * adreno_smmu_page + SMMU_CB_SCTLR, 0);
				}
			}
		}
	} else {
		printf("adreno: %u: Gen8 SMMU vote clock is off (%#x): skipping SMMU register teardown\n", adreno_step,
		    rd(adreno_gpucc.base + G8_GPUCC_SMMU_VOTE_CBCR));
	}
	adreno_put(&adreno_gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR,
	    rd(adreno_gpucc.base + G8_GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
	for (int i = 0; i < 1000 && adreno_cx_is_on(); i++) {
		sleep_us(100);
	}
	adreno_get(&adreno_gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR);
	adreno_get(&adreno_gpucc, "cx_hw_ctrl", G8_GPUCC_CX_HW_CTRL);
	return true;
}

void
gen8_gmu_power_off(void)
{
	uint32_t slumber[3] = { 0, gen8_active_bw_vote, gen8_active_perf_idx };
	bool power_off = adreno_cx_ours, gbif_halted = true, safe_power_off = true;

	adreno_step = 0;
	adreno_newest_step = ~0u;
	adreno_cx_off = false;
	gen8_smmu_unsafe = false;
	if (adreno_core_runs && adreno_core_is_on && !adreno_gpu_gx_lost && adreno_gpu.base != 0) {
		if (gpu_ifpc != 0 && adreno_gmu.base != 0 &&
		    ((g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE) & G8_GMU_PWR_STATE_MASK) != G8_GMU_PWR_STATE_ACTIVE ||
		    g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W) != 0 || !g8_gx_is_on())) {
			/* GX is collapsed or transitioning under IFPC; skip RBBM_STATUS poll so we never touch powered-off GX MMIO. */
		} else if (adreno_gmu.base == 0 || !g8_gx_is_on()) {
			printf("adreno: Gen8 GX power/clock is not on before shutdown (pwr_clk %#x): skipping RBBM access\n",
			    adreno_gmu.base != 0 ? g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W) : ~0u);
			adreno_gpu_gx_lost = true;
		} else if (adreno_core_stuck) {
			if (adreno_gbif.base == 0 || !adreno_core_bus_halt(true)) {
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
					adreno_gpu_gx_lost = true;
					break;
				}
				if (!(rd(adreno_gpu.base + GPU_WORD(G8_RBBM_STATUS)) & ~1u)) {
					idle = true;
					break;
				}
				sleep_us(100);
			}
			if (!idle && !adreno_gpu_gx_lost) {
				printf("adreno: Gen8 3D core did not go idle before shutdown (rbbm_status %#x)\n",
				    rd(adreno_gpu.base + GPU_WORD(G8_RBBM_STATUS)));
				safe_power_off = false;
			}
		}
	}
	if (adreno_rsc_awake && adreno_rscc.base != 0) {
		for (uint32_t i = 0; i < G8_RSCC_TCS_COUNT; i++) {
			if (!adreno_wait_for(&adreno_rscc, G8_RSCC_TCS_STATUS(i), 1, 1, 2)) {
				printf("adreno: Gen8 RSCC TCS%u did not go idle (%#x)\n", i,
				    rd(adreno_rscc.base + G8_RSCC_TCS_STATUS(i)));
				safe_power_off = false;
			}
		}
	}
	if (adreno_gmu_runs && adreno_gmu.base != 0) {
		g8_gmu_put("cx_pwr_ctr_en", G8_GMU_CX_PWR_CTR_EN_W, 0);
		/* Clear both IFPC/preempt keepalives before HFI_PREPARE_SLUMBER so GMU can collapse GX cleanly. */
		lck_mtx_lock(&g8_keepalive_lock);
		g8_gx_keepalive_refs = 0;
		lck_mtx_unlock(&g8_keepalive_lock);
		g8_gmu_wr(G8_GMU_GMU_PWR_COL_KEEPALIVE, 0u);
		g8_gmu_wr(G8_GMU_PWR_COL_PREEMPT_KEEPALIVE, 0u);
		hakios_barrier();
	}
	if (adreno_core_is_on) {
		if (adreno_gmu.base != 0 && (gen8_boot_slumber_held || gpu_ifpc == 0)) {
			g8_oob_clear(G8_OOB_BOOT_SLUMBER);
		}
		gen8_boot_slumber_held = false;
		adreno_core_is_on = false;
	}
	lck_mtx_lock(&adreno_hfi_lock);
	if (adreno_gmu_talks) {
		if (!adreno_hfi_send("\"Gen8 slumber\"", HFI_PREPARE_SLUMBER, slumber, 3)) {
			printf("adreno: Gen8 HFI_PREPARE_SLUMBER was not acknowledged\n");
			safe_power_off = false;
		}
		g8_gmu_put("ao_ahb_fence_ctrl", G8_GMU_AO_AHB_FENCE_CTRL_W, 0);
		g8_gmu_put("cx_falnext_intf", G8_GMU_CX_FALNEXT_INTF_W, 1);
		if (!g8_gmu_wait(G8_GMU_AO_CX_BUSY_STATUS_W, 1u << 30, 0, 100)) {
			printf("adreno: Gen8 GMU CX busy bit did not clear (%#x)\n", g8_gmu_rd(G8_GMU_AO_CX_BUSY_STATUS_W));
			safe_power_off = false;
		}
		adreno_gmu_talks = false;
	}
	lck_mtx_unlock(&adreno_hfi_lock);
	if (adreno_gmu_runs) {
		if (adreno_gmu.base != 0) {
			g8_gmu_put("cm3_sysreset", G8_GMU_CM3_SYSRESET_W, 1);
			hakios_barrier();
			gen8_saved_gen9 = g8_gmu_rd(G8_GMU_GENERAL_9_W);
		}
		adreno_gmu_runs = false;
		adreno_core_runs = false;
	}
	if (adreno_rsc_awake) {
		if (adreno_gmu.base != 0 && adreno_rscc.base != 0) {
			g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 1);
			hakios_barrier();
			if (!adreno_wait_for(&adreno_rscc, G8_RSCC_STATUS0_DRV0, G8_RSCC_ASLEEP, G8_RSCC_ASLEEP, 100)) {
				printf("adreno: Gen8 RSCC did not acknowledge sleep (%#x)\n",
				    rd(adreno_rscc.base + G8_RSCC_STATUS0_DRV0));
				safe_power_off = false;
			}
			g8_gmu_put("rscc_control_req", G8_GMU_RSCC_CONTROL_REQ_W, 0);
		} else {
			safe_power_off = false;
		}
		adreno_rsc_awake = false;
	}
	if (adreno_zap_is_loaded) {
		adreno_zap_unload();
		adreno_zap_is_loaded = false;
	}
	gen8_llcc_teardown();
	/* GX is already down; halt only CX GBIF (for_good=false) so we never touch RBBM in powered-off GX. */
	if (adreno_gmu_space_is_on || adreno_core_space_is_on || adreno_second_stream_is_on || adreno_second_space_is_on) {
		if (adreno_gbif.base == 0 || !adreno_core_bus_halt(false)) {
			gbif_halted = false;
			safe_power_off = false;
			gen8_smmu_unsafe = true;
			printf("adreno: Gen8 GBIF halt did not acknowledge (%#x): leaving SMMU contexts and CX intact\n",
			    adreno_gbif.base != 0 ? rd(adreno_gbif.base + GBIF_HALT_ACK) : 0u);
		}
	}
	if (gbif_halted &&
	    (adreno_gmu_space_is_on || adreno_core_space_is_on || adreno_second_stream_is_on || adreno_second_space_is_on)) {
		if (adreno_gpucc_answers() && adreno_gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR)) {
			if (adreno_gmu_space_is_on) {
				adreno_space_faulted(&adreno_gmu_space);
				adreno_space_off(&adreno_gmu_space, GMU_MATCH);
				adreno_gmu_space_is_on = false;
				power_off = true;
			}
			if (adreno_second_space_is_on) {
				adreno_space_faulted(&adreno_second_space);
				adreno_space_off(&adreno_second_space, SECOND_MATCH);
				adreno_second_space_is_on = false;
				power_off = true;
			}
			if (adreno_second_stream_is_on) {
				adreno_put(&adreno_smmu, "smr", SMMU_SMR(SECOND_MATCH), 0);
				adreno_put(&adreno_smmu, "s2cr", SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT);
				adreno_second_stream_is_on = false;
				power_off = true;
			}
			if (adreno_core_space_is_on) {
				adreno_space_faulted(&adreno_core_space);
				adreno_space_off(&adreno_core_space, CORE_MATCH);
				adreno_core_space_is_on = adreno_core_runs = false;
				power_off = true;
			}
		} else {
			printf("adreno: Gen8 SMMU vote clock off during shutdown: leaving contexts and CX intact\n");
			safe_power_off = false;
			gen8_smmu_unsafe = true;
		}
	}
	if (adreno_gmu.base != 0) {
		g8_gmu_wr(G8_GMU_GMU2HOST_INTR_MASK_W, 0xffffffffu);
		g8_gmu_wr(G8_GMU_AO_HOST_INTR_MASK_W, 0xffffffffu);
	}
	if (adreno_cx_misc.base != 0) {
		wr(adreno_cx_misc.base + G8_CX_MISC_HOST_INTR_MASK, 0);
	}
	if (power_off && safe_power_off && adreno_gpucc_answers()) {
		static const uint32_t branches[] = {
			G8_GPUCC_SMMU_VOTE_CBCR, G8_GPUCC_CX_GMU_CBCR, G8_GPUCC_MEMNOC_GFX_CBCR,
			G8_GPUCC_HUB_CX_INT_CBCR, G8_GPUCC_CXO_CBCR, G8_GPUCC_AHB_CBCR,
		};

		for (unsigned i = 0; i < sizeof(branches) / sizeof(branches[0]); i++) {
			wr(adreno_gpucc.base + branches[i], rd(adreno_gpucc.base + branches[i]) & ~CBCR_ENABLE);
		}
		adreno_put(&adreno_gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR,
		    rd(adreno_gpucc.base + G8_GPUCC_CX_GDSCR) | GDSC_SW_COLLAPSE);
		for (int i = 0; i < 1000 && adreno_cx_is_on(); i++) {
			sleep_us(100);
		}
		adreno_get(&adreno_gpucc, "cx_gdscr", G8_GPUCC_CX_GDSCR);
		adreno_get(&adreno_gpucc, "cx_hw_ctrl", G8_GPUCC_CX_HW_CTRL);
		adreno_cx_off = !adreno_cx_is_on();
		adreno_cx_ours = false;
	} else if (power_off && !safe_power_off) {
		printf("adreno: Gen8 shutdown unconfirmed: keeping GPUCC clocks and CX powered to avoid bus hang\n");
	}
	if (adreno_cx_off) {
		if (adreno_gcc_ours.memnoc) {
			adreno_put(&adreno_gcc, "gpu_gemnoc_gfx", G8_GCC_GPU_GEMNOC_GFX_CBCR,
			    rd(adreno_gcc.base + G8_GCC_GPU_GEMNOC_GFX_CBCR) & ~CBCR_ENABLE);
		}
		if (adreno_gcc_ours.pll_vote) {
			adreno_put(&adreno_gcc, "pll votes", GCC_PLL_VOTE,
			    rd(adreno_gcc.base + GCC_PLL_VOTE) & ~GCC_PLL_VOTE_GPU_DIV);
		}
		if (adreno_gcc_ours.pll_main_vote) {
			adreno_put(&adreno_gcc, "pll main vote", GCC_PLL_VOTE,
			    rd(adreno_gcc.base + GCC_PLL_VOTE) & ~GCC_PLL_VOTE_GPU_MAIN);
		}
		if (gen8_gcc_ahb_ours) {
			adreno_put(&adreno_gcc, "qmip_gpu_ahb", G8_GCC_QMIP_GPU_AHB_CBCR,
			    rd(adreno_gcc.base + G8_GCC_QMIP_GPU_AHB_CBCR) & ~CBCR_ENABLE);
			gen8_gcc_ahb_ours = false;
		}
		if (gen8_gcc_cfg_ahb_ours) {
			adreno_put(&adreno_gcc, "gpu_cfg_ahb", G8_GCC_GPU_CFG_AHB_CBCR,
			    rd(adreno_gcc.base + G8_GCC_GPU_CFG_AHB_CBCR) & ~CBCR_ENABLE);
			gen8_gcc_cfg_ahb_ours = false;
		}
		bzero(&adreno_gcc_ours, sizeof(adreno_gcc_ours));
	}
}

/* Quiet, allocation-free check used during panic/loader_return quiesce before touching Gen8 SMMU MMIO. */
bool
g8_smmu_clock_on_quiet(void)
{
	uint32_t cfg, qmip;

	if (adreno_gcc.base == 0 || adreno_gpucc.base == 0) {
		return false;
	}
	cfg = rd(adreno_gcc.base + G8_GCC_GPU_CFG_AHB_CBCR);
	qmip = rd(adreno_gcc.base + G8_GCC_QMIP_GPU_AHB_CBCR);
	if (!(cfg & CBCR_ENABLE) || ((cfg & CBCR_OFF) && !(cfg & CBCR_HWCG)) ||
	    !(qmip & CBCR_ENABLE) || ((qmip & CBCR_OFF) && !(qmip & CBCR_HWCG))) {
		return false;
	}
	return adreno_cx_is_on() && adreno_gpucc_cbcr_on(G8_GPUCC_SMMU_VOTE_CBCR);
}

bool
gen8_gx_on(const char *when)
{
	uint32_t status;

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
		adreno_gpu_gx_lost = true;
		printf("adreno: gpu: GEN8 GMU UNHEALTHY UNDER IFPC (%s, submission %u): fw_init %#x, gmu2host %#x, "
		    "rpmh_pwr_state %#x, pwr_clk %#x, cx_busy %#x, fence %#x\n", when, adreno_gpu_fence, fw_init, gmu_intr,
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
			    when, adreno_gpu_fence, status, again, 10 * (i + 1));
			return true;
		}
	}
	adreno_gpu_gx_lost = true;
	printf("adreno: gpu: GEN8 3D CORE LOST GX POWER/CLOCK (%s, submission %u): pwr_clk %#x, cx_busy %#x, "
	    "gmu2host %#x, fence %#x, fw_init %#x\n", when, adreno_gpu_fence, status,
	    g8_gmu_rd(G8_GMU_AO_CX_BUSY_STATUS_W), g8_gmu_rd(G8_GMU_GMU2HOST_INTR_INFO_W),
	    g8_gmu_rd(G8_GMU_AHB_FENCE_STATUS_W), g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W));
	return false;
}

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
uint32_t gpu8_preempt_arg = 0;          /* boot-arg gpu8_preempt=1 (or 2 for SMMU info); default 0 (safe opt-in) */
/*
 * boot-arg gpu8_preempt_ib=1: mid-submission IB1LIST markers (default 0).
 * g8_preempt_trigger() uses G8_SWITCH_SKIP_SAVE_RESTORE (NON_PRIV_SAVE_ADDR /
 * GMEM_SAVE_RESTORE_ADDR unprogrammed), so mid-IB1-list preemption risks
 * clobbering live pipeline/blend/GMEM state; default 0 switches rings cleanly
 * at end-of-submission CP_CONTEXT_SWITCH_YIELD (g8_ring_yield(1)).
 */
static uint32_t gpu8_preempt_ib = 0;
static uint32_t gpu8_preempt_post = 1;  /* boot-arg gpu8_preempt_post=1: perfctr SRAM clear postamble */
bool gen8_preempt_on;
volatile bool gen8_preempt_halted;
struct gpu_block g8_core_record[G8_PREEMPT_RINGS];
static struct gpu_block g8_core_smmu_info, g8_core_postamble;
static uint32_t g8_postamble_words;
uint32_t g8_preempt_state;
static uint32_t g8_cur_ring, g8_next_ring;
static bool g8_restore_wptr[G8_PREEMPT_RINGS];
uint32_t g8_last_ticket[G8_PREEMPT_RINGS];
static uint32_t g8_ring_count[G8_PREEMPT_RINGS];
static uint32_t g8_ring_timed[G8_PREEMPT_RINGS];
uint32_t g8_submit_ring;
static uint64_t g8_preempt_began;
static int g8_preempt_poller;
uint32_t g8_preempt_running;
static LCK_GRP_DECLARE(g8_preempt_group, "hakios-adreno-preempt");
static LCK_MTX_DECLARE(g8_preempt_lock, &g8_preempt_group);
static struct gpu_block *const g8_ring_blocks[G8_PREEMPT_RINGS] = { &adreno_core_ring, &adreno_core_ring1 };
static uint32_t *const g8_ring_ats[G8_PREEMPT_RINGS] = { &adreno_ring_at, &adreno_ring1_at };
static struct {
	uint64_t since, switching, longest;
	uint32_t triggered, completed, faulted, submitted[G8_PREEMPT_RINGS], full[G8_PREEMPT_RINGS];
} g8_preempt_stat;

static inline void
g8_ring_select(uint32_t r)
{
	adreno_ring_cur_block = g8_ring_blocks[r];
	adreno_ring_cur_pos = g8_ring_ats[r];
}

static inline void
g8_ring_thread(uint32_t what)
{
	adreno_ring_command(CP_THREAD_CONTROL, 1);
	adreno_ring(what);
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

bool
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
		adreno_to_memory((vm_offset_t)rec, sizeof(*rec));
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
		(void)rd(adreno_gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_CNTL));
	}
}

static bool
g8_preempt_poll(void)
{
	if (!os_atomic_load(&gen8_preempt_on, acquire) || gen8_preempt_halted || adreno_gpu_gx_lost) {
		return false;
	}
	if (g8_preempt_state == G8_PREEMPT_TRIGGERED) {
		uint64_t now = mach_absolute_time(), ns = 0;
		uint32_t cntl = rd(adreno_gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_CNTL));

		absolutetime_to_nanoseconds(now - g8_preempt_began, &ns);
		if ((cntl & G8_SWITCH_STOP) != 0) {
			if (ns < (uint64_t)G8_PREEMPT_WATCHDOG_S * NSEC_PER_SEC) {
				return true;
			}
			g8_preempt_state = G8_PREEMPT_FAULTED;
			g8_preempt_stat.faulted++;
			printf("adreno: gpu: Gen8 PREEMPTION FAULTED: switch ring %u -> %u hung >%us (cntl %#x, level %#x, int %#x)\n",
			    g8_cur_ring, g8_next_ring, G8_PREEMPT_WATCHDOG_S, cntl,
			    rd(adreno_gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_LEVEL_STATUS)),
			    rd(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS)));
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

bool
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
	adreno_ring_command(CP_SET_PSEUDO_REG, 12);
	adreno_ring(G8_PSEUDO_SMMU_INFO);
	adreno_ring(0);
	adreno_ring(0);
	adreno_ring(G8_PSEUDO_NON_SECURE_SAVE_ADDR);
	adreno_ring(CORE_RECORD_ADDRESS(r));
	adreno_ring(0);
	adreno_ring(G8_PSEUDO_NON_PRIV_SAVE_ADDR);
	adreno_ring(0);
	adreno_ring(0);
	adreno_ring(G8_PSEUDO_COUNTER);
	adreno_ring(0);
	adreno_ring(0);
	adreno_ring_command(CP_SET_AMBLE, 3);
	adreno_ring(CORE_POSTAMBLE_ADDRESS);
	adreno_ring(0);
	adreno_ring(g8_postamble_words | (G8_KMD_AMBLE_TYPE << 20));
}

static void
g8_ring_yield(uint32_t data)
{
	adreno_ring_command(CP_CONTEXT_SWITCH_YIELD, 4);
	adreno_ring(0);
	adreno_ring(0);
	adreno_ring(data);
	adreno_ring(0);
}

static void
g8_ring_flush(uint32_t r)
{
	adreno_to_memory(g8_ring_blocks[r]->memory, g8_ring_blocks[r]->size);
	if (!g8_preempt_in_flight() && g8_cur_ring == r) {
		(void)g8_fenced_write(G8_CP_RB_WPTR, *g8_ring_ats[r], G8_AHB_FENCE_WRITEDROPPED0);
	} else {
		g8_restore_wptr[r] = true;
	}
}

void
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
	if (!adreno_block_new(&adreno_core_space, &adreno_core_ring1, CORE_RING1_ADDRESS, CORE_RING_SIZE, adreno_pte_core()) ||
	    !adreno_block_new(&adreno_core_space, &g8_core_smmu_info, CORE_SMMU_INFO_ADDRESS, 0x1000u * G8_PREEMPT_RINGS,
	    adreno_pte_gmu() | PTE_READ_ONLY) ||
	    !adreno_block_new(&adreno_core_space, &g8_core_postamble, CORE_POSTAMBLE_ADDRESS, 0x1000u,
	    adreno_pte_gmu() | PTE_READ_ONLY) ||
	    !adreno_block_new(&adreno_core_space, &g8_core_record[0], CORE_RECORD_ADDRESS(0), PREEMPT_RECORD_SIZE,
	    adreno_pte_gmu()) ||
	    !adreno_block_new(&adreno_core_space, &g8_core_record[1], CORE_RECORD_ADDRESS(1), PREEMPT_RECORD_SIZE,
	    adreno_pte_gmu())) {
		printf("adreno: Gen8 preemption: allocation failed; staying on single ring\n");
		goto fail;
	}
	for (uint32_t i = 0; i < adreno_core_space.table_count; i++) {
		adreno_to_memory((vm_offset_t)adreno_core_space.tables[i].table, 4096);
	}
	for (uint32_t r = 0; r < G8_PREEMPT_RINGS; r++) {
		struct g8_preempt_record *rec = (struct g8_preempt_record *)g8_core_record[r].memory;
		struct g8_cp_smmu_info *info = (struct g8_cp_smmu_info *)(g8_core_smmu_info.memory + 0x1000u * r);

		info->magic = G8_SMMU_INFO_MAGIC;
		info->ttbr0 = adreno_core_space.tables[0].phys;
		info->asid = 0xdecafbadu;
		info->context_idr = 0;
		info->context_bank = adreno_core_space.context;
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
		adreno_to_memory(g8_core_record[r].memory, 4096);
	}
	adreno_to_memory(g8_core_smmu_info.memory, g8_core_smmu_info.size);

	postamble = (volatile uint32_t *)g8_core_postamble.memory;
	postamble[count++] = 7u << 28 | 3u | adreno_odd_parity(3u) << 15 | CP_REG_RMW << 16 |
	    adreno_odd_parity(CP_REG_RMW) << 23;
	postamble[count++] = G8_RBBM_PERFCTR_SRAM_INIT_CMD;
	postamble[count++] = 0;
	postamble[count++] = 1;
	postamble[count++] = 7u << 28 | 6u | adreno_odd_parity(6u) << 15 | CP_WAIT_REG_MEM << 16 |
	    adreno_odd_parity(CP_WAIT_REG_MEM) << 23;
	postamble[count++] = 3u;
	postamble[count++] = G8_RBBM_PERFCTR_SRAM_INIT_STATUS;
	postamble[count++] = 0;
	postamble[count++] = 1;
	postamble[count++] = 1;
	postamble[count++] = 0;
	g8_postamble_words = count;
	if (!gpu8_preempt_post) {
		postamble[0] = 7u << 28 | (count - 1u) | adreno_odd_parity(count - 1u) << 15 | CP_NOP << 16 |
		    adreno_odd_parity(CP_NOP) << 23;
	}
	adreno_to_memory(g8_core_postamble.memory, g8_core_postamble.size);

	adreno_need(&adreno_gpu);
	if (adreno_gpu.base != 0) {
		saved_smmu_info = (uint64_t)rd(adreno_gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO)) |
		    ((uint64_t)rd(adreno_gpu.base + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO) + 4u) << 32);
		g8_aperture(0, 1);
		saved_gmem_sr_en = rd(adreno_gpu.base + GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE));
		g8_aperture_default();
	}
	hw_touched = true;
	adreno_put64(&adreno_gpu, "cp_ctx_switch_smmu_info", GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO), 0ull);
	g8_aperture(0, 1);
	adreno_put(&adreno_gpu, "rb_ctx_switch_gmem_sr_en", GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE), 1u);
	g8_aperture_default();
	(void)gen8_patch_pwrup_reglist();

	g8_preempt_state = G8_PREEMPT_NONE;
	g8_cur_ring = 0;
	adreno_ring1_at = 0;
	g8_last_ticket[0] = g8_last_ticket[1] = 0;
	g8_ring_count[0] = g8_ring_count[1] = 0;
	g8_ring_timed[0] = g8_ring_timed[1] = 0;
	g8_restore_wptr[0] = g8_restore_wptr[1] = false;
	gen8_preempt_halted = false;

	{
		uint32_t prev_sent = adreno_ring_sent;

		/*
		 * Matches msm_kgsl.ko:gen8_rb_start (0x52898..0x52950): emit CP_SET_PSEUDO_REG,
		 * CP_SET_AMBLE, and CP_CONTEXT_SWITCH_YIELD directly in privileged ring mode
		 * (CP_APRIV_CNTL_PIPE = 0x6f) without turning off CP_SET_PROTECTED_MODE.
		 */
		g8_ring_select(0);
		g8_ring_pseudo_regs(0);
		g8_ring_yield(0);
		if (!adreno_ring_run("enable Gen8 2-ring preemption (a8xx_preempt_start)")) {
			/*
			 * If ring_send() succeeded (ring_sent advanced), the CP may still be executing
			 * CP_SET_PSEUDO_REG / CP_SET_AMBLE or holding the IOVAs. Keep the mappings pinned
			 * rather than unmapping/freeing them underneath an active or wedged CP.
			 */
			if (adreno_ring_sent != prev_sent) {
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
		adreno_ring_command(CP_SET_PSEUDO_REG, 12);
		adreno_ring(G8_PSEUDO_SMMU_INFO);
		adreno_ring(0);
		adreno_ring(0);
		adreno_ring(G8_PSEUDO_NON_SECURE_SAVE_ADDR);
		adreno_ring(0);
		adreno_ring(0);
		adreno_ring(G8_PSEUDO_NON_PRIV_SAVE_ADDR);
		adreno_ring(0);
		adreno_ring(0);
		adreno_ring(G8_PSEUDO_COUNTER);
		adreno_ring(0);
		adreno_ring(0);
		adreno_ring_command(CP_SET_AMBLE, 3);
		adreno_ring(0);
		adreno_ring(0);
		adreno_ring(G8_KMD_AMBLE_TYPE << 20);
		if (!adreno_ring_run("clear Gen8 preemption pseudo regs after setup failure")) {
			safe_to_free = false;
			printf("adreno: Gen8 preemption: failed to clear CP pseudo regs; keeping buffers pinned to avoid SMMU UAF\n");
		}
	}
	if (safe_to_free) {
		if (hw_touched) {
			adreno_put64(&adreno_gpu, "cp_ctx_switch_smmu_info", GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO), saved_smmu_info);
			g8_aperture(0, 1);
			adreno_put(&adreno_gpu, "rb_ctx_switch_gmem_sr_en", GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE),
			    saved_gmem_sr_en);
			g8_aperture_default();
			(void)gen8_patch_pwrup_reglist();
		}
		adreno_block_free(&adreno_core_space, &g8_core_record[1]);
		adreno_block_free(&adreno_core_space, &g8_core_record[0]);
		adreno_block_free(&adreno_core_space, &g8_core_postamble);
		adreno_block_free(&adreno_core_space, &g8_core_smmu_info);
		adreno_block_free(&adreno_core_space, &adreno_core_ring1);
		if (adreno_core_space_is_on && adreno_smmu.base != 0) {
			uint32_t context = adreno_smmu_context(&adreno_core_space);

			wr(adreno_smmu.base + context + SMMU_CB_TLBIASID, adreno_core_space.context);
			wr(adreno_smmu.base + context + SMMU_CB_TLBSYNC, 1);
			for (int i = 0; i < 1000 && (rd(adreno_smmu.base + context + SMMU_CB_TLBSTATUS) & 1); i++) {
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

bool
hakios_gpu_preempt_active(void)
{
	return os_atomic_load(&gen8_preempt_on, acquire);
}

void
gen8_preempt_times(const uint32_t under[6])
{
	adreno_to_memory(adreno_core_scratch.memory, 4096);
	for (uint32_t r = 0; r < G8_PREEMPT_RINGS; r++) {
		volatile uint64_t *times = (volatile uint64_t *)(adreno_core_scratch.memory + G8_RING_TIMES_AT(r));
		uint32_t done_cnt = g8_ring_count[r];
		uint32_t done_fence = *(volatile uint32_t *)(adreno_core_scratch.memory + G8_RING_FENCE_AT(r));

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
				adreno_gpu_timed_by[by]++;
				adreno_gpu_ticks += ticks;
				os_atomic_add(&adreno_gpu_total_ticks, ticks, relaxed);
				adreno_gpu_timed_count++;
				gpu_gov_note_frame_us_at((uint32_t)MIN(0xffffffffull, ticks * 10ull / 192ull),
				    times[2 * slot + 1] * 10ull / 192ull);
			}
		}
	}
}

uint32_t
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
	adreno_gpu_times();
	ticket = adreno_gpu_fence + 1u;
	if ((ticket & 1u) != r) {
		ticket++;
	}
	if (ticket == 0) {
		ticket = 2u;
	}
	adreno_gpu_fence = ticket;
	g8_last_ticket[r] = ticket;
	slot = g8_ring_count[r]++ % GPU_TIMES;
	g8_preempt_stat.submitted[r]++;

	g8_ring_select(r);
	g8_ring_thread(G8_SYNC_THREADS | G8_THREAD_BR);
	g8_ring_pseudo_regs(r);
	adreno_ring_command(CP_REG_TO_MEM, 3);
	adreno_ring(G8_CP_ALWAYS_ON_COUNTER | 2u << 18 | 1u << 30);
	adreno_ring(CORE_SCRATCH_ADDRESS + G8_RING_TIMES_AT(r) + 16u * slot);
	adreno_ring(0);
	g8_ring_thread(G8_THREAD_BOTH);
	adreno_ring_command(CP_SET_MARKER, 1);
	adreno_ring(G8_MARKER_IFPC_OFF);
	if (gpu8_preempt_ib) {
		adreno_ring_command(CP_SET_MARKER, 1);
		adreno_ring(G8_MARKER_IB1LIST_START);
	}
	for (uint32_t i = 0; i < count; i++) {
		adreno_ring_command(CP_INDIRECT_BUFFER, 3);
		adreno_ring((uint32_t)addresses[i]);
		adreno_ring((uint32_t)(addresses[i] >> 32));
		adreno_ring(words[i]);
	}
	if (gpu8_preempt_ib) {
		adreno_ring_command(CP_SET_MARKER, 1);
		adreno_ring(G8_MARKER_IB1LIST_END);
	}
	adreno_ring_register(G8_CP_SCRATCH_GLOBAL_REG(2), ticket);
	g8_ring_thread(G8_THREAD_BR);
	adreno_ring_command(CP_EVENT_WRITE, 1);
	adreno_ring(EVENT_INVALIDATE_DEPTH);
	adreno_ring_command(CP_EVENT_WRITE, 1);
	adreno_ring(EVENT_INVALIDATE_COLOR);
	g8_ring_thread(G8_THREAD_BV);
	adreno_ring_command(CP_EVENT_WRITE, 4);
	adreno_ring(G8_EVENT_CACHE_CLEAN_TS);
	adreno_ring(CORE_SCRATCH_ADDRESS + G8_RING_FENCE_AT(r) + 8u);
	adreno_ring(0);
	adreno_ring(ticket);
	g8_ring_thread(G8_THREAD_BR);
	adreno_ring_command(CP_WAIT_TIMESTAMP, 4);
	adreno_ring(0);
	adreno_ring(CORE_SCRATCH_ADDRESS + G8_RING_FENCE_AT(r) + 8u);
	adreno_ring(0);
	adreno_ring(ticket);
	adreno_ring_command(CP_REG_TO_MEM, 3);
	adreno_ring(G8_CP_ALWAYS_ON_COUNTER | 2u << 18 | 1u << 30);
	adreno_ring(CORE_SCRATCH_ADDRESS + G8_RING_TIMES_AT(r) + 16u * slot + 8u);
	adreno_ring(0);
	adreno_ring_command(CP_EVENT_WRITE, 4);
	adreno_ring(os_atomic_load(&adreno_gpu_irq_armed, acquire) != 0 ?
	    G8_EVENT_CACHE_CLEAN_TS_IRQ : G8_EVENT_CACHE_CLEAN_TS);
	adreno_ring(CORE_SCRATCH_ADDRESS + G8_RING_FENCE_AT(r));
	adreno_ring(0);
	adreno_ring(ticket);
	g8_ring_thread(G8_THREAD_BOTH);
	adreno_ring_command(CP_SET_MARKER, 1);
	adreno_ring(G8_MARKER_IFPC_ON);
	g8_ring_yield(1);
	g8_ring_select(0);
	g8_ring_flush(r);
	g8_preempt_trigger();
	lck_mtx_unlock(&g8_preempt_lock);
	thread_wakeup((event_t)&g8_preempt_poller);
	os_atomic_store(&adreno_gpu_committed_fence, ticket, release);
	os_atomic_store(&adreno_gpu_last_submit_at, mach_absolute_time(), release);
	os_atomic_inc(&adreno_gpu_submit_seq, release);
	gpu_gov_signal();
	return ticket;
}

void
gen8_emit_single_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count, uint32_t fence)
{
	/*
	 * Gen8 concurrent-binning (BR/BV) single-ring submission wrapper: Turnip A840 emits
	 * BR+BV packets inside every IB1, so the ring must bracket IBs with CP_THREAD_CONTROL
	 * (THREAD_BOTH) + IFPC_OFF/ON and synchronize BV completion via G8_BV_FENCE_AT before
	 * BR records end timestamp and publishes the submission fence at GPU_FENCE_AT.
	 */
	g8_ring_thread(G8_SYNC_THREADS | G8_THREAD_BR);
	adreno_ring_time(fence, 0);
	g8_ring_thread(G8_THREAD_BOTH);
	adreno_ring_command(CP_SET_MARKER, 1);
	adreno_ring(G8_MARKER_IFPC_OFF);
	for (uint32_t i = 0; i < count; i++) {
		adreno_ring_command(CP_INDIRECT_BUFFER, 3);
		adreno_ring((uint32_t)addresses[i]);
		adreno_ring((uint32_t)(addresses[i] >> 32));
		adreno_ring(words[i]);
	}
	adreno_ring_register(G8_CP_SCRATCH_GLOBAL_REG(2), fence);
	g8_ring_thread(G8_THREAD_BR);
	adreno_ring_command(CP_EVENT_WRITE, 1);
	adreno_ring(EVENT_INVALIDATE_DEPTH);
	adreno_ring_command(CP_EVENT_WRITE, 1);
	adreno_ring(EVENT_INVALIDATE_COLOR);
	g8_ring_thread(G8_THREAD_BV);
	adreno_ring_command(CP_EVENT_WRITE, 4);
	adreno_ring(G8_EVENT_CACHE_CLEAN_TS);
	adreno_ring(CORE_SCRATCH_ADDRESS + G8_BV_FENCE_AT);
	adreno_ring(0);
	adreno_ring(fence);
	g8_ring_thread(G8_THREAD_BR);
	adreno_ring_command(CP_WAIT_TIMESTAMP, 4);
	adreno_ring(0);
	adreno_ring(CORE_SCRATCH_ADDRESS + G8_BV_FENCE_AT);
	adreno_ring(0);
	adreno_ring(fence);
	if (adreno_gpu_exact) {
		adreno_ring_command(CP_WAIT_FOR_IDLE, 0);
	}
	adreno_ring_time(fence, 1);
	adreno_ring_command(CP_EVENT_WRITE, 4);
	adreno_ring(os_atomic_load(&adreno_gpu_irq_armed, acquire) != 0 ?
	    G8_EVENT_CACHE_CLEAN_TS_IRQ : G8_EVENT_CACHE_CLEAN_TS);
	adreno_ring(CORE_SCRATCH_ADDRESS + GPU_FENCE_AT);
	adreno_ring(0);
	adreno_ring(fence);
	g8_ring_thread(G8_THREAD_BOTH);
	adreno_ring_command(CP_SET_MARKER, 1);
	adreno_ring(G8_MARKER_IFPC_ON);
}

/* ---- Gen8 diagnostics (IB readback, hang report, IFPC minute stats) -------------------------------- */

void
gen8_gpu_ib(uint64_t ib[2])
{
	if (!g8_gx_keepalive_acquire()) {
		ib[0] = ib[1] = 0;
		return;
	}
	/* G8_CP_IB1/IB2_* are per-pipe aperture registers; reading under PIPE_NONE returns 0xdeafbead. */
	g8_aperture(0, 1);
	ib[0] = rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_REM_SIZE)) != 0 ?
	    (uint64_t)rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_BASE) + 4) << 32 |
	    rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_BASE)) : 0;
	ib[1] = rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_REM_SIZE)) != 0 ?
	    (uint64_t)rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_BASE) + 4) << 32 |
	    rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_BASE)) : 0;
	g8_aperture_default();
	g8_gx_keepalive_release();
}

void
gen8_gpu_report(const char *why, uint32_t context)
{
	uint32_t done_br = adreno_core_scratch.memory != 0 ? g8_scratch_word(GPU_FENCE_AT) : 0;
	uint32_t done_bv = adreno_core_scratch.memory != 0 ? g8_scratch_word(G8_BV_FENCE_AT) : 0;
	uint32_t cp_int_global;
	uint32_t br_fault, br_int, br_protect, br_sqe, br_ib1_rem, br_ib2_rem;
	uint32_t bv_fault, bv_int, bv_protect, bv_sqe, bv_ib1_rem, bv_ib2_rem;
	uint64_t br_ib1, br_ib2, bv_ib1, bv_ib2;

	if (!g8_gx_keepalive_acquire()) {
		printf("adreno: gpu: %s (Gen8): GX fenced/IFPC (fence_ctrl %#x, pwr_state %#x, pwr_clk %#x); "
		    "submission %u, done BR %u BV %u, shadow rptr %u wptr %u\n", why,
		    g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W), g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE),
		    g8_gmu_rd(G8_GMU_PWR_CLK_STATUS_W), adreno_gpu_fence, done_br, done_bv,
		    adreno_core_scratch.memory != 0 ? g8_scratch_word(G8_RPTR_AT(0)) : 0u, adreno_ring_at);
		adreno_step = 0;
		if (adreno_space_faulted(&adreno_core_space)) {
			wr(adreno_smmu.base + context + SMMU_CB_FSR, SMMU_FSR_ALL);
		}
		return;
	}
	cp_int_global = rd(adreno_gpu.base + GPU_WORD(G8_CP_INTERRUPT_STATUS_GLOBAL));

	g8_aperture(0, 1);
	br_fault = rd(adreno_gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE));
	br_int = rd(adreno_gpu.base + GPU_WORD(G8_CP_INTERRUPT_STATUS_PIPE));
	br_protect = rd(adreno_gpu.base + GPU_WORD(G8_CP_PROTECT_STATUS_PIPE));
	br_sqe = rd(adreno_gpu.base + GPU_WORD(G8_CP_SQE_STATUS_PIPE));
	br_ib1 = (uint64_t)rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_BASE) + 4) << 32 |
	    rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_BASE));
	br_ib1_rem = rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_REM_SIZE));
	br_ib2 = (uint64_t)rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_BASE) + 4) << 32 |
	    rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_BASE));
	br_ib2_rem = rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_REM_SIZE));

	g8_aperture(0, 2);
	bv_fault = rd(adreno_gpu.base + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE));
	bv_int = rd(adreno_gpu.base + GPU_WORD(G8_CP_INTERRUPT_STATUS_PIPE));
	bv_protect = rd(adreno_gpu.base + GPU_WORD(G8_CP_PROTECT_STATUS_PIPE));
	bv_sqe = rd(adreno_gpu.base + GPU_WORD(G8_CP_SQE_STATUS_PIPE));
	bv_ib1 = (uint64_t)rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_BASE) + 4) << 32 |
	    rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_BASE));
	bv_ib1_rem = rd(adreno_gpu.base + GPU_WORD(G8_CP_IB1_REM_SIZE));
	bv_ib2 = (uint64_t)rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_BASE) + 4) << 32 |
	    rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_BASE));
	bv_ib2_rem = rd(adreno_gpu.base + GPU_WORD(G8_CP_IB2_REM_SIZE));
	g8_aperture_default();

	printf("adreno: gpu: %s (Gen8): submission %u, done BR %u BV %u; ring rptr %u bv_rptr %u wptr %u; "
	    "status %#x, rbbm_int %#x, cp_int_global %#x\n", why, adreno_gpu_fence, done_br, done_bv,
	    rd(adreno_gpu.base + GPU_WORD(G8_CP_RB_RPTR)), rd(adreno_gpu.base + GPU_WORD(G8_CP_RB_RPTR_BV)), adreno_ring_at,
	    rd(adreno_gpu.base + GPU_WORD(G8_RBBM_STATUS)), rd(adreno_gpu.base + GPU_WORD(G8_RBBM_INT_0_STATUS)), cp_int_global);
	g8_gx_keepalive_release();
	printf("adreno: gpu:   BR: fault %#x int %#x protect %#x sqe %#x; IB1 %#llx (%u rem), IB2 %#llx (%u rem)\n",
	    br_fault, br_int, br_protect, br_sqe, br_ib1, br_ib1_rem, br_ib2, br_ib2_rem);
	printf("adreno: gpu:   BV: fault %#x int %#x protect %#x sqe %#x; IB1 %#llx (%u rem), IB2 %#llx (%u rem)\n",
	    bv_fault, bv_int, bv_protect, bv_sqe, bv_ib1, bv_ib1_rem, bv_ib2, bv_ib2_rem);
	adreno_step = 0;
	if (adreno_space_faulted(&adreno_core_space)) {
		wr(adreno_smmu.base + context + SMMU_CB_FSR, SMMU_FSR_ALL);
	}
}

void
gen8_adreno_minute(const int32_t tenths[2])
{
	uint32_t fence_ctrl = g8_gmu_rd(G8_GMU_AO_AHB_FENCE_CTRL_W);
	uint32_t pwr_state = g8_gmu_rd(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE);
	uint32_t lo = g8_gmu_rd(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_L);
	uint32_t hi = g8_gmu_rd(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_H);
	uint64_t ifpc_ms = (((uint64_t)hi << 32) | lo) / 19200ull;
	uint32_t opp_eff = 0, opp_mid = 0, opp_high = 0, opp_ramps = 0;

	gpu_gov_opp_buckets(&opp_eff, &opp_mid, &opp_high, &opp_ramps);
	printf("adreno: the GPU's sensors read %d.%d and %d.%d degrees; its clock is set to %u MHz; GX: %s (IFPC %llu ms; irq %llu/%llu/%llu; opp %u/%u/%u ramps %u)\n",
	    tenths[0] / 10, tenths[0] % 10 < 0 ? -(tenths[0] % 10) : tenths[0] % 10,
	    tenths[1] / 10, tenths[1] % 10 < 0 ? -(tenths[1] % 10) : tenths[1] % 10,
	    adreno_core_khz / 1000,
	    (fence_ctrl != 0 || (pwr_state & G8_GMU_PWR_STATE_MASK) != G8_GMU_PWR_STATE_ACTIVE) ? "IFPC" : "active",
	    ifpc_ms,
	    os_atomic_load(&adreno_gpu_irq_count, relaxed),
	    os_atomic_load(&adreno_gpu_irq_wakes, relaxed),
	    os_atomic_load(&adreno_gpu_fallback_polls, relaxed),
	    opp_eff, opp_mid, opp_high, opp_ramps);
}
