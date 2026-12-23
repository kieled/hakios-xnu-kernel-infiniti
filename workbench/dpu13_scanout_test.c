/*
 * Host unit tests for Qualcomm DPU 13.0 dual-pipe SSPP v13 + QSEED3lite v3.5 scanout math
 * (drivers/board/dpu13_scanout.h): PE_OVERRIDE, SRC_IMG_SIZE, cross-seam overfetch,
 * C_hw = 7 sample-law continuity & mirror symmetry, 1:1 bypass, narrow/odd clamps, and bounds.
 *
 *   dpu13_scanout_test SCENARIO
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "board/dpu13_scanout.h"

static inline double
dabs(double x)
{
	return x < 0.0 ? -x : x;
}

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static double
hw_sample_x(const struct dpu13_pipe_cfg *c, uint32_t out_x)
{
	const double src_x = (double)(c->src_xy & 0xffffu);
	const double left_ftch = (double)((c->sw_pix_ext_lr >> 8) & 0xffu);
	const double preload_x = (double)(c->qseed_preload & 0x7fu);
	const double phase = (double)c->qseed_phase_init_x + (double)out_x * (double)c->qseed_step_x;

	/* QSEED3lite v3.5 HW sample law (C_hw = K_H - H_MARGIN = 12 - 5 = 7, proven on SM8850 CWB silicon) */
	return src_x - left_ftch + (preload_x - (double)DPU13_QSEED_C_HW_H) + phase / (double)DPU13_QSEED_PHASE_UNIT;
}

static double
hw_sample_x_lut6(const struct dpu13_pipe_cfg *c, uint32_t out_x)
{
	const int64_t src_x = (int64_t)(c->src_xy & 0xffffu);
	const int64_t left_ftch = (int64_t)((c->sw_pix_ext_lr >> 8) & 0xffu);
	const int64_t preload_x = (int64_t)(c->qseed_preload & 0x7fu);
	const uint64_t phase = (uint64_t)c->qseed_phase_init_x + (uint64_t)out_x * (uint64_t)c->qseed_step_x;
	const uint64_t lut6_ticks = phase >> 15; /* 64 sub-pixel LUT ticks per integer source pixel */

	return (double)(src_x - left_ftch + (preload_x - DPU13_QSEED_C_HW_H)) + (double)lut6_ticks / 64.0;
}

static void
check_preload_invariants(const struct dpu13_pipe_cfg *c, const char *label)
{
	const uint32_t pre_x0 = c->qseed_preload & 0xffu;
	const uint32_t pre_y0 = (c->qseed_preload >> 8) & 0xffu;
	const uint32_t pre_x1 = (c->qseed_preload >> 16) & 0xffu;
	const uint32_t pre_y1 = (c->qseed_preload >> 24) & 0xffu;
	const uint32_t left_ftch = (c->sw_pix_ext_lr >> 8) & 0xffu;
	const uint32_t right_ftch = (c->sw_pix_ext_lr >> 24) & 0xffu;
	const uint32_t img_w = c->src_img_size & 0xffffu;
	const uint32_t src_x = c->src_xy & 0xffffu;
	const uint32_t src_w = c->src_size & 0xffffu;
	const uint32_t qsrc_w = c->qseed_src_size & 0xffffu;

	CHECK(pre_x0 <= 0x7fu && pre_y0 <= 0x7fu && pre_x0 == pre_x1 && pre_y0 == pre_y1,
	    "%s preload bounds/symmetry: %#x", label, c->qseed_preload);
	CHECK(left_ftch <= src_x && left_ftch <= 0x7fu, "%s left_ftch bounds: %u (src_x=%u)", label, left_ftch, src_x);
	CHECK(right_ftch <= img_w - (src_x + src_w) && right_ftch <= 0x7fu,
	    "%s right_ftch bounds: %u (avail=%u)", label, right_ftch, img_w - (src_x + src_w));
	CHECK(qsrc_w == src_w + left_ftch + right_ftch && qsrc_w <= img_w,
	    "%s qseed_src_w invariant: %u vs %u+%u+%u (img_w=%u)", label, qsrc_w, src_w, left_ftch, right_ftch, img_w);
}

static void
scale_828_to_1272(void)
{
	struct dpu13_pipe_cfg l, r;

	CHECK(DPU13_QSEED_H_MARGIN == 5 && DPU13_QSEED_K_H == 12 && DPU13_QSEED_C_HW_H == 7,
	    "SM8850 C_hw=7 constants");
	CHECK(DPU13_QSEED_V_MARGIN == 1 && DPU13_QSEED_K_V == 4 && DPU13_QSEED_C_HW_V == 3,
	    "SM8850 C_hw_v=3 constants");
	CHECK(dpu13_calc_dual_pipe_cfg(828, 1792, 1272, 2772, 0, 0, &l, &r), "calc 828x1792 -> 1272x2772");
	CHECK(!l.bypass && !r.bypass, "scaled");
	CHECK(l.src_op_mode == 0x80000000u && r.src_op_mode == 0x80000000u, "PE_OVERRIDE set: %#x %#x", l.src_op_mode, r.src_op_mode);
	CHECK(l.src_img_size == 0x0700033cu && r.src_img_size == 0x0700033cu, "img size: %#x %#x", l.src_img_size, r.src_img_size);
	CHECK(l.src_size == 0x0700019eu && r.src_size == 0x0700019eu, "src size: %#x %#x", l.src_size, r.src_size);
	CHECK(l.src_xy == 0 && r.src_xy == 414, "src xy: %u %u", l.src_xy, r.src_xy);
	CHECK(l.qseed_step_x == 0x14d487u && r.qseed_step_x == 0x14d487u, "stepX: %#x %#x", l.qseed_step_x, r.qseed_step_x);
	CHECK(l.qseed_step_y == 0x14afd6u && r.qseed_step_y == 0x14afd6u, "stepY: %#x %#x", l.qseed_step_y, r.qseed_step_y);
	CHECK(l.qseed_op_mode == 0x20034401u && r.qseed_op_mode == 0x20034401u, "qseed op (no RAZ bit31): %#x %#x",
	    l.qseed_op_mode, r.qseed_op_mode);
	CHECK(l.qseed_preload == 0x02060206u && r.qseed_preload == 0x020c020cu, "SM8850 C_hw=7 preload: %#x %#x",
	    l.qseed_preload, r.qseed_preload);
	CHECK(l.sw_pix_ext_lr == 0x06000000u && r.sw_pix_ext_lr == 0x00000600u, "SM8850 C_hw=7 symmetric PE_LR: %#x %#x",
	    l.sw_pix_ext_lr, r.sw_pix_ext_lr);
	CHECK(l.sw_pix_ext_tb == 0u && r.sw_pix_ext_tb == 0u, "PE_TB zero: %#x %#x", l.sw_pix_ext_tb, r.sw_pix_ext_tb);
	CHECK(l.qseed_src_size == 0x070001a4u && r.qseed_src_size == 0x070001a4u,
	    "qseed src size 420/420: %#x %#x", l.qseed_src_size, r.qseed_src_size);
	CHECK(l.qseed_dst_size == 0x0ad4027cu && r.qseed_dst_size == 0x0ad4027cu, "dst size: %#x %#x", l.qseed_dst_size, r.qseed_dst_size);
	CHECK(l.qseed_phase_init_x == 0x1aaa43u && r.qseed_phase_init_x == 0x1aa9a7u, "phase_init_x: %#x %#x",
	    l.qseed_phase_init_x, r.qseed_phase_init_x);
	CHECK(l.qseed_phase_init_y == 0x1a97ebu && r.qseed_phase_init_y == 0x1a97ebu, "phase_init_y: %#x %#x",
	    l.qseed_phase_init_y, r.qseed_phase_init_y);
	check_preload_invariants(&l, "828 L");
	check_preload_invariants(&r, "828 R");

	/* Exact pixel-center start, seam continuity, and full-panel mirror symmetry (C_hw = 7) */
	const double u0_start = hw_sample_x(&l, 0);
	const double u0_next = hw_sample_x(&l, 636);
	const double u1_start = hw_sample_x(&r, 0);
	CHECK(dabs(u0_start - (-0.1667)) < 1e-3, "pixel-center start u_fb(0) ~= -0.1667: %.6f", u0_start);
	CHECK(dabs(u1_start - u0_next) < 1e-4, "HW sample-law seam continuity < 1e-4: u0_next=%.6f u1_start=%.6f",
	    u0_next, u1_start);
	for (uint32_t k = 0; k < 636; k++) {
		const double sym_lut6 = hw_sample_x_lut6(&l, k) + hw_sample_x_lut6(&r, 635u - k);
		CHECK(dabs(sym_lut6 - 827.0) <= (1.0 / 64.0) + 1e-9,
		    "828 mirror symmetry k=%u: %.6f vs 827.0", k, sym_lut6);
	}
	CHECK(dabs((hw_sample_x_lut6(&l, 635) + hw_sample_x_lut6(&r, 0)) - 827.0) < 1e-9,
	    "828 exact seam mirror 635|636: %.6f + %.6f", hw_sample_x_lut6(&l, 635), hw_sample_x_lut6(&r, 0));
}

static void
scale_1242_to_1272(void)
{
	struct dpu13_pipe_cfg l, r;

	CHECK(dpu13_calc_dual_pipe_cfg(1242, 2688, 1272, 2772, 0x4, 0x8, &l, &r), "calc 1242x2688 -> 1272x2772");
	CHECK(!l.bypass && !r.bypass, "scaled");
	CHECK(l.src_op_mode == 0x80000004u && r.src_op_mode == 0x80000008u, "preserved saved op bits: %#x %#x",
	    l.src_op_mode, r.src_op_mode);
	CHECK(l.src_img_size == 0x0a8004dau && r.src_img_size == 0x0a8004dau, "img size: %#x %#x", l.src_img_size, r.src_img_size);
	CHECK(l.src_xy == 0 && r.src_xy == 621, "src xy: %u %u", l.src_xy, r.src_xy);
	CHECK(l.qseed_step_x == 0x1f3ecau && r.qseed_step_x == 0x1f3ecau, "stepX: %#x %#x", l.qseed_step_x, r.qseed_step_x);
	CHECK(l.qseed_step_y == 0x1f07c1u && r.qseed_step_y == 0x1f07c1u, "stepY: %#x %#x", l.qseed_step_y, r.qseed_step_y);
	CHECK(l.qseed_preload == 0x02060206u && r.qseed_preload == 0x020c020cu, "SM8850 C_hw=7 preload: %#x %#x",
	    l.qseed_preload, r.qseed_preload);
	CHECK(l.sw_pix_ext_lr == 0x06000000u && r.sw_pix_ext_lr == 0x00000600u, "SM8850 C_hw=7 symmetric PE_LR: %#x %#x",
	    l.sw_pix_ext_lr, r.sw_pix_ext_lr);
	CHECK(l.qseed_src_size == 0x0a800273u && r.qseed_src_size == 0x0a800273u,
	    "qseed src size 627/627: %#x %#x", l.qseed_src_size, r.qseed_src_size);
	CHECK(l.qseed_phase_init_x == 0x1fdf65u && r.qseed_phase_init_x == 0x1fdd3du, "phase_init_x: %#x %#x",
	    l.qseed_phase_init_x, r.qseed_phase_init_x);
	CHECK(l.qseed_phase_init_y == 0x1fc3e0u && r.qseed_phase_init_y == 0x1fc3e0u, "phase_init_y: %#x %#x",
	    l.qseed_phase_init_y, r.qseed_phase_init_y);
	check_preload_invariants(&l, "1242 L");
	check_preload_invariants(&r, "1242 R");

	const double u0_start = hw_sample_x(&l, 0);
	const double u0_next = hw_sample_x(&l, 636);
	const double u1_start = hw_sample_x(&r, 0);
	CHECK(dabs(u0_start - (-0.0040)) < 1e-3, "1242 pixel-center start u_fb(0) ~= -0.0040: %.6f", u0_start);
	CHECK(dabs(u1_start - u0_next) < 1e-4, "1242->1272 HW sample-law seam continuity < 1e-4: u0_next=%.6f u1_start=%.6f",
	    u0_next, u1_start);
	for (uint32_t k = 0; k < 636; k++) {
		const double sym_lut6 = hw_sample_x_lut6(&l, k) + hw_sample_x_lut6(&r, 635u - k);
		CHECK(dabs(sym_lut6 - 1241.0) <= (1.0 / 64.0) + 1e-9,
		    "1242 mirror symmetry k=%u: %.6f vs 1241.0", k, sym_lut6);
	}
	CHECK(dabs((hw_sample_x_lut6(&l, 635) + hw_sample_x_lut6(&r, 0)) - 1241.0) < 1e-9,
	    "1242 exact seam mirror 635|636: %.6f + %.6f", hw_sample_x_lut6(&l, 635), hw_sample_x_lut6(&r, 0));
}

static void
bypass_1_to_1(void)
{
	struct dpu13_pipe_cfg l, r;

	CHECK(dpu13_calc_dual_pipe_cfg(1272, 2772, 1272, 2772, 0, 0, &l, &r), "calc 1:1 1272x2772");
	CHECK(l.bypass && r.bypass, "1:1 bypass enabled");
	CHECK(l.qseed_op_mode == 0 && r.qseed_op_mode == 0, "scaler disabled on 1:1");
	CHECK(l.sw_pix_ext_lr == 0 && r.sw_pix_ext_lr == 0, "no overfetch on 1:1");
	CHECK(l.src_size == 0x0ad4027cu && r.src_size == 0x0ad4027cu, "1:1 split 636+636");
	CHECK(l.src_xy == 0 && r.src_xy == 636, "1:1 xy 0 / 636");
	CHECK(l.src_op_mode == 0x80000000u && r.src_op_mode == 0x80000000u, "PE_OVERRIDE still set");
	check_preload_invariants(&l, "1:1 L");
	check_preload_invariants(&r, "1:1 R");
}

static void
bounds_and_single_pipe(void)
{
	struct dpu13_pipe_cfg c, l, r;

	/* Direct partial sub-rect bounds validation via dpu13_calc_pipe_cfg_ex() */
	CHECK(!dpu13_calc_pipe_cfg_ex(0, 1792, 0, 414, 1792, 0, 636, 2772, 1272, 2772, 0, true, &c), "ex reject img_w == 0");
	CHECK(!dpu13_calc_pipe_cfg_ex(828, 1792, 0, 414, 1792, 0, 0, 2772, 1272, 2772, 0, true, &c), "ex reject dst_w == 0");
	CHECK(!dpu13_calc_pipe_cfg_ex(828, 1792, 414, 415, 1792, 636, 636, 2772, 1272, 2772, 0, true, &c), "ex reject slice > img_w");
	CHECK(!dpu13_calc_pipe_cfg_ex(828, 1792, 0, 414, 1793, 0, 636, 2772, 1272, 2772, 0, true, &c), "ex reject src_h > img_h");
	CHECK(!dpu13_calc_pipe_cfg_ex(828, 1792, 414, 414, 1792, 637, 636, 2772, 1272, 2772, 0, true, &c), "ex reject dst slice > full_dst_w");
	CHECK(!dpu13_calc_pipe_cfg_ex(70000, 1792, 0, 414, 1792, 0, 636, 2772, 1272, 2772, 0, true, &c), "ex reject >16-bit width");
	CHECK(!dpu13_calc_pipe_cfg_ex(828, 1792, 0, 414, 1792, 0, 636, 2772, 1272, 2772, 0, true, NULL), "ex reject NULL out");
	CHECK(dpu13_calc_pipe_cfg_ex(828, 1792, 414, 414, 1792, 636, 636, 2772, 1272, 2772, 0, true, &c),
	    "ex accept exact right sub-rect");
	check_preload_invariants(&c, "ex-subrect");

	/* dpu13_calc_pipe_cfg() is strictly full-frame: reject partial sub-rects cleanly */
	CHECK(!dpu13_calc_pipe_cfg(828, 1792, 414, 414, 1792, 636, 2772, 0, true, &c), "reject partial src_x != 0");
	CHECK(!dpu13_calc_pipe_cfg(828, 1792, 0, 414, 1792, 636, 2772, 0, true, &c), "reject partial src_w != img_w");
	CHECK(!dpu13_calc_pipe_cfg(828, 1792, 0, 828, 1791, 1272, 2772, 0, true, &c), "reject partial src_h != img_h");
	CHECK(!dpu13_calc_pipe_cfg(0, 1792, 0, 0, 1792, 1272, 2772, 0, false, &c), "reject full-frame img_w == 0");
	CHECK(!dpu13_calc_pipe_cfg(828, 1792, 0, 828, 1792, 0, 2772, 0, false, &c), "reject full-frame dst_w == 0");
	CHECK(!dpu13_calc_pipe_cfg(70000, 1792, 0, 70000, 1792, 1272, 2772, 0, false, &c), "reject full-frame >16-bit width");
	CHECK(!dpu13_calc_pipe_cfg(8000, 1792, 0, 8000, 1792, 1000, 1792, 0, false, &c), "reject step_x > 24-bit");
	CHECK(!dpu13_calc_pipe_cfg(1000, 8000, 0, 1000, 8000, 1000, 1000, 0, false, &c), "reject step_y > 24-bit");
	CHECK(dpu13_calc_pipe_cfg(7999, 1792, 0, 7999, 1792, 1000, 1792, 0, false, &c) && c.qseed_step_x <= 0xffffffu,
	    "accept max 24-bit step_x: %#x", c.qseed_step_x);
	check_preload_invariants(&c, "max-downscale");
	CHECK(!dpu13_calc_dual_pipe_cfg(1, 1792, 1272, 2772, 0, 0, &l, &r), "reject src_w < 2");

	/* Narrow surfaces: img_w < 12 clamps left_ftch/right_ftch safely while keeping exact seam continuity */
	CHECK(dpu13_calc_dual_pipe_cfg(8, 16, 1272, 2772, 0, 0, &l, &r), "narrow 8x16 -> 1272x2772");
	CHECK(l.sw_pix_ext_lr == 0x04000000u && r.sw_pix_ext_lr == 0x00000400u, "narrow 8 PE_LR clamped to 4: %#x %#x",
	    l.sw_pix_ext_lr, r.sw_pix_ext_lr);
	CHECK(l.qseed_preload == 0x02060206u && r.qseed_preload == 0x020a020au, "narrow 8 preload 6/10: %#x %#x",
	    l.qseed_preload, r.qseed_preload);
	check_preload_invariants(&l, "narrow8 L");
	check_preload_invariants(&r, "narrow8 R");
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4, "narrow 8 seam continuity: %.6f vs %.6f",
	    hw_sample_x(&r, 0), hw_sample_x(&l, 636));

	CHECK(dpu13_calc_dual_pipe_cfg(16, 32, 1272, 2772, 0, 0, &l, &r), "narrow 16x32 -> 1272x2772");
	CHECK(l.sw_pix_ext_lr == 0x06000000u && r.sw_pix_ext_lr == 0x00000600u, "narrow 16 full PE_LR 6: %#x %#x",
	    l.sw_pix_ext_lr, r.sw_pix_ext_lr);
	CHECK(l.qseed_preload == 0x02060206u && r.qseed_preload == 0x020c020cu, "narrow 16 preload 6/12: %#x %#x",
	    l.qseed_preload, r.qseed_preload);
	check_preload_invariants(&l, "narrow16 L");
	check_preload_invariants(&r, "narrow16 R");
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4, "narrow 16 seam continuity: %.6f vs %.6f",
	    hw_sample_x(&r, 0), hw_sample_x(&l, 636));

	CHECK(dpu13_calc_dual_pipe_cfg(2, 4, 1272, 2772, 0, 0, &l, &r), "min-width 2x4 -> 1272x2772");
	CHECK(l.sw_pix_ext_lr == 0x01000000u && r.sw_pix_ext_lr == 0x00000100u, "min-width 2 PE_LR clamped to 1: %#x %#x",
	    l.sw_pix_ext_lr, r.sw_pix_ext_lr);
	CHECK(l.qseed_preload == 0x02060206u && r.qseed_preload == 0x02070207u, "min-width 2 preload 6/7: %#x %#x",
	    l.qseed_preload, r.qseed_preload);
	check_preload_invariants(&l, "min2 L");
	check_preload_invariants(&r, "min2 R");
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4, "min-width 2 seam continuity: %.6f vs %.6f",
	    hw_sample_x(&r, 0), hw_sample_x(&l, 636));

	/* Odd width dual-pipe: 829 splits into 414 + 415 with shared full SRC_IMG_SIZE and exact HW seam continuity */
	CHECK(dpu13_calc_dual_pipe_cfg(829, 1792, 1272, 2772, 0, 0, &l, &r), "odd width 829 -> 1272");
	CHECK(l.src_img_size == ((1792u << 16) | 829u) && r.src_img_size == ((1792u << 16) | 829u), "odd img size");
	CHECK(l.src_size == ((1792u << 16) | 414u) && r.src_size == ((1792u << 16) | 415u) && r.src_xy == 414, "odd split 414+415");
	CHECK(l.sw_pix_ext_lr == 0x06000000u && r.sw_pix_ext_lr == 0x00000500u, "odd width PE_LR: %#x %#x",
	    l.sw_pix_ext_lr, r.sw_pix_ext_lr);
	CHECK(l.qseed_preload == 0x02060206u && r.qseed_preload == 0x020c020cu, "odd width preload 6/12: %#x %#x",
	    l.qseed_preload, r.qseed_preload);
	check_preload_invariants(&l, "odd829 L");
	check_preload_invariants(&r, "odd829 R");
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4, "odd width HW sample-law seam continuity: %.6f vs %.6f",
	    hw_sample_x(&r, 0), hw_sample_x(&l, 636));

	/* Single pipe: full width has src_x == 0 and src_w == img_w so no left/right overfetch past buffer ends */
	CHECK(dpu13_calc_pipe_cfg(828, 1792, 0, 828, 1792, 1272, 2772, 0, true, &c), "single pipe valid");
	CHECK(c.sw_pix_ext_lr == 0 && c.qseed_src_size == ((1792u << 16) | 828u), "single pipe never overfetches past img_w");
	CHECK(c.qseed_preload == 0x02060206u && c.qseed_phase_init_x == 0x1aaa43u && c.qseed_phase_init_y == 0x1a97ebu,
	    "single pipe SM8850 C_hw=7 init/preload: pre=%#x phx=%#x phy=%#x", c.qseed_preload, c.qseed_phase_init_x, c.qseed_phase_init_y);
	check_preload_invariants(&c, "single828");
	CHECK(dabs(hw_sample_x(&c, 0) - (-0.1667)) < 1e-3, "single pipe pixel-center u_fb(0) ~= -0.1667: %.6f",
	    hw_sample_x(&c, 0));
}

static void
near_unity_and_single_axis(void)
{
	struct dpu13_pipe_cfg l, r;

	/* 1253x2688 -> 1272x2772: fractional phase in [0, 0x8000) must NOT trigger a 1-px seam shift */
	CHECK(dpu13_calc_dual_pipe_cfg(1253, 2688, 1272, 2772, 0, 0, &l, &r), "calc 1253x2688 -> 1272x2772");
	CHECK(!l.bypass && !r.bypass, "1253 scaled");
	check_preload_invariants(&l, "1253 L");
	check_preload_invariants(&r, "1253 R");
	CHECK(dabs(hw_sample_x(&l, 0) - 0.000348) < 1e-4, "1253 u_fb(0) near +0.000348: %.6f", hw_sample_x(&l, 0));
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4,
	    "1253 seam continuity: u0_next=%.6f u1_start=%.6f", hw_sample_x(&l, 636), hw_sample_x(&r, 0));

	/* 1 px below unity (1271 -> 1272) and 1 px above unity downscale (1273 -> 1272) */
	CHECK(dpu13_calc_dual_pipe_cfg(1271, 2772, 1272, 2772, 0, 0, &l, &r), "calc 1271x2772 -> 1272x2772");
	CHECK(!l.bypass && !r.bypass, "1271 scaled");
	check_preload_invariants(&l, "1271 L");
	check_preload_invariants(&r, "1271 R");
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4,
	    "1271 seam continuity: u0_next=%.6f u1_start=%.6f", hw_sample_x(&l, 636), hw_sample_x(&r, 0));
	CHECK(dabs(hw_sample_x(&l, 0) - (0.5 * 1271.0 / 1272.0 - 0.5)) < 0.02, "1271 u_fb(0): %.6f", hw_sample_x(&l, 0));

	CHECK(dpu13_calc_dual_pipe_cfg(1273, 2772, 1272, 2772, 0, 0, &l, &r), "calc 1273x2772 -> 1272x2772");
	CHECK(!l.bypass && !r.bypass, "1273 scaled");
	check_preload_invariants(&l, "1273 L");
	check_preload_invariants(&r, "1273 R");
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4,
	    "1273 seam continuity: u0_next=%.6f u1_start=%.6f", hw_sample_x(&l, 636), hw_sample_x(&r, 0));
	CHECK(dabs(hw_sample_x(&l, 0) - (0.5 * 1273.0 / 1272.0 - 0.5)) < 0.02, "1273 u_fb(0): %.6f", hw_sample_x(&l, 0));

	/* Single-axis vertical scaling (1272x1792 -> 1272x2772): horizontal phase is +0x4000 (+0.0078125, NOT -0.992) */
	CHECK(dpu13_calc_dual_pipe_cfg(1272, 1792, 1272, 2772, 0, 0, &l, &r), "calc 1272x1792 -> 1272x2772");
	CHECK(!l.bypass && !r.bypass, "single-axis V scaled");
	check_preload_invariants(&l, "singleV L");
	check_preload_invariants(&r, "singleV R");
	CHECK(dabs(hw_sample_x(&l, 0) - 0.0078125) < 1e-4, "single-axis V u_fb(0) ~= +0.0078: %.6f", hw_sample_x(&l, 0));
	CHECK(dabs(hw_sample_x(&r, 0) - 636.0078125) < 1e-4, "single-axis V u1_fb(0) ~= 636.0078: %.6f", hw_sample_x(&r, 0));
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4,
	    "single-axis V seam continuity: u0_next=%.6f u1_start=%.6f", hw_sample_x(&l, 636), hw_sample_x(&r, 0));

	/* Single-axis horizontal scaling (828x2772 -> 1272x2772): vertical preload_y == 3 (C_hw_v), phase_init_y == 0x4000 */
	CHECK(dpu13_calc_dual_pipe_cfg(828, 2772, 1272, 2772, 0, 0, &l, &r), "calc 828x2772 -> 1272x2772");
	CHECK(!l.bypass && !r.bypass, "single-axis H scaled");
	check_preload_invariants(&l, "singleH L");
	check_preload_invariants(&r, "singleH R");
	CHECK(((l.qseed_preload >> 8) & 0xffu) == 3u && ((r.qseed_preload >> 8) & 0xffu) == 3u,
	    "single-axis H preload_y == 3 (C_hw_v): %#x %#x", l.qseed_preload, r.qseed_preload);
	CHECK(l.qseed_phase_init_y == 0x4000u && r.qseed_phase_init_y == 0x4000u,
	    "single-axis H phase_init_y == 0x4000: %#x %#x", l.qseed_phase_init_y, r.qseed_phase_init_y);
	CHECK(dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, 636)) < 1e-4,
	    "single-axis H seam continuity: u0_next=%.6f u1_start=%.6f", hw_sample_x(&l, 636), hw_sample_x(&r, 0));

	/* Exhaustive width sweep w = 2..2544 onto even (1272x2772) and odd (1273x2772) panels, for h=2688 and h=2772 */
	static const uint32_t panel_ws[2] = { 1272u, 1273u };
	static const uint32_t src_hs[2] = { 2688u, 2772u };
	for (unsigned pi = 0; pi < 2; pi++) {
		const uint32_t panel_w = panel_ws[pi];
		const uint32_t panel_h = 2772u;
		const uint32_t dst_wl = panel_w / 2u;

		for (unsigned hi = 0; hi < 2; hi++) {
			const uint32_t h = src_hs[hi];

			for (uint32_t w = 2u; w <= 2544u; w++) {
				CHECK(dpu13_calc_dual_pipe_cfg(w, h, panel_w, panel_h, 0, 0, &l, &r),
				    "sweep calc %ux%u -> %ux%u", w, h, panel_w, panel_h);
				check_preload_invariants(&l, "sweep L");
				check_preload_invariants(&r, "sweep R");
				if (w == panel_w && h == panel_h) {
					CHECK(l.bypass && r.bypass, "sweep 1:1 bypass %ux%u", w, h);
					continue;
				}
				CHECK(!l.bypass && !r.bypass, "sweep scaled %ux%u -> %ux%u", w, h, panel_w, panel_h);
				const double seam_err = dabs(hw_sample_x(&r, 0) - hw_sample_x(&l, dst_wl));
				const double want_start = 0.5 * (double)w / (double)panel_w - 0.5;
				const double start_err = dabs(hw_sample_x(&l, 0) - want_start);
				CHECK(seam_err < 1e-4, "sweep %ux%u->%ux%u seam err=%.6f", w, h, panel_w, panel_h, seam_err);
				CHECK(start_err < 0.02, "sweep %ux%u->%ux%u start=%.6f want=%.6f",
				    w, h, panel_w, panel_h, hw_sample_x(&l, 0), want_start);
			}
		}
	}
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "scale_828_to_1272", scale_828_to_1272 },
		{ "scale_1242_to_1272", scale_1242_to_1272 },
		{ "bypass_1_to_1", bypass_1_to_1 },
		{ "bounds_and_single_pipe", bounds_and_single_pipe },
		{ "near_unity_and_single_axis", near_unity_and_single_axis },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-24s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
