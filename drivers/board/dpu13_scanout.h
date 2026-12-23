/*
 * Pure geometry and register math for Qualcomm DPU 13.0 (SSPP v13 + QSEED3lite v3.5) scanout pipes.
 * Shared by drivers/iokit/MiniIOMobileFramebuffer.cpp and workbench/dpu13_scanout_test.c so the
 * dual-pipe seam, pixel-extension override, and 1:1 bypass math are host-tested under ASan/UBSan.
 */
#ifndef HAKIOS_BOARD_DPU13_SCANOUT_H
#define HAKIOS_BOARD_DPU13_SCANOUT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* DPU 13.0 SSPP v13 (dpu_hw_sspp_v13.c, dpu_13_0_kaanapali.h): REC0 at +0x1000, QSEED3lite v3.5 at +0x2000 */
#define SSPP13_SRC_OP_MODE          0x1008u /* BIT(31) = MDSS_MDP_OP_PE_OVERRIDE */
#define SSPP13_SRC_IMG_SIZE         0x1010u /* full surface (imgH << 16 | imgW) */
#define SSPP13_SRC_SIZE             0x1014u
#define SSPP13_SRC_XY               0x1018u
#define SSPP13_SW_PIX_EXT_LR        0x1024u /* color 0: (r_ftch<<24)|(r_rpt<<16)|(l_ftch<<8)|l_rpt */
#define SSPP13_SW_PIX_EXT_TB        0x1028u
#define SSPP13_SW_PIX_EXT_LR_ODX    0x1040u /* color 1 & 2 */
#define SSPP13_SW_PIX_EXT_TB_ODX    0x1044u
#define SSPP13_SRC0_ADDR            0x104cu
#define SSPP13_SRC_YSTRIDE0         0x105cu
#define SSPP13_CURRENT_SRC0_ADDR    0x1064u
#define QSEED13                     0x2000u

#define SSPP13_OP_PE_OVERRIDE       (1u << 31)
#define DPU13_QSEED_OP_BILINEAR     (1u | (3u << 16) | (1u << 14) | (1u << 10) | (1u << 29))
#define DPU13_QSEED_PRELOAD_DEFAULT (4u | (2u << 8) | (4u << 16) | (2u << 24))

/*
 * Qualcomm SM8850 QSEED3lite v3.5 (0x3005, V1_8..V1_11_LITE) constants decoded from libqseed3.so
 * and verified on live post-DPU CWB silicon (1272x2772):
 *   H_MARGIN = 5, V_MARGIN = 1, K_H = 12, K_V = 4 (C_hw = 7, C_hw_v = 3).
 *   21-bit unsigned fixed-point phase unit = 0x200000 (1 << 21), half-step bias = 0x4000.
 */
#define DPU13_QSEED_PHASE_UNIT      0x200000
#define DPU13_QSEED_PHASE_MASK      0x1fffffu
#define DPU13_QSEED_INIT_BIAS       0x4000
#define DPU13_QSEED_H_MARGIN        5
#define DPU13_QSEED_V_MARGIN        1
#define DPU13_QSEED_K_H             12
#define DPU13_QSEED_K_V             4
#define DPU13_QSEED_C_HW_H          (DPU13_QSEED_K_H - DPU13_QSEED_H_MARGIN)
#define DPU13_QSEED_C_HW_V          (DPU13_QSEED_K_V - DPU13_QSEED_V_MARGIN)

struct dpu13_pipe_cfg {
	bool     bypass;            /* true when 1:1 (srcW == dstW && srcH == dstH): QSEED3lite off */
	uint32_t src_op_mode;       /* SSPP13_SRC_OP_MODE (PE_OVERRIDE set) */
	uint32_t src_img_size;      /* SSPP13_SRC_IMG_SIZE: full surface */
	uint32_t src_size;          /* SSPP13_SRC_SIZE: pipe ROI */
	uint32_t src_xy;            /* SSPP13_SRC_XY */
	uint32_t sw_pix_ext_lr;     /* written to both LR (c0) and LR_ODX (c1/c2) */
	uint32_t sw_pix_ext_tb;     /* written to both TB (c0) and TB_ODX (c1/c2) */
	uint32_t qseed_op_mode;     /* QSEED13 + 0x04 (0 on bypass) */
	uint32_t qseed_step_x;      /* QSEED13 + 0x10/0x18 (21 fractional bits) */
	uint32_t qseed_step_y;      /* QSEED13 + 0x14/0x1c (21 fractional bits) */
	uint32_t qseed_preload;     /* QSEED13 + 0x20 */
	uint32_t qseed_src_size;    /* QSEED13 + 0x40/0x44 (includes left_ftch + right_ftch) */
	uint32_t qseed_dst_size;    /* QSEED13 + 0x48 */
	uint32_t qseed_phase_init_x;
	uint32_t qseed_phase_init_y;
};

static inline int64_t
dpu13_qseed_floor_div2(int64_t v)
{
	return (v < 0) ? -(((-v) + 1) / 2) : (v / 2);
}

static inline uint32_t
dpu13_qseed_wrap_phase(int64_t p)
{
	int64_t r = p % (int64_t)DPU13_QSEED_PHASE_UNIT;
	if (r < 0) {
		r += (int64_t)DPU13_QSEED_PHASE_UNIT;
	}
	return (uint32_t)r;
}

static inline int64_t
dpu13_qseed_floor_mask(int64_t v, int64_t quantum)
{
	int64_t rem = v % quantum;
	if (rem < 0) {
		rem += quantum;
	}
	return v - rem;
}

static inline int32_t
dpu13_qseed_ext_round(int64_t val)
{
	if (val == 0) {
		return 0;
	}
	if (val < 0) {
		return -(int32_t)(((uint64_t)(-val)) >> 21);
	}
	return (int32_t)((((uint64_t)val) + DPU13_QSEED_PHASE_MASK) >> 21);
}

static inline int32_t
dpu13_qseed_ext_left(int64_t start_p, int32_t margin)
{
	const int64_t aligned = dpu13_qseed_floor_mask(start_p, 0x8000);
	const int64_t diff = (int64_t)margin * (int64_t)DPU13_QSEED_PHASE_UNIT - aligned;

	return dpu13_qseed_ext_round(diff);
}

static inline int32_t
dpu13_qseed_ext_right(int64_t start_p, uint32_t step, uint32_t dst_n, uint32_t src_n, int32_t margin)
{
	const int64_t end_p = start_p
	    + (int64_t)(dst_n - 1u) * (int64_t)step
	    - (int64_t)(src_n - 1u) * (int64_t)DPU13_QSEED_PHASE_UNIT;
	const int64_t aligned = dpu13_qseed_floor_mask(end_p, 0x8000);
	const int64_t add_m = (dpu13_qseed_wrap_phase(aligned) == 0u)
	    ? ((int64_t)(margin + 1) * (int64_t)DPU13_QSEED_PHASE_UNIT)
	    : ((int64_t)margin * (int64_t)DPU13_QSEED_PHASE_UNIT);

	return dpu13_qseed_ext_round(aligned + add_m);
}

static inline uint32_t
dpu13_qseed_clamp_u32(int32_t v, uint32_t hi)
{
	if (v <= 0) {
		return 0u;
	}
	return ((uint32_t)v > hi) ? hi : (uint32_t)v;
}

static inline bool
dpu13_calc_pipe_cfg_ex(uint32_t img_w, uint32_t img_h, uint32_t src_x, uint32_t src_w, uint32_t src_h,
    uint32_t dst_x, uint32_t dst_w, uint32_t dst_h, uint32_t full_dst_w, uint32_t full_dst_h,
    uint32_t saved_op_mode, bool allow_right_overfetch, struct dpu13_pipe_cfg *out)
{
	if (out == NULL || img_w == 0 || img_h == 0 || src_w == 0 || src_h == 0 ||
	    dst_w == 0 || dst_h == 0 || full_dst_w == 0 || full_dst_h == 0) {
		return false;
	}
	if (img_w > 0xffffu || img_h > 0xffffu || dst_w > 0xffffu || dst_h > 0xffffu ||
	    full_dst_w > 0xffffu || full_dst_h > 0xffffu) {
		return false;
	}
	if (src_x >= img_w || src_w > img_w - src_x || src_h > img_h) {
		return false;
	}
	if (dst_x >= full_dst_w || dst_w > full_dst_w - dst_x || dst_h > full_dst_h) {
		return false;
	}

	const uint64_t step_x64 = ((uint64_t)img_w << 21) / full_dst_w;
	const uint64_t step_y64 = ((uint64_t)img_h << 21) / full_dst_h;
	if (step_x64 == 0 || step_x64 > 0xffffffu || step_y64 == 0 || step_y64 > 0xffffffu) {
		return false;
	}
	const uint32_t step_x = (uint32_t)step_x64;
	const uint32_t step_y = (uint32_t)step_y64;

	out->bypass = (img_w == full_dst_w && img_h == full_dst_h && src_w == dst_w && src_h == dst_h);
	out->src_op_mode = saved_op_mode | SSPP13_OP_PE_OVERRIDE;
	out->src_img_size = (img_h << 16) | img_w;
	out->src_size = (src_h << 16) | src_w;
	out->src_xy = src_x;
	out->sw_pix_ext_lr = 0;
	out->sw_pix_ext_tb = 0;
	out->qseed_phase_init_x = 0;
	out->qseed_phase_init_y = 0;
	out->qseed_preload = DPU13_QSEED_PRELOAD_DEFAULT;
	out->qseed_dst_size = (dst_h << 16) | dst_w;

	if (out->bypass) {
		out->qseed_op_mode = 0;
		out->qseed_step_x = 0;
		out->qseed_step_y = 0;
		out->qseed_src_size = (src_h << 16) | src_w;
		return true;
	}

	const int64_t init_h0 = dpu13_qseed_floor_div2((int64_t)step_x - (int64_t)DPU13_QSEED_PHASE_UNIT)
	    + (int64_t)DPU13_QSEED_INIT_BIAS;
	const int64_t init_v0 = dpu13_qseed_floor_div2((int64_t)step_y - (int64_t)DPU13_QSEED_PHASE_UNIT)
	    + (int64_t)DPU13_QSEED_INIT_BIAS;
	const int64_t sh = init_h0
	    + (int64_t)dst_x * (int64_t)step_x
	    - (int64_t)src_x * (int64_t)DPU13_QSEED_PHASE_UNIT;
	const int64_t sv = init_v0;

	const int32_t l_ext = dpu13_qseed_ext_left(sh, DPU13_QSEED_H_MARGIN);
	const int32_t r_ext = dpu13_qseed_ext_right(sh, step_x, dst_w, src_w, DPU13_QSEED_H_MARGIN);
	const int32_t t_ext = dpu13_qseed_ext_left(sv, DPU13_QSEED_V_MARGIN);

	const uint32_t max_left = (src_x < 0x7fu) ? src_x : 0x7fu;
	const uint32_t left_ftch = dpu13_qseed_clamp_u32(l_ext, max_left);
	const uint32_t avail_right = img_w - (src_x + src_w);
	const uint32_t max_right = (avail_right < 0x7fu) ? avail_right : 0x7fu;
	const uint32_t right_ftch = allow_right_overfetch ? dpu13_qseed_clamp_u32(r_ext, max_right) : 0u;
	const uint32_t preload_x = dpu13_qseed_clamp_u32((int32_t)left_ftch - l_ext + DPU13_QSEED_K_H, 0x7fu);
	const uint32_t preload_y = dpu13_qseed_clamp_u32(0 - t_ext + DPU13_QSEED_K_V, 0x7fu);

	out->sw_pix_ext_lr = ((right_ftch & 0xffu) << 24) | ((left_ftch & 0xffu) << 8);
	out->sw_pix_ext_tb = 0;
	out->qseed_op_mode = DPU13_QSEED_OP_BILINEAR;
	out->qseed_step_x = step_x;
	out->qseed_step_y = step_y;
	out->qseed_phase_init_x = dpu13_qseed_wrap_phase(sh);
	out->qseed_phase_init_y = dpu13_qseed_wrap_phase(sv);
	out->qseed_preload = (preload_y << 24) | (preload_x << 16) | (preload_y << 8) | preload_x;
	out->qseed_src_size = (src_h << 16) | (src_w + left_ftch + right_ftch);
	return true;
}

static inline bool
dpu13_calc_pipe_cfg(uint32_t img_w, uint32_t img_h, uint32_t src_x, uint32_t src_w, uint32_t src_h,
    uint32_t dst_w, uint32_t dst_h, uint32_t saved_op_mode, bool allow_right_overfetch,
    struct dpu13_pipe_cfg *out)
{
	/* Exact full-frame single-pipe wrapper; sub-rectangle callers must use dpu13_calc_pipe_cfg_ex(). */
	if (src_x != 0 || src_w != img_w || src_h != img_h) {
		return false;
	}
	return dpu13_calc_pipe_cfg_ex(img_w, img_h, 0, src_w, src_h, 0, dst_w, dst_h, dst_w, dst_h,
	    saved_op_mode, allow_right_overfetch, out);
}

static inline bool
dpu13_calc_dual_pipe_cfg(uint32_t src_w, uint32_t src_h, uint32_t panel_w, uint32_t panel_h,
    uint32_t saved_op_left, uint32_t saved_op_right,
    struct dpu13_pipe_cfg *left, struct dpu13_pipe_cfg *right)
{
	if (left == NULL || right == NULL || src_w < 2 || panel_w < 2) {
		return false;
	}
	const uint32_t dst_wl = panel_w / 2u, dst_wr = panel_w - dst_wl;
	uint32_t src_wl = (uint32_t)(((uint64_t)dst_wl * src_w) / panel_w);
	if (src_wl < 1u) {
		src_wl = 1u;
	} else if (src_wl >= src_w) {
		src_wl = src_w - 1u;
	}
	const uint32_t src_wr = src_w - src_wl;

	return dpu13_calc_pipe_cfg_ex(src_w, src_h, 0, src_wl, src_h, 0, dst_wl, panel_h, panel_w, panel_h,
	           saved_op_left, true, left) &&
	       dpu13_calc_pipe_cfg_ex(src_w, src_h, src_wl, src_wr, src_h, dst_wl, dst_wr, panel_h, panel_w, panel_h,
	           saved_op_right, true, right);
}

#endif /* HAKIOS_BOARD_DPU13_SCANOUT_H */
