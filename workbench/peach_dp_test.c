/*
 * Host unit tests for WCN7861 Peach v2 Datapath / SRNG / ReoPool / Block Ack
 * (peach_dp.c + peach_dp.h), linked directly against real peach_ce.c.
 *
 * Build & run:
 *   clang -std=gnu11 -Wall -Wextra -Werror -Wframe-larger-than=1024 -O1 \
 *         -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined \
 *         -Ihakios-xnu-kernel/drivers/board \
 *         hakios-xnu-kernel/drivers/board/peach_ce.c \
 *         hakios-xnu-kernel/drivers/board/peach_dp.c \
 *         hakios-xnu-kernel/workbench/peach_dp_test.c \
 *         -o /tmp/peach_dp_test && /tmp/peach_dp_test
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "peach_dp.h"

/* ---- virtual hardware + DMA arena + cache-maintenance tracker ------------------------------------- */

#define TEST_ARENA_BYTES    (40u * 1024u * 1024u)
#define TEST_IOVA_BASE      0x20000000u
#define TEST_MAX_REGS       512u
#define TEST_MAX_WRITE_LOG  1024u
#define TEST_MAX_CACHE_OPS  65536u

struct reg_slot {
	uint32_t off;
	uint32_t val;
	uint32_t writes;
};

struct reg_write_rec {
	uint32_t off;
	uint32_t val;
};

struct cache_op {
	const void *va;
	size_t      len;
};

struct test_hw {
	uint8_t        *arena;
	uint32_t        arena_used;
	uint32_t        nc_allocs;
	uint32_t        nc_max_size;
	uint32_t        cached_allocs;

	struct reg_slot regs[TEST_MAX_REGS];
	uint32_t        reg_count;

	struct reg_write_rec write_log[TEST_MAX_WRITE_LOG];
	uint32_t        write_log_count;

	uint32_t        clean_count;
	uint32_t        inval_count;
	struct cache_op last_cleans[64];
	uint32_t        clean_ring_idx;
	struct cache_op last_invals[64];
	uint32_t        inval_ring_idx;

	/* Specific targeted cache op counters for assertions */
	const void     *watch_clean_va;
	size_t          watch_clean_len;
	uint32_t        watch_clean_hits;

	const void     *watch_inval_va;
	size_t          watch_inval_len;
	uint32_t        watch_inval_hits;

	uint64_t        now_us;
};

static struct reg_slot *
hw_find_reg(struct test_hw *hw, uint32_t off, bool create)
{
	uint32_t i;

	for (i = 0u; i < hw->reg_count; i++) {
		if (hw->regs[i].off == off)
			return &hw->regs[i];
	}
	if (!create)
		return NULL;
	assert(hw->reg_count < TEST_MAX_REGS);
	hw->regs[hw->reg_count].off = off;
	hw->regs[hw->reg_count].val = 0u;
	hw->regs[hw->reg_count].writes = 0u;
	return &hw->regs[hw->reg_count++];
}

static uint32_t
hw_rd32(void *ctx, uint32_t off)
{
	struct test_hw *hw = (struct test_hw *)ctx;
	struct reg_slot *s = hw_find_reg(hw, off, false);

	return s ? s->val : 0u;
}

static void
hw_wr32(void *ctx, uint32_t off, uint32_t val)
{
	struct test_hw *hw = (struct test_hw *)ctx;
	struct reg_slot *s = hw_find_reg(hw, off, true);

	s->val = val;
	s->writes++;
	if (hw->write_log_count < TEST_MAX_WRITE_LOG) {
		hw->write_log[hw->write_log_count].off = off;
		hw->write_log[hw->write_log_count].val = val;
		hw->write_log_count++;
	}
}

static bool
hw_alloc_common(struct test_hw *hw, uint32_t size, uint32_t align,
    uint32_t *iova_out, void **va_out, bool nc)
{
	uint32_t off;

	if (!align)
		align = 64u;
	if (nc) {
		/* Hard Section 3 invariant: every NC allocation MUST be <= 64 KiB */
		assert(size <= 65536u);
		hw->nc_allocs++;
		if (size > hw->nc_max_size)
			hw->nc_max_size = size;
	} else {
		hw->cached_allocs++;
	}
	off = (hw->arena_used + align - 1u) & ~(align - 1u);
	assert(off + size <= TEST_ARENA_BYTES);
	hw->arena_used = off + size;
	*iova_out = TEST_IOVA_BASE + off;
	*va_out = hw->arena + off;
	return true;
}

static bool
hw_dma_alloc(void *ctx, uint32_t size, uint32_t align, uint32_t *iova, void **va)
{
	return hw_alloc_common((struct test_hw *)ctx, size, align, iova, va, false);
}

static bool
hw_dma_alloc_nc(void *ctx, uint32_t size, uint32_t align, uint32_t *iova, void **va)
{
	return hw_alloc_common((struct test_hw *)ctx, size, align, iova, va, true);
}

static void
hw_dma_clean(void *ctx, const void *va, size_t len)
{
	struct test_hw *hw = (struct test_hw *)ctx;

	hw->clean_count++;
	hw->last_cleans[hw->clean_ring_idx & 63u].va = va;
	hw->last_cleans[hw->clean_ring_idx & 63u].len = len;
	hw->clean_ring_idx++;
	if (hw->watch_clean_va && va == hw->watch_clean_va &&
	    (hw->watch_clean_len == 0u || len == hw->watch_clean_len))
		hw->watch_clean_hits++;
}

static void
hw_dma_inval(void *ctx, void *va, size_t len)
{
	struct test_hw *hw = (struct test_hw *)ctx;

	hw->inval_count++;
	hw->last_invals[hw->inval_ring_idx & 63u].va = va;
	hw->last_invals[hw->inval_ring_idx & 63u].len = len;
	hw->inval_ring_idx++;
	if (hw->watch_inval_va && va == hw->watch_inval_va &&
	    (hw->watch_inval_len == 0u || len == hw->watch_inval_len))
		hw->watch_inval_hits++;
}

static uint64_t
hw_now_us(void *ctx)
{
	return ((struct test_hw *)ctx)->now_us;
}

static void
hw_sleep_ms(void *ctx, uint32_t ms)
{
	((struct test_hw *)ctx)->now_us += (uint64_t)ms * 1000u;
}

static void
hw_init(struct test_hw *hw, struct peach_io *io)
{
	memset(hw, 0, sizeof(*hw));
	hw->arena = (uint8_t *)calloc(1u, TEST_ARENA_BYTES);
	assert(hw->arena != NULL);

	io->chip_rd32 = hw_rd32;
	io->chip_wr32 = hw_wr32;
	io->dma_alloc = hw_dma_alloc;
	io->dma_alloc_nc = hw_dma_alloc_nc;
	io->dma_clean = hw_dma_clean;
	io->dma_inval = hw_dma_inval;
	io->now_us = hw_now_us;
	io->sleep_ms = hw_sleep_ms;
	io->ctx = hw;
}

static void
hw_destroy(struct test_hw *hw)
{
	free(hw->arena);
	hw->arena = NULL;
}

/* ---- helper: initialize real peach_htt_rx + peach_ce_htc for peach_htt_refill_post ---------------- */

static void
setup_htt_rx(struct peach_io *io, struct peach_ce_htc *ce, struct peach_htt_rx *rx)
{
	uint8_t *ptrs_va = NULL;
	uint32_t ptrs_iova = 0u;
	uint32_t i;

	memset(ce, 0, sizeof(*ce));
	ce->io = *io;

	memset(rx, 0, sizeof(*rx));
	rx->rbm = PEACH_DP_RBM_SW1;
	rx->buf_count = PEACH_HTT_RX_REFILL_ENTRIES;
	rx->buf_bytes = PEACH_HTT_RX_BUF_BYTES;

	assert(io->dma_alloc_nc(io->ctx, 65536u, 4096u, &rx->refill_iova, (void **)&rx->refill_va));
	assert(io->dma_alloc_nc(io->ctx, 4096u, 4096u, &ptrs_iova, (void **)&ptrs_va));
	rx->refill_hp = (volatile uint32_t *)(void *)(ptrs_va + 0u);
	rx->refill_tp = (volatile uint32_t *)(void *)(ptrs_va + 4u);
	rx->refill_hp_iova = ptrs_iova + 0u;
	rx->refill_tp_iova = ptrs_iova + 4u;

	assert(io->dma_alloc(io->ctx, rx->buf_count * rx->buf_bytes, 4096u,
	    &rx->buf_pool_iova, (void **)&rx->buf_pool_va));

	/* Pre-fill 8191 buffers identically to peach_htt_init_rings() */
	for (i = 0u; i + 1u < PEACH_HTT_RX_REFILL_ENTRIES; i++) {
		uint32_t iova = rx->buf_pool_iova + i * rx->buf_bytes;
		uint8_t *e = rx->refill_va + i * PEACH_HTT_RX_BUF_ENTRY_WORDS * 4u;

		peach_wr32(e + 0u, iova);
		peach_wr32(e + 4u,
		    ((rx->rbm & 0xfu) << PEACH_HTT_RX_BUF_RBM_SHIFT) |
		    ((i & PEACH_HTT_RX_BUF_COOKIE_MASK) << PEACH_HTT_RX_BUF_COOKIE_SHIFT));
		rx->refill_slot[i] = (uint16_t)i;
		rx->refill_posted++;
	}
	rx->refill_ours = PEACH_HTT_RX_REFILL_ENTRIES - 1u;
	*rx->refill_hp = rx->refill_ours * PEACH_HTT_RX_BUF_ENTRY_WORDS;
	*rx->refill_tp = 0u;
	rx->ring_announced[0] = true;
	rx->ready = true;
}

/* Simulate firmware consuming `n` buffers from the HTT refill ring */
static void
fw_consume_refill(struct peach_htt_rx *rx, uint32_t n)
{
	uint32_t tp_slots = (*rx->refill_tp / PEACH_HTT_RX_BUF_ENTRY_WORDS) % PEACH_HTT_RX_REFILL_ENTRIES;

	tp_slots = (tp_slots + n) % PEACH_HTT_RX_REFILL_ENTRIES;
	*rx->refill_tp = tp_slots * PEACH_HTT_RX_BUF_ENTRY_WORDS;
}

/* ---- RX callback collector ------------------------------------------------------------------------ */

#define RX_CAP_MAX 128u

struct rx_capture {
	uint32_t eth_count;
	uint32_t eapol_count;
	uint8_t  last_eth[PEACH_DP_FRAME_MAX];
	uint32_t last_eth_len;
	uint8_t  last_eapol[PEACH_DP_FRAME_MAX];
	uint32_t last_eapol_len;
};

static void
cb_on_eth(void *ctx, const uint8_t *frame, uint32_t len)
{
	struct rx_capture *cap = (struct rx_capture *)ctx;

	cap->eth_count++;
	assert(len <= sizeof(cap->last_eth));
	memcpy(cap->last_eth, frame, len);
	cap->last_eth_len = len;
}

static void
cb_on_eapol(void *ctx, const uint8_t *frame, uint32_t len)
{
	struct rx_capture *cap = (struct rx_capture *)ctx;

	cap->eapol_count++;
	assert(len <= sizeof(cap->last_eapol));
	memcpy(cap->last_eapol, frame, len);
	cap->last_eapol_len = len;
}

/* ---- helpers to inject HW descriptors into rings -------------------------------------------------- */

static void
hw_push_tx_comp(struct peach_dp *dp, uint32_t iova, uint32_t cookie, uint32_t source, uint32_t reason)
{
	struct peach_srng *r = &dp->tx_comp;
	uint32_t head = (*r->theirs / r->words) % r->entries;
	uint8_t *e = r->va + (size_t)head * r->words * 4u;

	memset(e, 0, r->words * 4u);
	peach_wr32(e + 0u, iova);
	peach_wr32(e + 4u, (PEACH_DP_RBM_SW0 << 8) | ((cookie & 0xfffffu) << 12));
	peach_wr32(e + 8u, (source & PEACH_DP_REL_SRC_MASK) |
	    ((reason & PEACH_DP_TQM_REASON_MASK) << PEACH_DP_TQM_REASON_SHIFT));

	head = (head + 1u) % r->entries;
	*r->theirs = head * r->words;
}

static void
hw_fill_rx_buf(struct peach_htt_rx *rx, uint32_t cookie,
    uint32_t pad, uint32_t decap, uint32_t info13, uint32_t info14,
    bool first, bool last, const uint8_t *payload, uint32_t payload_len)
{
	uint32_t iova = 0u;
	uint8_t *va = peach_htt_rx_buf_va(rx, cookie, &iova);
	uint16_t info5;

	assert(va != NULL);
	memset(va, 0, rx->buf_bytes);

	info5 = (uint16_t)(((pad & PEACH_RX_DESC_L3_PAD_MASK) << PEACH_RX_DESC_L3_PAD_SHIFT) |
	    (first ? PEACH_RX_DESC_FIRST_MSDU : 0u) |
	    (last ? PEACH_RX_DESC_LAST_MSDU : 0u));
	peach_wr16(va + PEACH_RX_DESC_INFO5, info5);
	peach_wr32(va + PEACH_RX_DESC_INFO10, payload_len & PEACH_RX_DESC_MSDU_LEN_MASK);
	peach_wr32(va + PEACH_RX_DESC_INFO11, (decap & PEACH_RX_DESC_DECAP_MASK) << PEACH_RX_DESC_DECAP_SHIFT);
	peach_wr32(va + PEACH_RX_DESC_INFO13, info13);
	peach_wr32(va + PEACH_RX_DESC_INFO14, info14);

	if (payload && payload_len > 0u && PEACH_RX_DESC_BYTES + pad + payload_len <= rx->buf_bytes)
		memcpy(va + PEACH_RX_DESC_BYTES + pad, payload, payload_len);
}

static void
hw_push_reo_rx(struct peach_dp *dp, uint32_t iova, uint32_t cookie,
    uint32_t msdu_flags, uint32_t info0)
{
	struct peach_srng *r = &dp->reo;
	uint32_t head = (*r->theirs / r->words) % r->entries;
	uint8_t *e = r->va + (size_t)head * r->words * 4u;

	memset(e, 0, r->words * 4u);
	peach_wr32(e + 0u, iova);
	peach_wr32(e + 4u, (PEACH_DP_RBM_SW1 << 8) | ((cookie & 0xfffffu) << 12));
	peach_wr32(e + 16u, msdu_flags);
	peach_wr32(e + 28u, info0);

	head = (head + 1u) % r->entries;
	*r->theirs = head * r->words;
}

static void
hw_push_reo_exc(struct peach_dp *dp, uint32_t iova, uint32_t cookie, uint32_t info0)
{
	struct peach_srng *r = &dp->reo_exc;
	uint32_t head = (*r->theirs / r->words) % r->entries;
	uint8_t *e = r->va + (size_t)head * r->words * 4u;

	memset(e, 0, r->words * 4u);
	peach_wr32(e + 0u, iova);
	peach_wr32(e + 4u, (PEACH_DP_RBM_IDLE_DESC << 8) | ((cookie & 0xfffffu) << 12));
	peach_wr32(e + 28u, info0);

	head = (head + 1u) % r->entries;
	*r->theirs = head * r->words;
}

static void
hw_push_rel3_ex(struct peach_dp *dp, uint32_t iova, uint32_t cookie,
    uint32_t source, uint32_t rxdma_push, uint32_t rxdma_err,
    uint32_t reo_push, uint32_t reo_err)
{
	struct peach_srng *r = &dp->rel3;
	uint32_t head = (*r->theirs / r->words) % r->entries;
	uint8_t *e = r->va + (size_t)head * r->words * 4u;

	memset(e, 0, r->words * 4u);
	peach_wr32(e + 0u, iova);
	peach_wr32(e + 4u, (PEACH_DP_RBM_SW1 << 8) | ((cookie & 0xfffffu) << 12));
	peach_wr32(e + 8u, (source & PEACH_DP_REL_SRC_MASK) |
	    ((rxdma_push & 0x3u) << PEACH_DP_REL_RXDMA_PUSH_SHIFT) |
	    ((rxdma_err & 0x1fu) << PEACH_DP_REL_RXDMA_ERR_SHIFT) |
	    ((reo_push & 0x3u) << PEACH_DP_REL_REO_PUSH_SHIFT) |
	    ((reo_err & 0x1fu) << PEACH_DP_REL_REO_ERR_SHIFT));

	head = (head + 1u) % r->entries;
	*r->theirs = head * r->words;
}

static void
hw_push_rel3(struct peach_dp *dp, uint32_t iova, uint32_t cookie,
    uint32_t source, uint32_t reo_push, uint32_t reo_err)
{
	hw_push_rel3_ex(dp, iova, cookie, source, 0u, 0u, reo_push, reo_err);
}

/* ---- TEST 1: Plan & Program ----------------------------------------------------------------------- */

static void
verify_ring_preclear(const struct test_hw *hw, const struct peach_srng *r, bool host_produces, bool idle_link)
{
	uint32_t exp_misc = PEACH_RING_MISC_ENABLE |
	    (host_produces ? PEACH_RING_MISC_LOOP_CNT_DIS : 0u) |
	    (idle_link ? PEACH_RING_MISC_NO_RING_ID : 0u);
	uint32_t first_misc = UINT32_MAX, last_misc = UINT32_MAX;
	uint32_t base_lsb = UINT32_MAX, base_msb = UINT32_MAX, ring_id = UINT32_MAX;
	uint32_t r2_hp = UINT32_MAX, r2_tp = UINT32_MAX;
	uint32_t i;

	for (i = 0u; i < hw->write_log_count; i++) {
		uint32_t off = hw->write_log[i].off;
		uint32_t val = hw->write_log[i].val;

		if (off == r->r0 + PEACH_RING_MISC) {
			if (first_misc == UINT32_MAX) {
				first_misc = i;
				assert((val & PEACH_RING_MISC_ENABLE) == 0u);
				assert(val == 0u);
			}
			last_misc = i;
		} else if (off == r->r0 + PEACH_RING_BASE_LSB && base_lsb == UINT32_MAX) {
			base_lsb = i;
		} else if (off == r->r0 + PEACH_RING_BASE_MSB && base_msb == UINT32_MAX) {
			base_msb = i;
		} else if (off == r->r0 + PEACH_RING_ID && ring_id == UINT32_MAX) {
			ring_id = i;
		} else if (off == r->r2 + 0u && r2_hp == UINT32_MAX) {
			r2_hp = i;
		} else if (off == r->r2 + 4u && r2_tp == UINT32_MAX) {
			r2_tp = i;
		}
	}

	assert(first_misc != UINT32_MAX && last_misc != UINT32_MAX && first_misc < last_misc);
	assert(base_lsb != UINT32_MAX && base_msb != UINT32_MAX && ring_id != UINT32_MAX);
	assert(r2_hp != UINT32_MAX && r2_tp != UINT32_MAX);
	/* PEACH_RING_MISC pre-clear MUST precede BASE_LSB/MSB/RING_ID/HP/TP, and enable MUST come last */
	assert(first_misc < base_lsb);
	assert(first_misc < base_msb);
	assert(first_misc < ring_id);
	assert(first_misc < r2_hp);
	assert(first_misc < r2_tp);
	assert(base_lsb < last_misc && base_msb < last_misc && ring_id < last_misc);
	assert(r2_hp < last_misc && r2_tp < last_misc);
	assert(hw->write_log[last_misc].val == exp_misc);
}

static void
verify_ring_regs(struct test_hw *hw, const struct peach_srng *r, bool host_produces, bool idle_link)
{
	uint32_t size_words = r->entries * r->words;
	uint32_t exp_id = (r->words & PEACH_RING_ID_ENTRY_SIZE_MASK) |
	    (host_produces ? 0u : ((r->ring_id & 0xffu) << PEACH_RING_ID_RING_ID_SHIFT));
	uint32_t exp_misc = PEACH_RING_MISC_ENABLE |
	    (host_produces ? PEACH_RING_MISC_LOOP_CNT_DIS : 0u) |
	    (idle_link ? PEACH_RING_MISC_NO_RING_ID : 0u);

	assert(hw_rd32(hw, r->r0 + PEACH_RING_BASE_LSB) == r->iova);
	assert(hw_rd32(hw, r->r0 + PEACH_RING_BASE_MSB) ==
	    ((size_words & PEACH_RING_BASE_MSB_SIZE_MASK) << PEACH_RING_BASE_MSB_SIZE_SHIFT));
	assert(hw_rd32(hw, r->r0 + PEACH_RING_ID) == exp_id);
	assert(hw_rd32(hw, r->r0 + PEACH_RING_MISC) == exp_misc);

	if (host_produces) {
		assert(hw_rd32(hw, r->r0 + PEACH_SRC_RING_CONSUMER_INT0) == 0u);
		assert(hw_rd32(hw, r->r0 + PEACH_SRC_RING_CONSUMER_INT1) == 0u);
		if (!idle_link) {
			assert(hw_rd32(hw, r->r0 + PEACH_SRC_RING_TP_ADDR_LO) == r->theirs_iova);
			assert(hw_rd32(hw, r->r0 + PEACH_SRC_RING_TP_ADDR_HI) == 0u);
		} else {
			/* Idle link ring MUST NOT program TP shadow pointer */
			assert(hw_find_reg(hw, r->r0 + PEACH_SRC_RING_TP_ADDR_LO, false) == NULL);
		}
	} else {
		assert(hw_rd32(hw, r->r0 + PEACH_DST_RING_PRODUCER_INT) == 0u);
		assert(hw_rd32(hw, r->r0 + PEACH_DST_RING_HP_ADDR_LO) == r->theirs_iova);
		assert(hw_rd32(hw, r->r0 + PEACH_DST_RING_HP_ADDR_HI) == 0u);
	}
}

static void __attribute__((noinline))
test_plan_and_program(void)
{
	struct test_hw *hw = (struct test_hw *)calloc(1u, sizeof(*hw));
	struct peach_dp *dp = (struct peach_dp *)calloc(1u, sizeof(*dp));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1u, sizeof(*ce));
	struct peach_htt_rx *rx = (struct peach_htt_rx *)calloc(1u, sizeof(*rx));
	struct peach_io io;
	uint32_t i;

	assert(hw && dp && ce && rx);
	hw_init(hw, &io);
	setup_htt_rx(&io, ce, rx);

	/* Pre-seed REO registers to verify read-modify-write and diagnostic readback */
	hw_wr32(hw, PEACH_DP_REO_GEN_ENABLE, 0x00000001u);
	hw_wr32(hw, PEACH_DP_REO_MISC_CTRL, 0x80000000u | (0x5u << 17) | (0x7u << 21));
	hw_wr32(hw, PEACH_DP_REO_SW_COOKIE_CFG1, 0x0000abcdu);
	hw_wr32(hw, PEACH_DP_WBM_COOKIE_CONVERT, 0x00000040u);

	assert(!peach_dp_plan(NULL, &io, rx));
	assert(!peach_dp_plan(dp, NULL, rx));
	assert(!peach_dp_program(dp)); /* not planned yet */

	assert(peach_dp_plan(dp, &io, rx));
	assert(dp->planned);
	assert(!dp->programmed);
	assert(!dp->tx_ready);

	/* Strict Section 3 NC invariant: every NC alloc <= 64 KiB */
	assert(hw->nc_max_size <= 65536u);
	assert(dp->rel3.is_cached == true);
	assert(dp->idle.is_cached == true);
	assert(dp->tcl.is_cached == false);
	assert(dp->tx_comp.is_cached == false);
	assert(dp->reo.is_cached == false);
	assert(dp->reo_exc.is_cached == false);
	assert(dp->link_descs == 32767u);
	assert((dp->link_iova & (PEACH_DP_LINK_DESC_BYTES - 1u)) == 0u);
	assert((dp->reo_pool.iova & (PEACH_REO_QUEUE_ALIGN - 1u)) == 0u);
	assert(dp->reo_pool.bytes == PEACH_REO_POOL_BYTES);

	/* Pre-seed PEACH_RING_MISC with stale RING_ENABLE on all 6 rings to verify pre-clear ordering */
	hw_wr32(hw, dp->tcl.r0 + PEACH_RING_MISC, PEACH_RING_MISC_ENABLE | 0x3u);
	hw_wr32(hw, dp->tx_comp.r0 + PEACH_RING_MISC, PEACH_RING_MISC_ENABLE | 0x3u);
	hw_wr32(hw, dp->reo.r0 + PEACH_RING_MISC, PEACH_RING_MISC_ENABLE | 0x3u);
	hw_wr32(hw, dp->reo_exc.r0 + PEACH_RING_MISC, PEACH_RING_MISC_ENABLE | 0x3u);
	hw_wr32(hw, dp->rel3.r0 + PEACH_RING_MISC, PEACH_RING_MISC_ENABLE | 0x3u);
	hw_wr32(hw, dp->idle.r0 + PEACH_RING_MISC, PEACH_RING_MISC_ENABLE | 0x3u);
	hw->write_log_count = 0u;

	/* Watch dma_clean on the 256 KiB idle link ring during peach_dp_program */
	hw->watch_clean_va = dp->idle.va;
	hw->watch_clean_len = PEACH_DP_IDLE_ENTRIES * PEACH_DP_IDLE_ENTRY_WORDS * 4u;
	hw->watch_clean_hits = 0u;

	assert(peach_dp_program(dp));
	assert(dp->programmed);
	assert(hw->watch_clean_hits == 1u);

	/* Verify RING_ENABLE pre-clear ordering and final values on all 6 SRNG R0/R2 register blocks */
	verify_ring_preclear(hw, &dp->tcl, true, false);
	verify_ring_preclear(hw, &dp->tx_comp, false, false);
	verify_ring_preclear(hw, &dp->reo, false, false);
	verify_ring_preclear(hw, &dp->reo_exc, false, false);
	verify_ring_preclear(hw, &dp->rel3, false, false);
	verify_ring_preclear(hw, &dp->idle, true, true);

	verify_ring_regs(hw, &dp->tcl, true, false);
	verify_ring_regs(hw, &dp->tx_comp, false, false);
	verify_ring_regs(hw, &dp->reo, false, false);
	verify_ring_regs(hw, &dp->reo_exc, false, false);
	verify_ring_regs(hw, &dp->rel3, false, false);
	verify_ring_regs(hw, &dp->idle, true, true);

	/* Verify all 32767 idle link ring entries + HP doorbell */
	for (i = 0u; i < 32767u; i++) {
		const uint8_t *e = dp->idle.va + (size_t)i * 8u;
		uint32_t w0 = peach_rd32(e + 0u);
		uint32_t w1 = peach_rd32(e + 4u);

		assert(w0 == dp->link_iova + i * PEACH_DP_LINK_DESC_BYTES);
		assert(((w1 >> 8) & 0xfu) == PEACH_DP_RBM_IDLE_DESC);
		assert(((w1 >> 12) & 0xfffffu) == i);
	}
	assert(hw_rd32(hw, dp->idle.r2) == 32767u * PEACH_DP_IDLE_ENTRY_WORDS);

	/* Verify REO setup registers & cookie conversion diagnostic readbacks */
	assert(hw_rd32(hw, PEACH_DP_REO_GEN_ENABLE) ==
	    (0x00000001u | PEACH_DP_REO_GEN_AGING_LIST | PEACH_DP_REO_GEN_AGING_FLUSH));
	assert(hw_rd32(hw, PEACH_DP_REO_MISC_CTRL) == 0x80000000u);
	assert(hw_rd32(hw, PEACH_DP_REO_AGING_IX0 + 0u) == PEACH_DP_REO_AGING_BE_US);
	assert(hw_rd32(hw, PEACH_DP_REO_AGING_IX0 + 4u) == PEACH_DP_REO_AGING_BE_US);
	assert(hw_rd32(hw, PEACH_DP_REO_AGING_IX0 + 8u) == PEACH_DP_REO_AGING_BE_US);
	assert(hw_rd32(hw, PEACH_DP_REO_AGING_IX0 + 12u) == PEACH_DP_REO_AGING_VO_US);
	assert(hw_rd32(hw, PEACH_DP_REO_DEST_IX2) == PEACH_DP_REO_HASH_ALL_SW1);
	assert(hw_rd32(hw, PEACH_DP_REO_DEST_IX3) == PEACH_DP_REO_HASH_ALL_SW1);
	assert(dp->reo_cookie_cfg == 0x0000abcdu);
	assert(dp->wbm_cookie_convert == 0x00000040u);

	/* Verify peach_dp_set_peer & peach_dp_clear_peer + ColorOS TCL1 bank 0x0204 + V1 tcl_metadata 0x0401 */
	assert(PEACH_DP_BANK_STATION == 0x0204u);
	assert(PEACH_DP_TCL_META_VDEV_SHIFT == 2u && PEACH_DP_TCL_META_PDEV_SHIFT == 10u);
	peach_dp_set_peer(dp, 0u, 0x12345u, 0xbu);
	assert(dp->tcl_metadata == 0x0401u);
	peach_dp_set_peer(dp, 2u, 0x12345u, 0xbu);
	assert(dp->tx_ready);
	assert(hw_rd32(hw, PEACH_DP_TCL_BANK_CONFIG) == 0x0204u);
	assert(dp->vdev_id == 2u);
	assert(dp->tcl_metadata == (1u | (2u << 2) | (1u << 10)));
	assert(dp->search_index == 0x12345u);
	assert(dp->cache_set == 0xbu);

	peach_dp_clear_peer(dp);
	assert(!dp->tx_ready);

	hw_destroy(hw);
	free(rx);
	free(ce);
	free(dp);
	free(hw);
	printf("PASS: test_plan_and_program\n");
}

/* ---- TEST 2: TX, WBM2SW0 completions, EAPOL M4 tracking, ring full, wraparound -------------------- */

static void __attribute__((noinline))
test_tx_and_completions(void)
{
	struct test_hw *hw = (struct test_hw *)calloc(1u, sizeof(*hw));
	struct peach_dp *dp = (struct peach_dp *)calloc(1u, sizeof(*dp));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1u, sizeof(*ce));
	struct peach_htt_rx *rx = (struct peach_htt_rx *)calloc(1u, sizeof(*rx));
	struct peach_io io;
	uint8_t eth_frame[64];
	uint8_t eapol_frame[120];
	uint32_t clean_before;
	uint32_t i;

	assert(hw && dp && ce && rx);
	hw_init(hw, &io);
	setup_htt_rx(&io, ce, rx);
	assert(peach_dp_plan(dp, &io, rx));
	assert(peach_dp_program(dp));

	memset(eth_frame, 0xaa, sizeof(eth_frame));
	eth_frame[12] = 0x08u;
	eth_frame[13] = 0x00u;

	memset(eapol_frame, 0x55, sizeof(eapol_frame));
	eapol_frame[12] = 0x88u;
	eapol_frame[13] = 0x8eu;

	/* Before set_peer: tx_not_ready */
	assert(!peach_dp_tx(dp, eth_frame, sizeof(eth_frame), false));
	assert(dp->stats.tx_not_ready == 1u);

	peach_dp_set_peer(dp, 1u, 0x4321u, 0x5u);

	/* Reject too short / too long */
	assert(!peach_dp_tx(dp, eth_frame, 13u, false));
	assert(!peach_dp_tx(dp, eth_frame, PEACH_DP_TX_BUF_BYTES + 1u, false));
	assert(dp->stats.tx_too_long == 2u);

	/* Send 1 normal IPv4 frame + 1 EAPOL M4 frame */
	clean_before = hw->clean_count;
	assert(peach_dp_tx(dp, eth_frame, sizeof(eth_frame), false));
	assert(hw->clean_count == clean_before + 1u);
	assert(dp->in_flight_tx == 1u);
	assert(peach_dp_tx_eapol_pending(dp) == 0u);
	assert(hw_rd32(hw, dp->tcl.r2) == 1u * PEACH_DP_TCL_ENTRY_WORDS);

	/* Inspect TCL1 descriptor word-by-word (normal data: V1 tcl_metadata, hlos_tid_overwrite=0) */
	{
		const uint8_t *d = dp->tcl.va;
		uint32_t exp_meta = PEACH_DP_TCL_META_VDEV_TYPE |
		    (1u << PEACH_DP_TCL_META_VDEV_SHIFT) |
		    (1u << PEACH_DP_TCL_META_PDEV_SHIFT);

		assert(exp_meta == 0x0405u);
		assert(peach_rd32(d + 0u) == dp->tx_bufs[0].iova);
		assert(peach_rd32(d + 4u) == ((PEACH_DP_RBM_SW0 << 8) | (0u << 12)));
		assert(peach_rd32(d + 8u) == PEACH_DP_TCL_TX_NOTIFY_FRAME_3);
		assert(peach_rd32(d + 12u) == (exp_meta << PEACH_DP_TCL_CMD_NUM_SHIFT));
		assert(peach_rd32(d + 16u) == sizeof(eth_frame)); /* TO_FW = 0 */
		assert(peach_rd32(d + 20u) == (PEACH_DP_TCL_FLOW_OVERRIDE_3 | (1u << PEACH_DP_TCL_VDEV_SHIFT)));
		assert(peach_rd32(d + 24u) == (0x4321u | (0x5u << PEACH_DP_TCL_CACHE_SET_SHIFT)));
		assert(peach_rd32(d + 28u) == 0u);
		assert(memcmp(dp->tx_bufs[0].va, eth_frame, sizeof(eth_frame)) == 0);
	}

	assert(peach_dp_tx(dp, eapol_frame, sizeof(eapol_frame), true));
	assert(dp->in_flight_tx == 2u);
	assert(peach_dp_tx_eapol_pending(dp) == 1u);
	assert(dp->stats.tx_eapol == 1u);
	assert(hw_rd32(hw, dp->tcl.r2) == 2u * PEACH_DP_TCL_ENTRY_WORDS);
	/* EAPOL keeps TO_FW=0, w2|=0x300, TID_OVERWRITE=1, and flow_override=3 (w5|=0x6) */
	{
		const uint8_t *d = dp->tcl.va + 1u * 32u;

		assert(peach_rd32(d + 8u) == PEACH_DP_TCL_TX_NOTIFY_FRAME_3);
		assert(peach_rd32(d + 16u) == sizeof(eapol_frame));
		assert(peach_rd32(d + 20u) == (PEACH_DP_TCL_TID_OVERWRITE |
		    PEACH_DP_TCL_FLOW_OVERRIDE_3 | (1u << PEACH_DP_TCL_VDEV_SHIFT)));
	}

	/* Complete normal frame (cookie 0): M4 MUST still be pending */
	hw_push_tx_comp(dp, dp->tx_bufs[0].iova, 0u, PEACH_DP_REL_SRC_TQM, 0u);
	assert(peach_dp_poll(dp, ce, NULL, NULL, NULL) == 1u);
	assert(dp->in_flight_tx == 1u);
	assert(peach_dp_tx_eapol_pending(dp) == 1u);
	assert(dp->stats.tx_acked == 1u);
	assert(hw_rd32(hw, dp->tx_comp.r2 + 4u) == 1u * PEACH_DP_WBM_ENTRY_WORDS);

	/* Complete M4 frame (cookie 1): eapol_in_flight drops to 0 */
	hw_push_tx_comp(dp, dp->tx_bufs[1].iova, 1u, PEACH_DP_REL_SRC_TQM, 0u);
	assert(peach_dp_poll(dp, ce, NULL, NULL, NULL) == 1u);
	assert(dp->in_flight_tx == 0u);
	assert(peach_dp_tx_eapol_pending(dp) == 0u);
	assert(dp->stats.tx_acked == 2u);
	assert(hw_rd32(hw, dp->tx_comp.r2 + 4u) == 2u * PEACH_DP_WBM_ENTRY_WORDS);

	/* FIFO cookie check: next TX MUST allocate cookie 2 (NOT immediately reuse cookie 0 or 1!) */
	assert(peach_dp_tx(dp, eth_frame, sizeof(eth_frame), false));
	{
		const uint8_t *d = dp->tcl.va + 2u * 32u;
		uint32_t c = (peach_rd32(d + 4u) >> 12) & 0xfffffu;
		uint32_t iova = peach_rd32(d + 0u);

		assert(c == 2u);
		hw_push_tx_comp(dp, iova ^ 0x100u, c, PEACH_DP_REL_SRC_FW, 0u); /* bad addr, FW rsn=0 -> fwrel+ack */
		hw_push_tx_comp(dp, iova, c, PEACH_DP_REL_SRC_TQM, 3u);         /* not acked */
		assert(peach_dp_poll(dp, ce, NULL, NULL, NULL) == 2u);
		assert(dp->stats.tx_bad_cookie == 1u);
		assert(dp->stats.tx_fw_released == 1u);
		assert(dp->stats.tx_acked == 3u);
		assert(dp->stats.tx_not_acked == 1u);
		assert(dp->in_flight_tx == 0u);
	}
	/* Also test FW release with non-zero reason -> fw_released + not_acked, and FIFO cookie 3 */
	assert(peach_dp_tx(dp, eth_frame, sizeof(eth_frame), false));
	{
		const uint8_t *d = dp->tcl.va + 3u * 32u;
		uint32_t c = (peach_rd32(d + 4u) >> 12) & 0xfffffu;
		uint32_t iova = peach_rd32(d + 0u);

		assert(c == 3u);
		hw_push_tx_comp(dp, iova, c, PEACH_DP_REL_SRC_FW, 2u);
		assert(peach_dp_poll(dp, ce, NULL, NULL, NULL) == 1u);
		assert(dp->stats.tx_fw_released == 2u);
		assert(dp->stats.tx_acked == 3u);
		assert(dp->stats.tx_not_acked == 2u);
		assert(dp->in_flight_tx == 0u);
	}

	/* Advance TCL TP to current HP so we can test exact TCL ring full (511 entries) */
	*dp->tcl.theirs = dp->tcl.ours * dp->tcl.words;
	for (i = 0u; i < PEACH_DP_TCL_ENTRIES - 1u; i++) {
		assert(peach_dp_tx(dp, eth_frame, sizeof(eth_frame), false));
	}
	assert(dp->in_flight_tx == PEACH_DP_TCL_ENTRIES - 1u);
	/* 512th fails with tx_ring_full and does NOT leak a TX buffer */
	assert(!peach_dp_tx(dp, eth_frame, sizeof(eth_frame), false));
	assert(dp->stats.tx_ring_full == 1u);
	assert(dp->in_flight_tx == PEACH_DP_TCL_ENTRIES - 1u);

	/* Drain all 511 from TCL + complete them on WBM2SW0 */
	{
		uint32_t tp = (*dp->tcl.theirs / dp->tcl.words) % dp->tcl.entries;
		uint32_t drained = 0u;

		while (tp != dp->tcl.ours) {
			const uint8_t *d = dp->tcl.va + (size_t)tp * 32u;
			uint32_t c = (peach_rd32(d + 4u) >> 12) & 0xfffffu;
			uint32_t iova = peach_rd32(d + 0u);

			hw_push_tx_comp(dp, iova, c, PEACH_DP_REL_SRC_TQM, 0u);
			tp = (tp + 1u) % dp->tcl.entries;
			drained++;
		}
		assert(drained == PEACH_DP_TCL_ENTRIES - 1u);
		*dp->tcl.theirs = tp * dp->tcl.words;
		assert(peach_dp_poll(dp, ce, NULL, NULL, NULL) == PEACH_DP_TCL_ENTRIES - 1u);
		assert(dp->in_flight_tx == 0u);
	}

	/* Wraparound stress: 1300 TX + completions across TCL1 (512), WBM2SW0 (1024) & FIFO cookies (1023) */
	{
		uint32_t prev_c = UINT32_MAX;

		for (i = 0u; i < 1300u; i++) {
			uint32_t slot = dp->tcl.ours;
			bool eapol = (i % 17u == 0u);
			const uint8_t *d;
			uint32_t c, iova;

			assert(peach_dp_tx(dp, eapol ? eapol_frame : eth_frame,
			    eapol ? sizeof(eapol_frame) : sizeof(eth_frame), eapol));
			d = dp->tcl.va + (size_t)slot * 32u;
			c = (peach_rd32(d + 4u) >> 12) & 0xfffffu;
			iova = peach_rd32(d + 0u);
			if (prev_c != UINT32_MAX)
				assert(c == (prev_c + 1u) % PEACH_DP_TX_BUFS);
			prev_c = c;

			*dp->tcl.theirs = dp->tcl.ours * dp->tcl.words;
			hw_push_tx_comp(dp, iova, c, PEACH_DP_REL_SRC_TQM, 0u);
			assert(peach_dp_poll(dp, ce, NULL, NULL, NULL) == 1u);
			assert(dp->in_flight_tx == 0u);
			assert(peach_dp_tx_eapol_pending(dp) == 0u);
		}
	}

	hw_destroy(hw);
	free(rx);
	free(ce);
	free(dp);
	free(hw);
	printf("PASS: test_tx_and_completions\n");
}

/* ---- TEST 3: RX Ethernet II, LLC/SNAP decap, L3 pad, EAPOL, filtering, budget & refill ------------ */

static void __attribute__((noinline))
test_rx_and_filtering(void)
{
	struct test_hw *hw = (struct test_hw *)calloc(1u, sizeof(*hw));
	struct peach_dp *dp = (struct peach_dp *)calloc(1u, sizeof(*dp));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1u, sizeof(*ce));
	struct peach_htt_rx *rx = (struct peach_htt_rx *)calloc(1u, sizeof(*rx));
	struct rx_capture *cap = (struct rx_capture *)calloc(1u, sizeof(*cap));
	struct peach_io io;
	uint8_t eth[60];
	uint8_t eapol[99];
	uint8_t snap_arp[68];
	uint8_t snap_eapol[40];
	uint8_t bad_snap[40];
	uint32_t iova = 0u, inval_before, posted_before;
	uint32_t i;

	assert(hw && dp && ce && rx && cap);
	hw_init(hw, &io);
	setup_htt_rx(&io, ce, rx);
	assert(peach_dp_plan(dp, &io, rx));
	assert(peach_dp_program(dp));

	/* Firmware consumes 128 RX buffers so cookies 0..127 are owned by HW and can be recycled */
	fw_consume_refill(rx, 128u);

	/* Build sample payloads */
	for (i = 0u; i < sizeof(eth); i++)
		eth[i] = (uint8_t)(i + 1u);
	eth[12] = 0x08u;
	eth[13] = 0x00u;

	for (i = 0u; i < sizeof(eapol); i++)
		eapol[i] = (uint8_t)(0xa0u ^ i);
	eapol[12] = 0x88u;
	eapol[13] = 0x8eu;

	/* 802.3 RFC1042 LLC/SNAP ARP: DA[6] SA[6] Len[2] AA AA 03 00 00 00 08 06 payload[46] */
	for (i = 0u; i < 12u; i++)
		snap_arp[i] = (uint8_t)(0x10u + i);
	snap_arp[12] = 0x00u;
	snap_arp[13] = 54u;
	snap_arp[14] = 0xaau;
	snap_arp[15] = 0xaau;
	snap_arp[16] = 0x03u;
	snap_arp[17] = 0x00u;
	snap_arp[18] = 0x00u;
	snap_arp[19] = 0x00u;
	snap_arp[20] = 0x08u;
	snap_arp[21] = 0x06u;
	for (i = 22u; i < sizeof(snap_arp); i++)
		snap_arp[i] = (uint8_t)(0xc0u + (i - 22u));

	/* 802.3 RFC1042 LLC/SNAP EAPOL */
	for (i = 0u; i < 12u; i++)
		snap_eapol[i] = (uint8_t)(0x20u + i);
	snap_eapol[12] = 0x00u;
	snap_eapol[13] = 26u;
	snap_eapol[14] = 0xaau;
	snap_eapol[15] = 0xaau;
	snap_eapol[16] = 0x03u;
	snap_eapol[17] = 0x00u;
	snap_eapol[18] = 0x00u;
	snap_eapol[19] = 0x00u;
	snap_eapol[20] = 0x88u;
	snap_eapol[21] = 0x8eu;
	for (i = 22u; i < sizeof(snap_eapol); i++)
		snap_eapol[i] = (uint8_t)(0x33u + i);

	/* Non-RFC1042 LLC */
	memcpy(bad_snap, snap_eapol, sizeof(bad_snap));
	bad_snap[17] = 0x11u;

	/* 1. Ethernet II with l3_pad=0 (cookie 0) */
	inval_before = hw->inval_count;
	posted_before = rx->refill_posted;
	hw_fill_rx_buf(rx, 0u, 0u, PEACH_RX_DECAP_ETHERNET, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, eth, sizeof(eth));
	assert(peach_htt_rx_buf_va(rx, 0u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 0u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);
	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 1u);
	assert(cap->eth_count == 1u && cap->eapol_count == 0u);
	assert(cap->last_eth_len == sizeof(eth) && memcmp(cap->last_eth, eth, sizeof(eth)) == 0);
	/* 1 dma_inval before read + 1 dma_inval inside peach_htt_refill_post */
	assert(hw->inval_count >= inval_before + 2u);
	assert(rx->refill_posted == posted_before + 1u);
	assert(dp->stats.rx_recycled == 1u);

	/* 2. Ethernet II with l3_pad=2 (cookie 1) */
	hw_fill_rx_buf(rx, 1u, 2u, PEACH_RX_DECAP_ETHERNET, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, eth, sizeof(eth));
	assert(peach_htt_rx_buf_va(rx, 1u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 1u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);
	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 1u);
	assert(cap->eth_count == 2u);
	assert(cap->last_eth_len == sizeof(eth) && memcmp(cap->last_eth, eth, sizeof(eth)) == 0);

	/* 3. EAPOL 0x888e demux (cookie 2) */
	hw_fill_rx_buf(rx, 2u, 2u, PEACH_RX_DECAP_ETHERNET, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, eapol, sizeof(eapol));
	assert(peach_htt_rx_buf_va(rx, 2u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 2u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);
	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 1u);
	assert(cap->eth_count == 2u && cap->eapol_count == 1u);
	assert(cap->last_eapol_len == sizeof(eapol) && memcmp(cap->last_eapol, eapol, sizeof(eapol)) == 0);
	assert(dp->stats.rx_eapol == 1u && dp->stats.last_eapol_len == sizeof(eapol));

	/* 4. 802.3 LLC/SNAP -> Ethernet II conversion for ARP (cookie 3) and EAPOL (cookie 4) */
	hw_fill_rx_buf(rx, 3u, 0u, PEACH_RX_DECAP_8023, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, snap_arp, sizeof(snap_arp));
	assert(peach_htt_rx_buf_va(rx, 3u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 3u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	hw_fill_rx_buf(rx, 4u, 2u, PEACH_RX_DECAP_8023, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, snap_eapol, sizeof(snap_eapol));
	assert(peach_htt_rx_buf_va(rx, 4u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 4u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 2u);
	assert(cap->eth_count == 3u && cap->eapol_count == 2u);
	assert(dp->stats.rx_snap_converted == 2u);
	assert(cap->last_eth_len == sizeof(snap_arp) - 8u);
	assert(memcmp(cap->last_eth, snap_arp, 12u) == 0);
	assert(cap->last_eth[12] == 0x08u && cap->last_eth[13] == 0x06u);
	assert(memcmp(cap->last_eth + 14u, snap_arp + 22u, sizeof(snap_arp) - 22u) == 0);
	assert(cap->last_eapol_len == sizeof(snap_eapol) - 8u);
	assert(cap->last_eapol[12] == 0x88u && cap->last_eapol[13] == 0x8eu);
	assert(memcmp(cap->last_eapol + 14u, snap_eapol + 22u, sizeof(snap_eapol) - 22u) == 0);

	/* 5. Filtering cases (cookies 5..12 + link desc + bad cookie) */
	/* cookie 5: not done */
	hw_fill_rx_buf(rx, 5u, 0u, PEACH_RX_DECAP_ETHERNET, 0u, 0u, true, true, eth, sizeof(eth));
	assert(peach_htt_rx_buf_va(rx, 5u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 5u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	/* cookie 6: FCS error */
	hw_fill_rx_buf(rx, 6u, 0u, PEACH_RX_DECAP_ETHERNET, 1u << 31, PEACH_RX_DESC_MSDU_DONE, true, true, eth, sizeof(eth));
	assert(peach_htt_rx_buf_va(rx, 6u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 6u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	/* cookie 7: null data */
	hw_fill_rx_buf(rx, 7u, 0u, PEACH_RX_DECAP_ETHERNET, PEACH_RX_DESC_NULL_DATA, PEACH_RX_DESC_MSDU_DONE, true, true, eth, sizeof(eth));
	assert(peach_htt_rx_buf_va(rx, 7u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 7u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	/* cookie 8: continuation / multi-buffer */
	hw_fill_rx_buf(rx, 8u, 0u, PEACH_RX_DECAP_ETHERNET, 0u, PEACH_RX_DESC_MSDU_DONE, true, false, eth, sizeof(eth));
	assert(peach_htt_rx_buf_va(rx, 8u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 8u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_CONTINUATION, 0u);

	/* cookie 9: raw decap */
	hw_fill_rx_buf(rx, 9u, 0u, PEACH_RX_DECAP_RAW, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, eth, sizeof(eth));
	assert(peach_htt_rx_buf_va(rx, 9u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 9u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	/* cookie 10: non-RFC1042 802.3 */
	hw_fill_rx_buf(rx, 10u, 0u, PEACH_RX_DECAP_8023, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, bad_snap, sizeof(bad_snap));
	assert(peach_htt_rx_buf_va(rx, 10u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 10u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	/* cookie 11: oversize (1601 > PEACH_DP_FRAME_MAX) */
	hw_fill_rx_buf(rx, 11u, 0u, PEACH_RX_DECAP_ETHERNET, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, NULL, PEACH_DP_FRAME_MAX + 1u);
	assert(peach_htt_rx_buf_va(rx, 11u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 11u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	/* cookie 12: undersize (10 < 14) */
	hw_fill_rx_buf(rx, 12u, 0u, PEACH_RX_DECAP_ETHERNET, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, eth, 10u);
	assert(peach_htt_rx_buf_va(rx, 12u, &iova) != NULL);
	hw_push_reo_rx(dp, iova, 12u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	/* link desc on REO2SW1 */
	hw_push_reo_rx(dp, dp->link_iova, 0u, 0u, PEACH_DP_REO_BUF_TYPE_LINK_DESC);

	/* bad cookie */
	hw_push_reo_rx(dp, 0xdeadbeefu, 9999u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);

	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 10u);
	assert(cap->eth_count == 3u && cap->eapol_count == 2u); /* none delivered */
	assert(dp->stats.rx_not_done == 1u);
	assert(dp->stats.rx_errors == 1u);
	assert(dp->stats.rx_null_data == 1u);
	assert(dp->stats.rx_multi == 1u);
	assert(dp->stats.rx_not_ethernet == 2u);
	assert(dp->stats.rx_too_long == 2u);
	assert(dp->stats.rx_link_desc == 1u);
	assert(dp->stats.rx_bad_cookie == 1u);
	assert(dp->stats.rx_recycled == 13u); /* 5 delivered + 8 filtered buffers recycled */

	/* 6. Budget cap test: push 80 entries (cookies 20..99) -> 64 then 16 */
	for (i = 20u; i < 100u; i++) {
		hw_fill_rx_buf(rx, i, 0u, PEACH_RX_DECAP_ETHERNET, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, eth, sizeof(eth));
		assert(peach_htt_rx_buf_va(rx, i, &iova) != NULL);
		hw_push_reo_rx(dp, iova, i, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);
	}
	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == PEACH_DP_RX_BUDGET);
	assert(cap->eth_count == 3u + 64u);
	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 16u);
	assert(cap->eth_count == 3u + 80u);
	assert(dp->stats.rx_recycled == 13u + 80u);

	hw_destroy(hw);
	free(cap);
	free(rx);
	free(ce);
	free(dp);
	free(hw);
	printf("PASS: test_rx_and_filtering\n");
}

/* ---- TEST 4: REO2SW0 exception link-desc walk & WBM2SW3 scattered cached release ring ------------- */

static void __attribute__((noinline))
test_exceptions_and_rel3(void)
{
	struct test_hw *hw = (struct test_hw *)calloc(1u, sizeof(*hw));
	struct peach_dp *dp = (struct peach_dp *)calloc(1u, sizeof(*dp));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1u, sizeof(*ce));
	struct peach_htt_rx *rx = (struct peach_htt_rx *)calloc(1u, sizeof(*rx));
	struct rx_capture *cap = (struct rx_capture *)calloc(1u, sizeof(*cap));
	struct peach_io io;
	uint8_t *link;
	uint8_t bcast_arp[42];
	uint32_t iova = 0u, posted_before;
	uint32_t m;

	assert(hw && dp && ce && rx && cap);
	hw_init(hw, &io);
	setup_htt_rx(&io, ce, rx);
	assert(peach_dp_plan(dp, &io, rx));
	assert(peach_dp_program(dp));

	fw_consume_refill(rx, 32u);

	/* Populate link descriptor #7 with 4 valid MSDU cookies (10..13) + zero terminator */
	link = dp->link_va + 7u * PEACH_DP_LINK_DESC_BYTES;
	memset(link, 0, PEACH_DP_LINK_DESC_BYTES);
	for (m = 0u; m < 4u; m++) {
		uint32_t c = 10u + m;
		uint8_t *info = link + PEACH_DP_LINK_MSDU_AT + m * PEACH_DP_LINK_MSDU_BYTES;

		assert(peach_htt_rx_buf_va(rx, c, &iova) != NULL);
		peach_wr32(info + 0u, iova);
		peach_wr32(info + 4u, (PEACH_DP_RBM_SW1 << 8) | (c << 12));
	}

	/* Watch dma_inval(link, 128) on exception walk */
	hw->watch_inval_va = link;
	hw->watch_inval_len = PEACH_DP_LINK_DESC_BYTES;
	hw->watch_inval_hits = 0u;
	posted_before = rx->refill_posted;

	/* 1. Link descriptor on REO2SW0 */
	hw_push_reo_exc(dp, dp->link_iova + 7u * PEACH_DP_LINK_DESC_BYTES, 7u,
	    PEACH_DP_REO_BUF_TYPE_LINK_DESC | (1u << PEACH_DP_REO_PUSH_SHIFT) | (5u << PEACH_DP_REO_ERR_SHIFT));

	/* 2. Direct single MSDU on REO2SW0 (cookie 14) */
	assert(peach_htt_rx_buf_va(rx, 14u, &iova) != NULL);
	hw_push_reo_exc(dp, iova, 14u, (2u << PEACH_DP_REO_PUSH_SHIFT) | (9u << PEACH_DP_REO_ERR_SHIFT));

	/* 3. Foreign link descriptor (out of range) */
	hw_push_reo_exc(dp, 0x3fff0000u, 50000u, PEACH_DP_REO_BUF_TYPE_LINK_DESC);

	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 3u);
	assert(hw->watch_inval_hits == 1u);
	assert(dp->stats.exc_entries == 3u);
	assert(dp->stats.exc_links == 1u);
	assert(dp->stats.exc_buf_recycled == 5u);
	assert(dp->stats.exc_link_foreign == 1u);
	assert(rx->refill_posted == posted_before + 5u);
	assert(hw_rd32(hw, dp->reo_exc.r2 + 4u) == 3u * PEACH_DP_REO_ENTRY_WORDS);

	/* 4. WBM2SW3 (scattered cached ring!) release entries: verify dma_inval(entry, 32)! */
	hw->watch_inval_va = dp->rel3.va + 0u;
	hw->watch_inval_len = PEACH_DP_WBM_ENTRY_WORDS * 4u;
	hw->watch_inval_hits = 0u;
	posted_before = rx->refill_posted;

	/* Entry 0: RXDMA error release (cookie 20) */
	assert(peach_htt_rx_buf_va(rx, 20u, &iova) != NULL);
	hw_push_rel3(dp, iova, 20u, PEACH_DP_REL_SRC_RXDMA, 0u, 0u);

	/* Entry 1: REO QUEUE_ADDR_ZERO broadcast ARP (cookie 21) -> delivered AND recycled */
	memset(bcast_arp, 0xff, 6u);
	memset(bcast_arp + 6u, 0x22, 6u);
	bcast_arp[12] = 0x08u;
	bcast_arp[13] = 0x06u;
	memset(bcast_arp + 14u, 0x77, sizeof(bcast_arp) - 14u);
	hw_fill_rx_buf(rx, 21u, 0u, PEACH_RX_DECAP_ETHERNET, PEACH_RX_DESC_MCBC,
	    PEACH_RX_DESC_MSDU_DONE, true, true, bcast_arp, sizeof(bcast_arp));
	assert(peach_htt_rx_buf_va(rx, 21u, &iova) != NULL);
	hw_push_rel3(dp, iova, 21u, PEACH_DP_REL_SRC_REO, 0u, PEACH_DP_REO_ERR_QUEUE_ADDR_ZERO);

	/* Entry 2: Foreign/bad cookie */
	hw_push_rel3(dp, 0x11223344u, 9999u, PEACH_DP_REL_SRC_REO, 0u, 1u);

	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 3u);
	assert(hw->watch_inval_hits == 1u); /* dma_inval(rel3_entry, 32) confirmed! */
	assert(dp->stats.rel_entries == 3u);
	assert(dp->stats.rel_recycled == 2u);
	assert(dp->stats.rel_delivered == 1u);
	assert(dp->stats.rel_other == 1u);
	assert(dp->stats.rel_by_source[PEACH_DP_REL_SRC_RXDMA] == 1u);
	assert(dp->stats.rel_by_source[PEACH_DP_REL_SRC_REO] == 2u);
	assert(cap->eth_count == 1u && cap->last_eth_len == sizeof(bcast_arp));
	assert(memcmp(cap->last_eth, bcast_arp, sizeof(bcast_arp)) == 0);
	assert(rx->refill_posted == posted_before + 2u);
	assert(hw_rd32(hw, dp->rel3.r2 + 4u) == 3u * PEACH_DP_WBM_ENTRY_WORDS);

	hw_destroy(hw);
	free(cap);
	free(rx);
	free(ce);
	free(dp);
	free(hw);
	printf("PASS: test_exceptions_and_rel3\n");
}

/* ---- TEST 5: Monotonic ReoPool, REO queue descriptors, and ADDBA / DELBA Block Ack ---------------- */

static void __attribute__((noinline))
test_reo_pool_and_ba(void)
{
	struct test_hw *hw = (struct test_hw *)calloc(1u, sizeof(*hw));
	struct peach_dp *dp = (struct peach_dp *)calloc(1u, sizeof(*dp));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1u, sizeof(*ce));
	struct peach_htt_rx *rx = (struct peach_htt_rx *)calloc(1u, sizeof(*rx));
	struct peach_io io;
	void *va = NULL;
	uint32_t iova = 0u, prev_iova = 0u;
	uint32_t slots = 0u;

	assert(hw && dp && ce && rx);
	hw_init(hw, &io);
	setup_htt_rx(&io, ce, rx);
	assert(peach_dp_plan(dp, &io, rx));

	/* Test QoS & non-QoS REO queue descriptor layouts + dma_clean */
	assert(peach_reo_pool_alloc(dp, PEACH_REO_QOS_BYTES, &va, &iova));
	assert((iova & (PEACH_REO_QUEUE_ALIGN - 1u)) == 0u);
	hw->watch_clean_va = va;
	hw->watch_clean_len = PEACH_REO_QOS_BYTES;
	hw->watch_clean_hits = 0u;

	/* QoS TID 0 with ba_win=1 -> hardware rule forces window=2, AC=0 (BE), no RETRY */
	peach_reo_queue_init(dp, va, 0u, 1u, 0u);
	assert(hw->watch_clean_hits == 1u);
	{
		const uint8_t *q = (const uint8_t *)va;
		uint32_t info0 = peach_rd32(q + 8u);

		assert(peach_rd32(q + 0u) == (PEACH_REO_DESC_OWNER_REO |
		    (PEACH_REO_DESC_TYPE_QUEUE << 4) | (PEACH_REO_QUEUE_MAGIC0 << 8)));
		assert(peach_rd32(q + 4u) == 0u);
		assert((info0 & PEACH_REO_QUEUE_VLD) != 0u);
		assert(((info0 >> PEACH_REO_QUEUE_LINK_CNT_SHIFT) & 0x3u) == 1u);
		assert(((info0 >> PEACH_REO_QUEUE_AC_SHIFT) & 0x3u) == 0u);
		assert((info0 & PEACH_REO_QUEUE_RETRY) == 0u);
		assert(((info0 >> PEACH_REO_QUEUE_BA_WIN_SHIFT) & PEACH_REO_QUEUE_BA_WIN_MASK) == 1u); /* win-1 = 1 */
		assert((info0 & PEACH_REO_QUEUE_IGNORE_AMPDU) != 0u);
		assert(peach_rd32(q + 12u) == 0u);
		/* 3 extension descriptors with magic1/2/3 */
		assert(peach_rd32(q + 128u) == (PEACH_REO_DESC_OWNER_REO |
		    (PEACH_REO_DESC_TYPE_QUEUE_EXT << 4) | (PEACH_REO_QUEUE_MAGIC1 << 8)));
		assert(peach_rd32(q + 256u) == (PEACH_REO_DESC_OWNER_REO |
		    (PEACH_REO_DESC_TYPE_QUEUE_EXT << 4) | (PEACH_REO_QUEUE_MAGIC2 << 8)));
		assert(peach_rd32(q + 384u) == (PEACH_REO_DESC_OWNER_REO |
		    (PEACH_REO_DESC_TYPE_QUEUE_EXT << 4) | (PEACH_REO_QUEUE_MAGIC3 << 8)));
	}

	/* QoS TID 6 (VO, AC=3) with ba_win=64, ssn=0x345 */
	prev_iova = iova;
	assert(peach_reo_pool_alloc(dp, PEACH_REO_QOS_BYTES, &va, &iova));
	assert(iova == prev_iova + PEACH_REO_QOS_BYTES);
	peach_reo_queue_init(dp, va, 6u, 64u, 0x345u);
	{
		const uint8_t *q = (const uint8_t *)va;
		uint32_t info0 = peach_rd32(q + 8u);

		assert(peach_rd32(q + 4u) == 6u);
		assert(((info0 >> PEACH_REO_QUEUE_AC_SHIFT) & 0x3u) == 3u);
		assert(((info0 >> PEACH_REO_QUEUE_BA_WIN_SHIFT) & PEACH_REO_QUEUE_BA_WIN_MASK) == 63u);
		assert(peach_rd32(q + 12u) == (0x345u << PEACH_REO_QUEUE_SSN_SHIFT));
	}

	/* Non-QoS TID 16 (128B only, window=1 with RETRY bit) */
	prev_iova = iova;
	assert(peach_reo_pool_alloc(dp, PEACH_REO_NONQOS_BYTES, &va, &iova));
	assert(iova == prev_iova + PEACH_REO_QOS_BYTES);
	hw->watch_clean_va = va;
	hw->watch_clean_len = PEACH_REO_NONQOS_BYTES;
	hw->watch_clean_hits = 0u;
	peach_reo_queue_init(dp, va, PEACH_STA_NONQOS_TID, 1u, 0u);
	assert(hw->watch_clean_hits == 1u);
	{
		const uint8_t *q = (const uint8_t *)va;
		uint32_t info0 = peach_rd32(q + 8u);

		assert(peach_rd32(q + 4u) == PEACH_STA_NONQOS_TID);
		assert((info0 & PEACH_REO_QUEUE_RETRY) != 0u);
		assert(((info0 >> PEACH_REO_QUEUE_BA_WIN_SHIFT) & PEACH_REO_QUEUE_BA_WIN_MASK) == 0u);
	}

	/* Monotonic exhaustion check: drain remaining 2 MiB pool, NEVER wraps or reuses! */
	assert(!peach_reo_pool_alloc(dp, 0u, &va, &iova));
	prev_iova = iova;
	while (peach_reo_pool_alloc(dp, PEACH_REO_QOS_BYTES, &va, &iova)) {
		assert(iova > prev_iova);
		assert((iova & (PEACH_REO_QUEUE_ALIGN - 1u)) == 0u);
		prev_iova = iova;
		slots++;
	}
	/* 2 MiB = 4096 * 512B; we used 512 + 512 + 128 = 1152B, leaving 4093 * 512B + 384B */
	assert(slots == 4093u);
	/* Remaining 384B allows 3 x 128B allocs, then 128B fails cleanly without wrapping */
	assert(peach_reo_pool_alloc(dp, PEACH_REO_NONQOS_BYTES, &va, &iova));
	assert(iova > prev_iova);
	prev_iova = iova;
	assert(peach_reo_pool_alloc(dp, PEACH_REO_NONQOS_BYTES, &va, &iova));
	assert(iova > prev_iova);
	prev_iova = iova;
	assert(peach_reo_pool_alloc(dp, PEACH_REO_NONQOS_BYTES, &va, &iova));
	assert(iova > prev_iova);
	assert(dp->reo_pool.cursor == PEACH_REO_POOL_BYTES);
	assert(!peach_reo_pool_alloc(dp, PEACH_REO_NONQOS_BYTES, &va, &iova));
	assert(dp->reo_pool.cursor == PEACH_REO_POOL_BYTES); /* never wrapped! */

	/* Block Ack: ADDBA Request parse + ADDBA Response build + DELBA parse */
	{
		uint8_t addba_req[33];
		uint8_t delba[30];
		uint8_t resp[64];
		struct peach_ba_req req;
		const uint8_t ap_mac[6] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 };
		const uint8_t sta_mac[6] = { 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee };
		uint32_t resp_len;

		memset(addba_req, 0, sizeof(addba_req));
		addba_req[0] = PEACH_DOT11_SUBTYPE_ACTION;
		addba_req[1] = 0u;
		memcpy(addba_req + 4u, sta_mac, 6u);
		memcpy(addba_req + 10u, ap_mac, 6u);
		memcpy(addba_req + 16u, ap_mac, 6u);
		addba_req[24] = PEACH_BA_CATEGORY;
		addba_req[25] = PEACH_BA_ACTION_ADDBA_REQ;
		addba_req[26] = 0x2au; /* dialog_token */
		/* A-MSDU=1, immediate=1, tid=5, win=64 */
		peach_wr16(addba_req + 27u, (uint16_t)(1u | 2u | (5u << 2) | (64u << 6)));
		peach_wr16(addba_req + 29u, 5000u);        /* timeout */
		peach_wr16(addba_req + 31u, (uint16_t)(0x789u << 4)); /* ssn */

		assert(peach_ba_parse_action(addba_req, sizeof(addba_req), &req));
		assert(req.valid);
		assert(req.action == PEACH_BA_ACTION_ADDBA_REQ);
		assert(req.dialog_token == 0x2au);
		assert(req.policy_immediate == true);
		assert(req.tid == 5u);
		assert(req.win_size == 64u);
		assert(req.timeout == 5000u);
		assert(req.ssn == 0x789u);

		/* Build accepted ADDBA Response */
		resp_len = peach_ba_build_addba_resp(resp, sizeof(resp),
		    ap_mac, sta_mac, ap_mac, 0x123u, &req, PEACH_BA_STATUS_SUCCESS, 64u);
		assert(resp_len == 33u);
		assert(resp[0] == PEACH_DOT11_SUBTYPE_ACTION && resp[1] == 0u);
		assert(memcmp(resp + 4u, ap_mac, 6u) == 0);
		assert(memcmp(resp + 10u, sta_mac, 6u) == 0);
		assert(memcmp(resp + 16u, ap_mac, 6u) == 0);
		assert(peach_rd16(resp + 22u) == (0x123u << 4));
		assert(resp[24] == PEACH_BA_CATEGORY);
		assert(resp[25] == PEACH_BA_ACTION_ADDBA_RESP);
		assert(resp[26] == 0x2au);
		assert(peach_rd16(resp + 27u) == PEACH_BA_STATUS_SUCCESS);
		assert(peach_rd16(resp + 29u) == (uint16_t)(2u | (5u << 2) | (64u << 6)));
		assert(peach_rd16(resp + 31u) == 5000u);

		/* Build declined ADDBA Response -> window=0, timeout=0 */
		resp_len = peach_ba_build_addba_resp(resp, sizeof(resp),
		    ap_mac, sta_mac, ap_mac, 0x124u, &req, PEACH_BA_STATUS_DECLINED, 64u);
		assert(resp_len == 33u);
		assert(peach_rd16(resp + 27u) == PEACH_BA_STATUS_DECLINED);
		assert(peach_rd16(resp + 29u) == (uint16_t)(2u | (5u << 2)));
		assert(peach_rd16(resp + 31u) == 0u);

		/* Capacity check */
		assert(peach_ba_build_addba_resp(resp, 32u, ap_mac, sta_mac, ap_mac, 1u, &req, 0u, 64u) == 0u);

		/* Parse ADDBA Response should return false (only ADDBA_REQ=0 and DELBA=2) */
		assert(!peach_ba_parse_action(resp, 33u, &req));

		/* Parse DELBA */
		memset(delba, 0, sizeof(delba));
		delba[0] = PEACH_DOT11_SUBTYPE_ACTION;
		delba[24] = PEACH_BA_CATEGORY;
		delba[25] = PEACH_BA_ACTION_DELBA;
		peach_wr16(delba + 26u, (uint16_t)((1u << 11) | (7u << 12)));
		peach_wr16(delba + 28u, 39u);

		assert(peach_ba_parse_action(delba, sizeof(delba), &req));
		assert(req.valid);
		assert(req.action == PEACH_BA_ACTION_DELBA);
		assert(req.tid == 7u);

		/* Negative parse checks */
		assert(!peach_ba_parse_action(addba_req, 32u, &req)); /* truncated */
		assert(!peach_ba_parse_action(delba, 29u, &req));     /* truncated */
		addba_req[1] = 0x40u;                                 /* protected */
		assert(!peach_ba_parse_action(addba_req, sizeof(addba_req), &req));
		addba_req[1] = 0u;
		addba_req[0] = PEACH_DOT11_SUBTYPE_BEACON;            /* wrong subtype */
		assert(!peach_ba_parse_action(addba_req, sizeof(addba_req), &req));
		addba_req[0] = PEACH_DOT11_SUBTYPE_ACTION;
		addba_req[24] = 4u;                                   /* wrong category */
		assert(!peach_ba_parse_action(addba_req, sizeof(addba_req), &req));
	}

	hw_destroy(hw);
	free(rx);
	free(ce);
	free(dp);
	free(hw);
	printf("PASS: test_reo_pool_and_ba\n");
}

/* ---- TEST 6: peach_dp_stop() and !rx->ready guard ------------------------------------------------- */

static void __attribute__((noinline))
test_stop_and_rx_ready_guard(void)
{
	struct test_hw *hw = (struct test_hw *)calloc(1u, sizeof(*hw));
	struct peach_dp *dp = (struct peach_dp *)calloc(1u, sizeof(*dp));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1u, sizeof(*ce));
	struct peach_htt_rx *rx = (struct peach_htt_rx *)calloc(1u, sizeof(*rx));
	struct rx_capture *cap = (struct rx_capture *)calloc(1u, sizeof(*cap));
	struct peach_io io;
	uint8_t eth[60];
	uint32_t iova = 0u, writes_before;

	assert(hw && dp && ce && rx && cap);
	hw_init(hw, &io);
	setup_htt_rx(&io, ce, rx);
	memset(eth, 0x3cu, sizeof(eth));
	eth[12] = 0x08u;
	eth[13] = 0x00u;

	/* peach_dp_stop(NULL) and peach_dp_stop() before program are safe no-ops */
	peach_dp_stop(NULL);
	assert(peach_dp_plan(dp, &io, rx));
	writes_before = dp->reg_writes;
	peach_dp_stop(dp);
	assert(dp->reg_writes == writes_before);
	assert(!dp->programmed && !dp->tx_ready);

	assert(peach_dp_program(dp));
	peach_dp_set_peer(dp, 0u, 0x100u, 0x2u);
	assert(dp->programmed && dp->tx_ready);

	/* !rx->ready guard: reject RX cookies across REO2SW1, REO2SW0, and WBM2SW3 when rx->ready == false */
	fw_consume_refill(rx, 8u);
	hw_fill_rx_buf(rx, 0u, 0u, PEACH_RX_DECAP_ETHERNET, 0u, PEACH_RX_DESC_MSDU_DONE, true, true, eth, sizeof(eth));
	assert(peach_htt_rx_buf_va(rx, 0u, &iova) != NULL);

	rx->ready = false;
	hw_push_reo_rx(dp, iova, 0u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);
	hw_push_reo_exc(dp, iova, 0u, 0u);
	hw_push_rel3(dp, iova, 0u, PEACH_DP_REL_SRC_REO, 0u, PEACH_DP_REO_ERR_QUEUE_ADDR_ZERO);

	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 3u);
	assert(cap->eth_count == 0u && cap->eapol_count == 0u);
	assert(dp->stats.rx_bad_cookie == 1u);
	assert(dp->stats.exc_buf_other == 1u);
	assert(dp->stats.rel_other == 1u);
	assert(dp->stats.rx_recycled == 0u && dp->stats.exc_buf_recycled == 0u && dp->stats.rel_recycled == 0u);

	/* Once rx->ready == true, valid cookie is delivered and recycled normally */
	rx->ready = true;
	hw_push_reo_rx(dp, iova, 0u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST, 0u);
	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 1u);
	assert(cap->eth_count == 1u && dp->stats.rx_recycled == 1u);

	/* peach_dp_stop() clears PEACH_RING_MISC = 0 on all 6 DP SRNGs and clears programmed/tx_ready */
	assert((hw_rd32(hw, dp->tcl.r0 + PEACH_RING_MISC) & PEACH_RING_MISC_ENABLE) != 0u);
	assert((hw_rd32(hw, dp->tx_comp.r0 + PEACH_RING_MISC) & PEACH_RING_MISC_ENABLE) != 0u);
	assert((hw_rd32(hw, dp->reo.r0 + PEACH_RING_MISC) & PEACH_RING_MISC_ENABLE) != 0u);
	assert((hw_rd32(hw, dp->reo_exc.r0 + PEACH_RING_MISC) & PEACH_RING_MISC_ENABLE) != 0u);
	assert((hw_rd32(hw, dp->rel3.r0 + PEACH_RING_MISC) & PEACH_RING_MISC_ENABLE) != 0u);
	assert((hw_rd32(hw, dp->idle.r0 + PEACH_RING_MISC) & PEACH_RING_MISC_ENABLE) != 0u);

	writes_before = dp->reg_writes;
	peach_dp_stop(dp);
	assert(dp->reg_writes == writes_before + 6u);
	assert(hw_rd32(hw, dp->tcl.r0 + PEACH_RING_MISC) == 0u);
	assert(hw_rd32(hw, dp->tx_comp.r0 + PEACH_RING_MISC) == 0u);
	assert(hw_rd32(hw, dp->reo.r0 + PEACH_RING_MISC) == 0u);
	assert(hw_rd32(hw, dp->reo_exc.r0 + PEACH_RING_MISC) == 0u);
	assert(hw_rd32(hw, dp->rel3.r0 + PEACH_RING_MISC) == 0u);
	assert(hw_rd32(hw, dp->idle.r0 + PEACH_RING_MISC) == 0u);
	assert(!dp->programmed && !dp->tx_ready);

	/* After stop: TX and poll are no-ops, and a second stop writes zero registers */
	assert(!peach_dp_tx(dp, eth, sizeof(eth), false));
	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 0u);
	writes_before = dp->reg_writes;
	peach_dp_stop(dp);
	assert(dp->reg_writes == writes_before);

	hw_destroy(hw);
	free(cap);
	free(rx);
	free(ce);
	free(dp);
	free(hw);
	printf("PASS: test_stop_and_rx_ready_guard\n");
}

/* ---- TEST 7: WBM2SW3 ColorOS pre-auth EAPOL-only paths & RX_DESC_ERRORS bypass -------------------- */

static void __attribute__((noinline))
test_wbm2sw3_preauth_eapol(void)
{
	struct test_hw *hw = (struct test_hw *)calloc(1u, sizeof(*hw));
	struct peach_dp *dp = (struct peach_dp *)calloc(1u, sizeof(*dp));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1u, sizeof(*ce));
	struct peach_htt_rx *rx = (struct peach_htt_rx *)calloc(1u, sizeof(*rx));
	struct rx_capture *cap = (struct rx_capture *)calloc(1u, sizeof(*cap));
	struct peach_io io;
	uint8_t eapol[99];
	uint8_t snap_eapol[40];
	uint8_t ipv4[60];
	uint32_t iova = 0u, i;

	assert(hw && dp && ce && rx && cap);
	hw_init(hw, &io);
	setup_htt_rx(&io, ce, rx);
	assert(peach_dp_plan(dp, &io, rx));
	assert(peach_dp_program(dp));
	fw_consume_refill(rx, 32u);

	for (i = 0u; i < sizeof(eapol); i++)
		eapol[i] = (uint8_t)(0xb0u ^ i);
	eapol[12] = 0x88u;
	eapol[13] = 0x8eu;

	for (i = 0u; i < 12u; i++)
		snap_eapol[i] = (uint8_t)(0x20u + i);
	snap_eapol[12] = 0x00u; snap_eapol[13] = 26u;
	snap_eapol[14] = 0xaau; snap_eapol[15] = 0xaau; snap_eapol[16] = 0x03u;
	snap_eapol[17] = 0x00u; snap_eapol[18] = 0x00u; snap_eapol[19] = 0x00u;
	snap_eapol[20] = 0x88u; snap_eapol[21] = 0x8eu;
	for (i = 22u; i < sizeof(snap_eapol); i++)
		snap_eapol[i] = (uint8_t)(0x44u + i);

	for (i = 0u; i < sizeof(ipv4); i++)
		ipv4[i] = (uint8_t)(0x10u + i);
	ipv4[12] = 0x08u;
	ipv4[13] = 0x00u;

	/* 1. RXDMA + ROUTE (push=1) with PEACH_RX_DESC_ERRORS set + EAPOL -> delivered */
	hw_fill_rx_buf(rx, 0u, 0u, PEACH_RX_DECAP_ETHERNET, PEACH_RX_DESC_ERRORS,
	    PEACH_RX_DESC_MSDU_DONE, true, true, eapol, sizeof(eapol));
	assert(peach_htt_rx_buf_va(rx, 0u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 0u, PEACH_DP_REL_SRC_RXDMA, PEACH_DP_REL_PUSH_ROUTE, 0u, 0u, 0u);

	/* 2. REO + ROUTE (push=1) with PEACH_RX_DESC_ERRORS set + 802.3 SNAP EAPOL -> delivered */
	hw_fill_rx_buf(rx, 1u, 2u, PEACH_RX_DECAP_8023, PEACH_RX_DESC_ERRORS,
	    PEACH_RX_DESC_MSDU_DONE, true, true, snap_eapol, sizeof(snap_eapol));
	assert(peach_htt_rx_buf_va(rx, 1u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 1u, PEACH_DP_REL_SRC_REO, 0u, 0u, PEACH_DP_REL_PUSH_ROUTE, 0u);

	/* 3. RXDMA + ERR(5=UNENCRYPTED) with PEACH_RX_DESC_ERRORS set + EAPOL -> delivered */
	hw_fill_rx_buf(rx, 2u, 0u, PEACH_RX_DECAP_ETHERNET, PEACH_RX_DESC_ERRORS,
	    PEACH_RX_DESC_MSDU_DONE, true, true, eapol, sizeof(eapol));
	assert(peach_htt_rx_buf_va(rx, 2u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 2u, PEACH_DP_REL_SRC_RXDMA, PEACH_DP_REL_PUSH_ERR,
	    PEACH_DP_RXDMA_ERR_UNENCRYPTED, 0u, 0u);

	/* 4. RXDMA + ERR(8=DECRYPT) with PEACH_RX_DESC_ERRORS set + EAPOL -> delivered */
	hw_fill_rx_buf(rx, 3u, 0u, PEACH_RX_DECAP_ETHERNET, PEACH_RX_DESC_ERRORS,
	    PEACH_RX_DESC_MSDU_DONE, true, true, eapol, sizeof(eapol));
	assert(peach_htt_rx_buf_va(rx, 3u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 3u, PEACH_DP_REL_SRC_RXDMA, PEACH_DP_REL_PUSH_ERR,
	    PEACH_DP_RXDMA_ERR_DECRYPT, 0u, 0u);

	/* 5. RXDMA + ERR(17=UNAUTH_WDS) with PEACH_RX_DESC_ERRORS set + EAPOL -> delivered */
	hw_fill_rx_buf(rx, 4u, 0u, PEACH_RX_DECAP_ETHERNET, PEACH_RX_DESC_ERRORS,
	    PEACH_RX_DESC_MSDU_DONE, true, true, eapol, sizeof(eapol));
	assert(peach_htt_rx_buf_va(rx, 4u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 4u, PEACH_DP_REL_SRC_RXDMA, PEACH_DP_REL_PUSH_ERR,
	    PEACH_DP_RXDMA_ERR_UNAUTH_WDS, 0u, 0u);

	/* 6..8. Non-EAPOL IPv4 on all 3 paths -> silently dropped (wbm_err_drop++), recycled */
	hw_fill_rx_buf(rx, 5u, 0u, PEACH_RX_DECAP_ETHERNET, 0u,
	    PEACH_RX_DESC_MSDU_DONE, true, true, ipv4, sizeof(ipv4));
	assert(peach_htt_rx_buf_va(rx, 5u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 5u, PEACH_DP_REL_SRC_RXDMA, PEACH_DP_REL_PUSH_ROUTE, 0u, 0u, 0u);

	hw_fill_rx_buf(rx, 6u, 0u, PEACH_RX_DECAP_ETHERNET, 0u,
	    PEACH_RX_DESC_MSDU_DONE, true, true, ipv4, sizeof(ipv4));
	assert(peach_htt_rx_buf_va(rx, 6u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 6u, PEACH_DP_REL_SRC_REO, 0u, 0u, PEACH_DP_REL_PUSH_ROUTE, 0u);

	hw_fill_rx_buf(rx, 7u, 0u, PEACH_RX_DECAP_ETHERNET, 0u,
	    PEACH_RX_DESC_MSDU_DONE, true, true, ipv4, sizeof(ipv4));
	assert(peach_htt_rx_buf_va(rx, 7u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 7u, PEACH_DP_REL_SRC_RXDMA, PEACH_DP_REL_PUSH_ERR,
	    PEACH_DP_RXDMA_ERR_UNENCRYPTED, 0u, 0u);

	/* 9. Unmatched RXDMA error code (1 = FCS) with EAPOL -> dropped, NOT delivered */
	hw_fill_rx_buf(rx, 8u, 0u, PEACH_RX_DECAP_ETHERNET, 0u,
	    PEACH_RX_DESC_MSDU_DONE, true, true, eapol, sizeof(eapol));
	assert(peach_htt_rx_buf_va(rx, 8u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 8u, PEACH_DP_REL_SRC_RXDMA, PEACH_DP_REL_PUSH_ERR, 1u, 0u, 0u);

	/* 10. RXDMA + ROUTE with EAPOL but missing MSDU_DONE -> rejected */
	hw_fill_rx_buf(rx, 9u, 0u, PEACH_RX_DECAP_ETHERNET, PEACH_RX_DESC_ERRORS,
	    0u, true, true, eapol, sizeof(eapol));
	assert(peach_htt_rx_buf_va(rx, 9u, &iova) != NULL);
	hw_push_rel3_ex(dp, iova, 9u, PEACH_DP_REL_SRC_RXDMA, PEACH_DP_REL_PUSH_ROUTE, 0u, 0u, 0u);

	assert(peach_dp_poll(dp, ce, cb_on_eth, cb_on_eapol, cap) == 10u);
	assert(cap->eth_count == 0u);
	assert(cap->eapol_count == 5u);
	assert(dp->stats.wbm_eapol_rx == 5u);
	assert(dp->stats.wbm_err_drop == 5u);
	assert(dp->stats.rel_delivered == 5u);
	assert(dp->stats.rel_recycled == 10u);
	assert(dp->stats.rx_errors == 0u);
	assert(dp->stats.rx_not_done == 1u);

	hw_destroy(hw);
	free(cap);
	free(rx);
	free(ce);
	free(dp);
	free(hw);
	printf("PASS: test_wbm2sw3_preauth_eapol\n");
}

int
main(void)
{
	test_plan_and_program();
	test_tx_and_completions();
	test_rx_and_filtering();
	test_exceptions_and_rel3();
	test_reo_pool_and_ba();
	test_stop_and_rx_ready_guard();
	test_wbm2sw3_preauth_eapol();
	printf("ALL peach_dp_test TESTS PASSED\n");
	return 0;
}
