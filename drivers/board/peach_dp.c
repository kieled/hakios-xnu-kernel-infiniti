/*
 * Qualcomm WCN7861 (17cb:110e, Peach v2) Data Path (DP), SRNG TX/RX rings,
 * monotonic REO queue descriptor pool (ReoPool), and IEEE 802.11 Block Ack
 * (ADDBA/DELBA) implementation.
 *
 * Portable across XNU kernel (bsd/dev/board) and standalone host unit tests:
 * all register I/O, DMA allocations, and cache maintenance go through
 * struct peach_io. Every NC DMA allocation is <= 64 KiB; large rings (WBM2SW3,
 * WBM idle link) and bulk pools use scattered dma_alloc() with explicit
 * dma_clean()/dma_inval().
 */
#include "peach_dp.h"

#ifdef KERNEL
#include <libkern/libkern.h>
#include "peach.h"
#else
#include <string.h>
#endif

/* ---- low-level I/O, cache & SRNG helpers ---------------------------------------------------------- */

static inline uint32_t
dp_rd32(const struct peach_dp *dp, uint32_t off)
{
	return dp->io->chip_rd32(dp->io->ctx, off);
}

static inline void
dp_wr32(struct peach_dp *dp, uint32_t off, uint32_t val)
{
	dp->reg_writes++;
	dp->io->chip_wr32(dp->io->ctx, off, val);
}

static inline void
dp_dma_clean(const struct peach_dp *dp, const void *va, size_t len)
{
	if (dp && dp->io && dp->io->dma_clean && va && len > 0u)
		dp->io->dma_clean(dp->io->ctx, va, len);
}

static inline void
dp_dma_inval(const struct peach_dp *dp, void *va, size_t len)
{
	if (dp && dp->io && dp->io->dma_inval && va && len > 0u)
		dp->io->dma_inval(dp->io->ctx, va, len);
}

static inline uint32_t
dp_load_ptr(const volatile uint32_t *p)
{
	uint32_t v;

	if (!p)
		return 0u;
	v = *p;
	peach_dma_rmb();
	return v;
}

static inline uint32_t
dp_srng_slot_of(const struct peach_srng *r, uint32_t ptr_words)
{
	uint32_t size = r->entries * r->words;

	if (!size || !r->words)
		return 0u;
	return (ptr_words % size) / r->words;
}

static inline uint32_t
dp_srng_pending(const struct peach_srng *r)
{
	uint32_t head = dp_srng_slot_of(r, dp_load_ptr(r->theirs));

	return (head >= r->ours) ? (head - r->ours) : (r->entries - r->ours + head);
}

static inline void
dp_srng_publish_tail(struct peach_dp *dp, const struct peach_srng *r)
{
	peach_mb();
	dp_wr32(dp, r->r2 + 4u, r->ours * r->words);
}

static inline uint32_t
dp_desc_cookie(const uint8_t *e)
{
	return (peach_rd32(e + 4u) >> 12) & 0xfffffu;
}

static inline uint32_t
dp_desc_addr_lo(const uint8_t *e)
{
	return peach_rd32(e + 0u);
}

static inline uint32_t
dp_desc_addr_hi(const uint8_t *e)
{
	return peach_rd32(e + 4u) & 0xffu;
}

static void
dp_ring_init_meta(struct peach_srng *r, uint8_t *va, uint32_t iova,
    uint32_t entries, uint32_t words, uint32_t r0, uint32_t r2, uint32_t ring_id,
    uint8_t *ptrs_va, uint32_t ptrs_iova, uint32_t ptr_idx, bool is_cached)
{
	r->va = va;
	r->iova = iova;
	r->entries = entries;
	r->words = words;
	r->r0 = r0;
	r->r2 = r2;
	r->ring_id = ring_id;
	r->theirs = (volatile uint32_t *)(void *)(ptrs_va + ptr_idx * 4u);
	r->theirs_iova = ptrs_iova + ptr_idx * 4u;
	r->ours = 0u;
	r->is_cached = is_cached;
}

static void
dp_ring_program(struct peach_dp *dp, struct peach_srng *r, bool host_produces, bool idle_link)
{
	uint32_t size_words = r->entries * r->words;
	uint32_t misc;

	r->ours = 0u;
	if (r->theirs)
		*r->theirs = 0u;

	/* Pre-clear PEACH_RING_MISC (bit 6 RING_ENABLE = 0) before reprogramming ring registers. */
	dp_wr32(dp, r->r0 + PEACH_RING_MISC, 0u);

	dp_wr32(dp, r->r0 + PEACH_RING_BASE_LSB, r->iova);
	dp_wr32(dp, r->r0 + PEACH_RING_BASE_MSB,
	    (size_words & PEACH_RING_BASE_MSB_SIZE_MASK) << PEACH_RING_BASE_MSB_SIZE_SHIFT);
	dp_wr32(dp, r->r0 + PEACH_RING_ID,
	    (r->words & PEACH_RING_ID_ENTRY_SIZE_MASK) |
	    (host_produces ? 0u : ((r->ring_id & 0xffu) << PEACH_RING_ID_RING_ID_SHIFT)));

	if (host_produces) {
		dp_wr32(dp, r->r0 + PEACH_SRC_RING_CONSUMER_INT0, 0u);
		dp_wr32(dp, r->r0 + PEACH_SRC_RING_CONSUMER_INT1, 0u);
		if (!idle_link) {
			dp_wr32(dp, r->r0 + PEACH_SRC_RING_TP_ADDR_LO, r->theirs_iova);
			dp_wr32(dp, r->r0 + PEACH_SRC_RING_TP_ADDR_HI, 0u);
		}
	} else {
		dp_wr32(dp, r->r0 + PEACH_DST_RING_PRODUCER_INT, 0u);
		dp_wr32(dp, r->r0 + PEACH_DST_RING_HP_ADDR_LO, r->theirs_iova);
		dp_wr32(dp, r->r0 + PEACH_DST_RING_HP_ADDR_HI, 0u);
	}

	dp_wr32(dp, r->r2 + 0u, 0u);
	dp_wr32(dp, r->r2 + 4u, 0u);

	misc = PEACH_RING_MISC_ENABLE |
	    (host_produces ? PEACH_RING_MISC_LOOP_CNT_DIS : 0u) |
	    (idle_link ? PEACH_RING_MISC_NO_RING_ID : 0u);
	dp_wr32(dp, r->r0 + PEACH_RING_MISC, misc);
}

/* ---- DP plan & program ---------------------------------------------------------------------------- */

bool
peach_dp_plan(struct peach_dp *dp, const struct peach_io *io, struct peach_htt_rx *rx)
{
	uint8_t *ptrs_va;
	uint32_t ptrs_iova;
	uint8_t *rel3_va = NULL, *idle_va = NULL;
	uint32_t rel3_iova = 0u, idle_iova = 0u;
	uint32_t rel3_bytes, idle_bytes, link_bytes, tx_pool_bytes;
	uint32_t i;

	if (!dp || !io || !io->chip_rd32 || !io->chip_wr32 ||
	    !io->dma_alloc || !io->dma_alloc_nc)
		return false;

	memset(dp, 0, sizeof(*dp));
	dp->io = io;
	dp->rx = rx;

	/*
	 * Slab A (64 KiB NC):
	 *   TCL1     : 512  x 32B = 16384 B [0x0000..0x3fff]
	 *   WBM2SW0  : 1024 x 32B = 32768 B [0x4000..0xbfff]
	 *   REO2SW0  : 128  x 32B =  4096 B [0xc000..0xcfff]
	 *   8x u32   : HP/TP ptrs =    32 B [0xd000..0xd01f]
	 */
	if (!io->dma_alloc_nc(io->ctx, PEACH_DP_NC_SLAB_BYTES, 4096u,
	    &dp->slab_a_iova, (void **)&dp->slab_a_va) || !dp->slab_a_va)
		return false;
	memset(dp->slab_a_va, 0, PEACH_DP_NC_SLAB_BYTES);

	/*
	 * Slab B (64 KiB NC):
	 *   REO2SW1  : 2048 x 32B = 65536 B [0x0000..0xffff]
	 */
	if (!io->dma_alloc_nc(io->ctx, PEACH_DP_NC_SLAB_BYTES, 4096u,
	    &dp->slab_b_iova, (void **)&dp->slab_b_va) || !dp->slab_b_va)
		return false;
	memset(dp->slab_b_va, 0, PEACH_DP_NC_SLAB_BYTES);

	ptrs_va = dp->slab_a_va + 53248u;
	ptrs_iova = dp->slab_a_iova + 53248u;

	dp_ring_init_meta(&dp->tcl,
	    dp->slab_a_va + 0u, dp->slab_a_iova + 0u,
	    PEACH_DP_TCL_ENTRIES, PEACH_DP_TCL_ENTRY_WORDS,
	    PEACH_DP_TCL1_R0, PEACH_DP_TCL1_R2, 0u,
	    ptrs_va, ptrs_iova, 0u, false);

	dp_ring_init_meta(&dp->tx_comp,
	    dp->slab_a_va + 16384u, dp->slab_a_iova + 16384u,
	    PEACH_DP_TXCOMP_ENTRIES, PEACH_DP_WBM_ENTRY_WORDS,
	    PEACH_DP_WBM2SW0_R0, PEACH_DP_WBM2SW0_R2, PEACH_DP_RING_ID_WBM2SW0,
	    ptrs_va, ptrs_iova, 1u, false);

	dp_ring_init_meta(&dp->reo,
	    dp->slab_b_va, dp->slab_b_iova,
	    PEACH_DP_REO_ENTRIES, PEACH_DP_REO_ENTRY_WORDS,
	    PEACH_DP_REO2SW1_R0, PEACH_DP_REO2SW1_R2, PEACH_DP_RING_ID_REO2SW1,
	    ptrs_va, ptrs_iova, 2u, false);

	dp_ring_init_meta(&dp->reo_exc,
	    dp->slab_a_va + 49152u, dp->slab_a_iova + 49152u,
	    PEACH_DP_REO_EXC_ENTRIES, PEACH_DP_REO_ENTRY_WORDS,
	    PEACH_DP_REO2SW0_R0, PEACH_DP_REO2SW0_R2, PEACH_DP_RING_ID_REO2SW0,
	    ptrs_va, ptrs_iova, 3u, false);

	/* Scattered cached ring: WBM2SW3 release ring (16384 x 32B = 512 KiB) */
	rel3_bytes = PEACH_DP_REL_ENTRIES * PEACH_DP_WBM_ENTRY_WORDS * 4u;
	if (!io->dma_alloc(io->ctx, rel3_bytes, 4096u, &rel3_iova, (void **)&rel3_va) || !rel3_va)
		return false;
	memset(rel3_va, 0, rel3_bytes);
	dp_dma_clean(dp, rel3_va, rel3_bytes);
	dp_ring_init_meta(&dp->rel3,
	    rel3_va, rel3_iova,
	    PEACH_DP_REL_ENTRIES, PEACH_DP_WBM_ENTRY_WORDS,
	    PEACH_DP_WBM2SW0_R0 + 3u * PEACH_DP_WBM2SW_R0_STRIDE,
	    PEACH_DP_WBM2SW0_R2 + 3u * PEACH_DP_WBM2SW_R2_STRIDE,
	    PEACH_DP_RING_ID_WBM2SW0 + 3u,
	    ptrs_va, ptrs_iova, 4u, true);

	/* Scattered cached ring: WBM idle link ring (32768 x 8B = 256 KiB) */
	idle_bytes = PEACH_DP_IDLE_ENTRIES * PEACH_DP_IDLE_ENTRY_WORDS * 4u;
	if (!io->dma_alloc(io->ctx, idle_bytes, 4096u, &idle_iova, (void **)&idle_va) || !idle_va)
		return false;
	memset(idle_va, 0, idle_bytes);
	dp_ring_init_meta(&dp->idle,
	    idle_va, idle_iova,
	    PEACH_DP_IDLE_ENTRIES, PEACH_DP_IDLE_ENTRY_WORDS,
	    PEACH_DP_IDLE_LINK_R0, PEACH_DP_IDLE_LINK_R2, 0u,
	    ptrs_va, ptrs_iova, 5u, true);

	/* WBM idle link descriptors: 32767 x 128B (~4 MiB, 128B-aligned) */
	dp->link_descs = PEACH_DP_IDLE_ENTRIES - 1u;
	link_bytes = dp->link_descs * PEACH_DP_LINK_DESC_BYTES;
	if (!io->dma_alloc(io->ctx, link_bytes, PEACH_DP_LINK_DESC_BYTES,
	    &dp->link_iova, (void **)&dp->link_va) || !dp->link_va)
		return false;
	memset(dp->link_va, 0, link_bytes);
	dp_dma_clean(dp, dp->link_va, link_bytes);

	/* DP TX payload pool: 1023 x 2048B (~2 MiB, 1 scattered alloc) */
	tx_pool_bytes = PEACH_DP_TX_BUFS * PEACH_DP_TX_BUF_BYTES;
	if (!io->dma_alloc(io->ctx, tx_pool_bytes, 4096u,
	    &dp->tx_pool_iova, (void **)&dp->tx_pool_va) || !dp->tx_pool_va)
		return false;
	memset(dp->tx_pool_va, 0, tx_pool_bytes);
	dp_dma_clean(dp, dp->tx_pool_va, tx_pool_bytes);

	for (i = 0u; i < PEACH_DP_TX_BUFS; i++) {
		dp->tx_bufs[i].va = dp->tx_pool_va + (size_t)i * PEACH_DP_TX_BUF_BYTES;
		dp->tx_bufs[i].iova = dp->tx_pool_iova + i * PEACH_DP_TX_BUF_BYTES;
		dp->tx_bufs[i].len = 0u;
		dp->tx_bufs[i].next_free = (uint16_t)(i + 1u);
		dp->tx_bufs[i].busy = false;
		dp->tx_bufs[i].is_eapol = false;
	}
	dp->free_tx = 0u;
	dp->free_tx_tail = PEACH_DP_TX_BUFS - 1u;
	dp->in_flight_tx = 0u;
	dp->eapol_in_flight = 0u;

	/* Monotonic 2 MiB REO queue descriptor pool (128B-aligned, zeroed & cleaned) */
	if (!io->dma_alloc(io->ctx, PEACH_REO_POOL_BYTES, PEACH_REO_QUEUE_ALIGN,
	    &dp->reo_pool.iova, (void **)&dp->reo_pool.va) || !dp->reo_pool.va)
		return false;
	memset(dp->reo_pool.va, 0, PEACH_REO_POOL_BYTES);
	dp_dma_clean(dp, dp->reo_pool.va, PEACH_REO_POOL_BYTES);
	dp->reo_pool.cursor = 0u;
	dp->reo_pool.bytes = PEACH_REO_POOL_BYTES;
	dp->reo_pool.allocs = 0u;

	dp->planned = true;
	return true;
}

bool
peach_dp_program(struct peach_dp *dp)
{
	uint32_t i, gen, misc;
	uint32_t idle_bytes;

	if (!dp || !dp->planned || !dp->io)
		return false;

	/* Program the 5 data/completion/exception/release SRNGs */
	dp_ring_program(dp, &dp->tcl, true, false);
	dp_ring_program(dp, &dp->tx_comp, false, false);
	dp_ring_program(dp, &dp->reo, false, false);
	dp_ring_program(dp, &dp->reo_exc, false, false);
	dp_ring_program(dp, &dp->rel3, false, false);

	/* Program WBM idle link ring and populate all 32767 link descriptors */
	dp_ring_program(dp, &dp->idle, true, true);
	for (i = 0u; i < dp->link_descs; i++) {
		uint8_t *e = dp->idle.va + (size_t)i * dp->idle.words * 4u;
		uint32_t desc_iova = dp->link_iova + i * PEACH_DP_LINK_DESC_BYTES;

		peach_wr32(e + 0u, desc_iova);
		peach_wr32(e + 4u,
		    (PEACH_DP_RBM_IDLE_DESC << 8) | ((i & 0xfffffu) << 12));
	}
	idle_bytes = dp->idle.entries * dp->idle.words * 4u;
	if (dp->idle.is_cached)
		dp_dma_clean(dp, dp->idle.va, idle_bytes);
	dp->idle.ours = dp->link_descs;
	peach_dma_wmb();
	dp_wr32(dp, dp->idle.r2, dp->idle.ours * dp->idle.words);

	/* REO setup: aging list+flush, frags+BAR -> REO2SW0, aging thresholds, hash -> REO2SW1 */
	gen = dp_rd32(dp, PEACH_DP_REO_GEN_ENABLE);
	dp_wr32(dp, PEACH_DP_REO_GEN_ENABLE,
	    gen | PEACH_DP_REO_GEN_AGING_LIST | PEACH_DP_REO_GEN_AGING_FLUSH);

	misc = dp_rd32(dp, PEACH_DP_REO_MISC_CTRL);
	misc &= ~(PEACH_DP_REO_MISC_FRAG_MASK | PEACH_DP_REO_MISC_BAR_MASK);
	misc |= (PEACH_DP_RING_ID_REO2SW0 << 17) | (PEACH_DP_RING_ID_REO2SW0 << 21);
	dp_wr32(dp, PEACH_DP_REO_MISC_CTRL, misc);

	dp_wr32(dp, PEACH_DP_REO_AGING_IX0 + 0u, PEACH_DP_REO_AGING_BE_US);
	dp_wr32(dp, PEACH_DP_REO_AGING_IX0 + 4u, PEACH_DP_REO_AGING_BE_US);
	dp_wr32(dp, PEACH_DP_REO_AGING_IX0 + 8u, PEACH_DP_REO_AGING_BE_US);
	dp_wr32(dp, PEACH_DP_REO_AGING_IX0 + 12u, PEACH_DP_REO_AGING_VO_US);

	dp_wr32(dp, PEACH_DP_REO_DEST_IX2, PEACH_DP_REO_HASH_ALL_SW1);
	dp_wr32(dp, PEACH_DP_REO_DEST_IX3, PEACH_DP_REO_HASH_ALL_SW1);

	/* Read back cookie conversion enables for diagnostics */
	dp->reo_cookie_cfg = dp_rd32(dp, PEACH_DP_REO_SW_COOKIE_CFG1);
	dp->wbm_cookie_convert = dp_rd32(dp, PEACH_DP_WBM_COOKIE_CONVERT);

	dp->programmed = true;
	return true;
}

void
peach_dp_stop(struct peach_dp *dp)
{
	if (!dp)
		return;
	if (dp->programmed && dp->io && dp->io->chip_wr32) {
		dp_wr32(dp, dp->tcl.r0 + PEACH_RING_MISC, 0u);
		dp_wr32(dp, dp->tx_comp.r0 + PEACH_RING_MISC, 0u);
		dp_wr32(dp, dp->reo.r0 + PEACH_RING_MISC, 0u);
		dp_wr32(dp, dp->reo_exc.r0 + PEACH_RING_MISC, 0u);
		dp_wr32(dp, dp->rel3.r0 + PEACH_RING_MISC, 0u);
		dp_wr32(dp, dp->idle.r0 + PEACH_RING_MISC, 0u);
	}
	dp->programmed = false;
	dp->tx_ready = false;
}

void
peach_dp_set_peer(struct peach_dp *dp, uint32_t vdev_id, uint32_t search_index, uint32_t cache_set)
{
	if (!dp || !dp->io)
		return;

	dp->vdev_id = vdev_id;
	dp->pdev_id = 0u;
	dp->bank = 0u;
	dp->tcl_metadata = PEACH_DP_TCL_META_VDEV_TYPE |
	    ((dp->vdev_id & 0x3fu) << PEACH_DP_TCL_META_VDEV_SHIFT) |
	    (((dp->pdev_id + 1u) & 0x3u) << PEACH_DP_TCL_META_PDEV_SHIFT);
	dp->search_index = search_index & 0xfffffu;
	dp->cache_set = cache_set & 0xfu;
	dp->tx_data_logged = 0u;
	dp->tx_comp_logged = 0u;
	dp->rx_data_logged = 0u;

	dp_wr32(dp, PEACH_DP_TCL_BANK_CONFIG + 4u * dp->bank, PEACH_DP_BANK_STATION);
	dp->tx_ready = dp->programmed;
}

void
peach_dp_clear_peer(struct peach_dp *dp)
{
	if (!dp)
		return;

	dp->tx_ready = false;
	dp->search_index = 0u;
	dp->cache_set = 0u;
}

/* ---- TX submission & WBM2SW0 completion reaping --------------------------------------------------- */

static uint32_t
dp_reap_tx_comp(struct peach_dp *dp)
{
	struct peach_srng *r = &dp->tx_comp;
	uint32_t head = dp_srng_slot_of(r, dp_load_ptr(r->theirs));
	uint32_t seen = 0u;
	bool moved = false;

	while (r->ours != head) {
		const uint8_t *e = r->va + (size_t)r->ours * r->words * 4u;
		uint32_t cookie = dp_desc_cookie(e);
		uint32_t addr_lo = dp_desc_addr_lo(e);
		uint32_t addr_hi = dp_desc_addr_hi(e);
		uint32_t info0 = peach_rd32(e + 8u);
		uint32_t source = info0 & PEACH_DP_REL_SRC_MASK;
		uint32_t reason = (info0 >> PEACH_DP_TQM_REASON_SHIFT) & PEACH_DP_TQM_REASON_MASK;

		if (dp->tx_comp_logged < 6u) {
			dp->tx_comp_logged++;
#ifdef KERNEL
			hakios_pcie_say("peach: dp_comp[%u] c=%u src=%u rsn=%u w2=0x%x w3=0x%x w4=0x%x w5=0x%x w6=0x%x w7=0x%x\n",
			    dp->tx_comp_logged, cookie, source, reason,
			    info0, peach_rd32(e + 12u), peach_rd32(e + 16u),
			    peach_rd32(e + 20u), peach_rd32(e + 24u), peach_rd32(e + 28u));
#endif
		}

		dp->stats.tx_completions++;
		dp->stats.last_tx_source = source;
		dp->stats.last_tx_reason = reason;
		if (source == PEACH_DP_REL_SRC_TQM) {
			if (reason == 0u)
				dp->stats.tx_acked++;
			else
				dp->stats.tx_not_acked++;
		} else if (source == PEACH_DP_REL_SRC_FW) {
			dp->stats.tx_fw_released++;
			if (reason == 0u)
				dp->stats.tx_acked++;
			else
				dp->stats.tx_not_acked++;
		} else {
			dp->stats.tx_other_release++;
		}

		if (cookie < PEACH_DP_TX_BUFS &&
		    dp->tx_bufs[cookie].busy &&
		    addr_hi == 0u &&
		    addr_lo == dp->tx_bufs[cookie].iova) {
			struct peach_dp_tx_buf *b = &dp->tx_bufs[cookie];

			b->busy = false;
			if (b->is_eapol) {
				b->is_eapol = false;
				if (dp->eapol_in_flight > 0u)
					dp->eapol_in_flight--;
			}
			if (dp->in_flight_tx > 0u)
				dp->in_flight_tx--;
			b->next_free = PEACH_DP_TX_BUFS;
			if (dp->free_tx >= PEACH_DP_TX_BUFS) {
				dp->free_tx = cookie;
				dp->free_tx_tail = cookie;
			} else {
				dp->tx_bufs[dp->free_tx_tail].next_free = (uint16_t)cookie;
				dp->free_tx_tail = cookie;
			}
		} else {
			dp->stats.tx_bad_cookie++;
		}

		r->ours = (r->ours + 1u) % r->entries;
		moved = true;
		seen++;
	}

	if (moved)
		dp_srng_publish_tail(dp, r);
	return seen;
}

bool
peach_dp_tx(struct peach_dp *dp, const uint8_t *frame, uint32_t len, bool is_eapol)
{
	struct peach_srng *r;
	struct peach_dp_tx_buf *b;
	uint32_t cookie, theirs;
	uint8_t *e;

	if (!dp || !dp->tx_ready || !dp->programmed || !dp->io) {
		if (dp)
			dp->stats.tx_not_ready++;
		return false;
	}
	if (!frame || len < 14u || len > PEACH_DP_TX_BUF_BYTES) {
		dp->stats.tx_too_long++;
		return false;
	}

	if (dp->free_tx >= PEACH_DP_TX_BUFS)
		(void)dp_reap_tx_comp(dp);
	if (dp->free_tx >= PEACH_DP_TX_BUFS) {
		dp->stats.tx_no_buffer++;
		return false;
	}

	r = &dp->tcl;
	theirs = dp_srng_slot_of(r, dp_load_ptr(r->theirs));
	if (((r->ours + 1u) % r->entries) == theirs) {
		dp->stats.tx_ring_full++;
		return false;
	}

	cookie = dp->free_tx;
	b = &dp->tx_bufs[cookie];
	dp->free_tx = b->next_free;
	b->next_free = PEACH_DP_TX_BUFS;
	if (dp->free_tx >= PEACH_DP_TX_BUFS)
		dp->free_tx_tail = PEACH_DP_TX_BUFS;

	memcpy(b->va, frame, len);
	b->len = len;
	b->busy = true;
	b->is_eapol = is_eapol;
	dp->in_flight_tx++;
	if (is_eapol)
		dp->eapol_in_flight++;

	/* Clean TX payload buffer before ringing TCL1 HP doorbell */
	dp_dma_clean(dp, b->va, len);

	{
		uint32_t slot = r->ours;
		uint32_t w0 = b->iova;
		uint32_t w1 = (PEACH_DP_RBM_SW0 << 8) | ((cookie & 0xfffffu) << 12);
		uint32_t w2 = ((dp->bank & 0x3fu) << PEACH_DP_TCL_BANK_SHIFT) |
		    PEACH_DP_TCL_TX_NOTIFY_FRAME_3;
		uint32_t w3 = (dp->tcl_metadata & 0xffffu) << PEACH_DP_TCL_CMD_NUM_SHIFT;
		uint32_t w4 = len & 0xffffu; /* TO_FW = 0 for data and EAPOL */
		uint32_t w5 = (is_eapol
		    ? (PEACH_DP_TCL_TID_OVERWRITE | ((dp->tid & 0xfu) << PEACH_DP_TCL_TID_SHIFT))
		    : 0u) |
		    PEACH_DP_TCL_FLOW_OVERRIDE_3 |
		    ((dp->pdev_id & 0x3u) << PEACH_DP_TCL_PMAC_SHIFT) |
		    ((dp->vdev_id & 0xffu) << PEACH_DP_TCL_VDEV_SHIFT);
		uint32_t w6 = (dp->search_index & 0xfffffu) |
		    ((dp->cache_set & 0xfu) << PEACH_DP_TCL_CACHE_SET_SHIFT);

		e = r->va + (size_t)slot * r->words * 4u;
		peach_wr32(e + 0u, w0);
		peach_wr32(e + 4u, w1);
		peach_wr32(e + 8u, w2);
		peach_wr32(e + 12u, w3);
		peach_wr32(e + 16u, w4);
		peach_wr32(e + 20u, w5);
		peach_wr32(e + 24u, w6);
		peach_wr32(e + 28u, 0u);

		if (dp->tx_data_logged < 6u) {
			dp->tx_data_logged++;
#ifdef KERNEL
			hakios_pcie_say("peach: dp_tx[%u] eapol=%u len=%u c=%u slot=%u w0=0x%x w1=0x%x w2=0x%x w3=0x%x w4=0x%x w5=0x%x w6=0x%x\n",
			    dp->tx_data_logged, is_eapol ? 1u : 0u, len, cookie, slot,
			    w0, w1, w2, w3, w4, w5, w6);
#endif
		}
	}

	r->ours = (r->ours + 1u) % r->entries;
	peach_dma_wmb();
	dp_wr32(dp, r->r2, r->ours * r->words);

	dp->stats.tx_frames++;
	dp->stats.tx_bytes += len;
	if (is_eapol || (frame[12] == 0x88u && frame[13] == 0x8eu))
		dp->stats.tx_eapol++;
	return true;
}

uint32_t
peach_dp_tx_eapol_pending(const struct peach_dp *dp)
{
	if (!dp)
		return 0u;
	return dp->eapol_in_flight;
}

/* ---- RX delivery, 802.3 LLC/SNAP decap conversion, exception & release drain ---------------------- */

static bool
dp_recycle_rx_buf(struct peach_dp *dp, struct peach_ce_htc *ce, uint32_t cookie, uint8_t *va)
{
	if (!dp || !dp->rx || !dp->rx->ready)
		return false;
	if (!ce && va)
		dp_dma_inval(dp, va, dp->rx->buf_bytes);
	return peach_htt_refill_post(ce, dp->rx, cookie);
}

static uint8_t *
dp_validate_rx_cookie(const struct peach_dp *dp, const uint8_t *info, uint32_t *cookie_out)
{
	uint32_t cookie, addr_lo, addr_hi, exp_iova = 0u;
	uint8_t *va;

	if (!dp || !dp->rx || !dp->rx->ready)
		return NULL;
	cookie = dp_desc_cookie(info);
	addr_lo = dp_desc_addr_lo(info);
	addr_hi = dp_desc_addr_hi(info);
	if (addr_hi != 0u || cookie + 1u >= dp->rx->buf_count)
		return NULL;
	va = peach_htt_rx_buf_va(dp->rx, cookie, &exp_iova);
	if (!va || addr_lo != exp_iova)
		return NULL;
	if (cookie_out)
		*cookie_out = cookie;
	return va;
}

static bool
dp_deliver_rx_buf(struct peach_dp *dp, const uint8_t *va,
    bool first, bool last, bool cont, bool eapol_only,
    peach_dp_rx_cb on_eth, peach_dp_rx_cb on_eapol, void *cb_ctx)
{
	uint32_t info14 = peach_rd32(va + PEACH_RX_DESC_INFO14);
	uint32_t info13 = peach_rd32(va + PEACH_RX_DESC_INFO13);
	uint16_t info5 = peach_rd16(va + PEACH_RX_DESC_INFO5);
	uint32_t info10 = peach_rd32(va + PEACH_RX_DESC_INFO10);
	uint32_t info11 = peach_rd32(va + PEACH_RX_DESC_INFO11);
	uint32_t pad = (info5 >> PEACH_RX_DESC_L3_PAD_SHIFT) & PEACH_RX_DESC_L3_PAD_MASK;
	uint32_t msdu_len = info10 & PEACH_RX_DESC_MSDU_LEN_MASK;
	uint32_t decap = (info11 >> PEACH_RX_DESC_DECAP_SHIFT) & PEACH_RX_DESC_DECAP_MASK;
	const uint8_t *raw;
	const uint8_t *frame;
	uint32_t frame_len;
	uint16_t ethertype;

	dp->stats.last_decap = decap;

	if (!(info14 & PEACH_RX_DESC_MSDU_DONE)) {
		dp->stats.rx_not_done++;
		return false;
	}
	if (!eapol_only && (info13 & PEACH_RX_DESC_ERRORS)) {
		dp->stats.rx_errors++;
		dp->stats.last_errors = info13 & PEACH_RX_DESC_ERRORS;
		return false;
	}
	if (info13 & PEACH_RX_DESC_NULL_DATA) {
		dp->stats.rx_null_data++;
		return false;
	}
	if (!first || !last || cont) {
		dp->stats.rx_multi++;
		return false;
	}
	if (decap != PEACH_RX_DECAP_ETHERNET && decap != PEACH_RX_DECAP_8023) {
		dp->stats.rx_not_ethernet++;
		return false;
	}
	if (msdu_len < 14u || msdu_len > PEACH_DP_FRAME_MAX ||
	    PEACH_RX_DESC_BYTES + pad + msdu_len > dp->rx->buf_bytes) {
		dp->stats.rx_too_long++;
		return false;
	}

	raw = va + PEACH_RX_DESC_BYTES + pad;
	if (decap == PEACH_RX_DECAP_8023) {
		/*
		 * Convert 802.3 RFC1042 LLC/SNAP (DA[6] SA[6] Len[2] AA:AA:03:00:00:00
		 * EtherType[2] Payload...) cleanly into a 14-byte Ethernet II frame
		 * inside dp->rx_snap_buf (keeping DMA RX buffer read-only & stack tiny).
		 */
		if (msdu_len < 22u ||
		    raw[14] != 0xaau || raw[15] != 0xaau || raw[16] != 0x03u ||
		    raw[17] != 0x00u || raw[18] != 0x00u || raw[19] != 0x00u) {
			dp->stats.rx_not_ethernet++;
			return false;
		}
		frame_len = msdu_len - 8u;
		memcpy(dp->rx_snap_buf, raw, 12u);
		memcpy(dp->rx_snap_buf + 12u, raw + 20u, frame_len - 12u);
		frame = dp->rx_snap_buf;
		dp->stats.rx_snap_converted++;
	} else {
		frame = raw;
		frame_len = msdu_len;
	}

	ethertype = (uint16_t)(((uint16_t)frame[12] << 8) | frame[13]);
	if (eapol_only && ethertype != PEACH_ETHERTYPE_EAPOL)
		return false;

	dp->stats.rx_frames++;
	dp->stats.rx_bytes += frame_len;
	if (ethertype == PEACH_ETHERTYPE_EAPOL) {
		dp->stats.rx_eapol++;
		dp->stats.last_eapol_len = frame_len;
		if (eapol_only)
			dp->stats.wbm_eapol_rx++;
		if (on_eapol)
			on_eapol(cb_ctx, frame, frame_len);
	} else {
		if (dp->rx_data_logged < 4u) {
			dp->rx_data_logged++;
#ifdef KERNEL
			hakios_pcie_say("peach: dp_rx[%u] len=%u et=0x%04x\n",
			    dp->rx_data_logged, frame_len, (unsigned)ethertype);
#endif
		}
		if (on_eth)
			on_eth(cb_ctx, frame, frame_len);
	}
	return true;
}

uint32_t
peach_dp_poll(struct peach_dp *dp, struct peach_ce_htc *ce,
    peach_dp_rx_cb on_eth, peach_dp_rx_cb on_eapol, void *cb_ctx)
{
	uint32_t seen = 0u;

	if (!dp || !dp->programmed || !dp->io)
		return 0u;

	/* 1. Drain WBM2SW0 TX completions */
	seen += dp_reap_tx_comp(dp);

	/* 2. Drain REO2SW1 RX (up to PEACH_DP_RX_BUDGET) */
	{
		struct peach_srng *r = &dp->reo;
		uint32_t avail = dp_srng_pending(r);
		uint32_t budget = (avail < PEACH_DP_RX_BUDGET) ? avail : PEACH_DP_RX_BUDGET;
		uint32_t i;
		bool moved = false;

		for (i = 0u; i < budget; i++) {
			const uint8_t *e = r->va + (size_t)r->ours * r->words * 4u;
			uint32_t info0 = peach_rd32(e + 28u);
			uint32_t msdu = peach_rd32(e + 16u);
			uint32_t cookie = 0u;
			uint8_t *va;

			r->ours = (r->ours + 1u) % r->entries;
			moved = true;
			seen++;
			dp->stats.rx_entries++;

			if (info0 & PEACH_DP_REO_BUF_TYPE_LINK_DESC) {
				dp->stats.rx_link_desc++;
				continue;
			}

			va = dp_validate_rx_cookie(dp, e, &cookie);
			if (!va) {
				dp->stats.rx_bad_cookie++;
				continue;
			}

			dp_dma_inval(dp, va, dp->rx->buf_bytes);
			(void)dp_deliver_rx_buf(dp, va,
			    (msdu & PEACH_DP_MSDU_FIRST) != 0u,
			    (msdu & PEACH_DP_MSDU_LAST) != 0u,
			    (msdu & PEACH_DP_MSDU_CONTINUATION) != 0u,
			    false, on_eth, on_eapol, cb_ctx);

			if (dp_recycle_rx_buf(dp, ce, cookie, va))
				dp->stats.rx_recycled++;
			else
				dp->stats.rx_recycle_full++;
		}
		if (moved)
			dp_srng_publish_tail(dp, r);
	}

	/* 3. Drain REO2SW0 exception ring (walk MSDU link descriptors and recycle buffers) */
	{
		struct peach_srng *r = &dp->reo_exc;
		uint32_t avail = dp_srng_pending(r);
		uint32_t budget = (avail < PEACH_DP_RX_BUDGET) ? avail : PEACH_DP_RX_BUDGET;
		uint32_t i;
		bool moved = false;

		for (i = 0u; i < budget; i++) {
			const uint8_t *e = r->va + (size_t)r->ours * r->words * 4u;
			uint32_t info0 = peach_rd32(e + 28u);

			dp->stats.last_push_reason = (info0 >> PEACH_DP_REO_PUSH_SHIFT) & 0x3u;
			dp->stats.last_error_code = (info0 >> PEACH_DP_REO_ERR_SHIFT) & 0x1fu;

			r->ours = (r->ours + 1u) % r->entries;
			moved = true;
			seen++;
			dp->stats.exc_entries++;

			if (!(info0 & PEACH_DP_REO_BUF_TYPE_LINK_DESC)) {
				uint32_t cookie = 0u;
				uint8_t *va = dp_validate_rx_cookie(dp, e, &cookie);

				if (va && dp_recycle_rx_buf(dp, ce, cookie, va))
					dp->stats.exc_buf_recycled++;
				else if (dp_desc_addr_lo(e) != 0u || dp_desc_addr_hi(e) != 0u)
					dp->stats.exc_buf_other++;
				continue;
			}

			/* Validate link descriptor address lies inside our link_iova bank */
			{
				uint32_t idx = dp_desc_cookie(e);
				uint32_t addr_lo = dp_desc_addr_lo(e);
				uint32_t addr_hi = dp_desc_addr_hi(e);
				uint8_t *link;
				uint32_t m;

				if (!dp->link_va || idx >= dp->link_descs ||
				    addr_hi != 0u ||
				    addr_lo != dp->link_iova + idx * PEACH_DP_LINK_DESC_BYTES) {
					dp->stats.exc_link_foreign++;
					continue;
				}
				dp->stats.exc_links++;
				link = dp->link_va + (size_t)idx * PEACH_DP_LINK_DESC_BYTES;
				dp_dma_inval(dp, link, PEACH_DP_LINK_DESC_BYTES);

				for (m = 0u; m < PEACH_DP_MSDUS_PER_LINK; m++) {
					const uint8_t *info = link + PEACH_DP_LINK_MSDU_AT +
					    m * PEACH_DP_LINK_MSDU_BYTES;
					uint32_t msdu_cookie = 0u;
					uint8_t *msdu_va;

					if (dp_desc_addr_lo(info) == 0u && dp_desc_addr_hi(info) == 0u)
						break;
					msdu_va = dp_validate_rx_cookie(dp, info, &msdu_cookie);
					if (msdu_va && dp_recycle_rx_buf(dp, ce, msdu_cookie, msdu_va))
						dp->stats.exc_buf_recycled++;
					else
						dp->stats.exc_buf_other++;
				}
			}
		}
		if (moved)
			dp_srng_publish_tail(dp, r);
	}

	/* 4. Drain WBM2SW3 release ring (scattered cached ring -> dma_inval each 32B slot!) */
	{
		struct peach_srng *r = &dp->rel3;
		uint32_t avail = dp_srng_pending(r);
		uint32_t budget = (avail < PEACH_DP_RX_BUDGET) ? avail : PEACH_DP_RX_BUDGET;
		uint32_t i;
		bool moved = false;

		for (i = 0u; i < budget; i++) {
			uint8_t *e = r->va + (size_t)r->ours * r->words * 4u;
			uint32_t info0, source, rxdma_push, rxdma_err, reo_push, reo_err;
			uint32_t cookie = 0u;
			uint8_t *va;
			bool deliver_all, deliver_eapol;

			if (r->is_cached)
				dp_dma_inval(dp, e, r->words * 4u);

			info0 = peach_rd32(e + 8u);
			source = info0 & PEACH_DP_REL_SRC_MASK;
			rxdma_push = (info0 >> PEACH_DP_REL_RXDMA_PUSH_SHIFT) & 0x3u;
			rxdma_err = (info0 >> PEACH_DP_REL_RXDMA_ERR_SHIFT) & 0x1fu;
			reo_push = (info0 >> PEACH_DP_REL_REO_PUSH_SHIFT) & 0x3u;
			reo_err = (info0 >> PEACH_DP_REL_REO_ERR_SHIFT) & 0x1fu;

			r->ours = (r->ours + 1u) % r->entries;
			moved = true;
			seen++;
			dp->stats.rel_entries++;
			dp->stats.rel_by_source[source]++;

			va = dp_validate_rx_cookie(dp, e, &cookie);
			if (!va) {
				dp->stats.rel_other++;
				continue;
			}

			/*
			 * 1. Group-addressed frames (ARP/broadcast) released by REO with
			 *    queue-addr-zero carry valid decrypted payloads.
			 * 2. ColorOS pre-auth EAPOL frames arrive on WBM2SW3 via:
			 *    - RXDMA + ROUTE (push=1)
			 *    - REO   + ROUTE (push=1)
			 *    - RXDMA + ERR   (push=0, err=5 unencrypted / 8 decrypt / 17 unauth)
			 *    Bypass RX_DESC_ERRORS and deliver strictly EtherType 0x888e.
			 */
			deliver_all = (source == PEACH_DP_REL_SRC_REO &&
			    reo_push == PEACH_DP_REL_PUSH_ERR &&
			    reo_err == PEACH_DP_REO_ERR_QUEUE_ADDR_ZERO);
			deliver_eapol = !deliver_all && (
			    (source == PEACH_DP_REL_SRC_RXDMA && rxdma_push == PEACH_DP_REL_PUSH_ROUTE) ||
			    (source == PEACH_DP_REL_SRC_REO && reo_push == PEACH_DP_REL_PUSH_ROUTE) ||
			    (source == PEACH_DP_REL_SRC_RXDMA && rxdma_push == PEACH_DP_REL_PUSH_ERR &&
			     (rxdma_err == PEACH_DP_RXDMA_ERR_UNENCRYPTED ||
			      rxdma_err == PEACH_DP_RXDMA_ERR_DECRYPT ||
			      rxdma_err == PEACH_DP_RXDMA_ERR_UNAUTH_WDS)));

			if (deliver_all || deliver_eapol) {
				uint16_t info5;

				dp_dma_inval(dp, va, dp->rx->buf_bytes);
				info5 = peach_rd16(va + PEACH_RX_DESC_INFO5);
				if (dp_deliver_rx_buf(dp, va,
				    (info5 & PEACH_RX_DESC_FIRST_MSDU) != 0u,
				    (info5 & PEACH_RX_DESC_LAST_MSDU) != 0u,
				    false, deliver_eapol, on_eth, on_eapol, cb_ctx))
					dp->stats.rel_delivered++;
				else if (deliver_eapol)
					dp->stats.wbm_err_drop++;
			} else {
				dp->stats.wbm_err_drop++;
			}

			if (dp_recycle_rx_buf(dp, ce, cookie, va))
				dp->stats.rel_recycled++;
			else
				dp->stats.rx_recycle_full++;
		}
		if (moved)
			dp_srng_publish_tail(dp, r);
	}

	return seen;
}

/* ---- Monotonic ReoPool & REO queue descriptor initialization -------------------------------------- */

bool
peach_reo_pool_alloc(struct peach_dp *dp, uint32_t bytes, void **va_out, uint32_t *iova_out)
{
	uint32_t want;
	uint8_t *slot_va;

	if (!dp || !dp->reo_pool.va || bytes == 0u)
		return false;

	/* Round up to 128B REO queue descriptor hardware alignment (overflow-safe) */
	if (bytes > dp->reo_pool.bytes)
		return false;
	want = (bytes + (PEACH_REO_QUEUE_ALIGN - 1u)) & ~(PEACH_REO_QUEUE_ALIGN - 1u);
	if (want == 0u || want > dp->reo_pool.bytes)
		return false;

	/* Monotonic: NEVER wrap around or reuse a slot while chip is up */
	if (dp->reo_pool.cursor > dp->reo_pool.bytes - want)
		return false;

	slot_va = dp->reo_pool.va + dp->reo_pool.cursor;
	memset(slot_va, 0, want);
	if (va_out)
		*va_out = slot_va;
	if (iova_out)
		*iova_out = dp->reo_pool.iova + dp->reo_pool.cursor;

	dp->reo_pool.cursor += want;
	dp->reo_pool.allocs++;
	return true;
}

static inline uint32_t
dp_reo_tid_ac(uint32_t tid)
{
	if (tid == 0u || tid == 3u)
		return 0u; /* BE */
	if (tid == 1u || tid == 2u)
		return 1u; /* BK */
	if (tid == 4u || tid == 5u)
		return 2u; /* VI */
	return 3u;         /* VO */
}

static inline uint32_t
dp_reo_desc_hdr(uint32_t type, uint32_t magic)
{
	return PEACH_REO_DESC_OWNER_REO |
	    ((type & 0xfu) << 4) |
	    ((magic & 0xffffffu) << 8);
}

void
peach_reo_queue_init(struct peach_dp *dp, void *va, uint32_t tid, uint32_t ba_win, uint32_t ssn)
{
	uint8_t *at = (uint8_t *)va;
	bool non_qos = (tid == PEACH_STA_NONQOS_TID);
	uint32_t bytes = non_qos ? PEACH_REO_NONQOS_BYTES : PEACH_REO_QOS_BYTES;
	uint32_t win, info0, ssn_word;

	if (!at)
		return;

	memset(at, 0, bytes);

	win = ba_win ? ba_win : 1u;
	if (!non_qos && win < 2u)
		win = 2u;
	if (win > PEACH_REO_QUEUE_BA_WIN_MASK + 1u)
		win = PEACH_REO_QUEUE_BA_WIN_MASK + 1u;

	peach_wr32(at + 0u, dp_reo_desc_hdr(PEACH_REO_DESC_TYPE_QUEUE, PEACH_REO_QUEUE_MAGIC0));
	peach_wr32(at + 4u, tid & 0xffffu);

	info0 = PEACH_REO_QUEUE_VLD |
	    (1u << PEACH_REO_QUEUE_LINK_CNT_SHIFT) |
	    (dp_reo_tid_ac(tid) << PEACH_REO_QUEUE_AC_SHIFT) |
	    (((win - 1u) & PEACH_REO_QUEUE_BA_WIN_MASK) << PEACH_REO_QUEUE_BA_WIN_SHIFT) |
	    PEACH_REO_QUEUE_IGNORE_AMPDU;
	if (win == 1u)
		info0 |= PEACH_REO_QUEUE_RETRY;
	peach_wr32(at + 8u, info0);

	ssn_word = (ssn <= PEACH_REO_QUEUE_SSN_MASK)
	    ? ((ssn & PEACH_REO_QUEUE_SSN_MASK) << PEACH_REO_QUEUE_SSN_SHIFT)
	    : 0u;
	peach_wr32(at + 12u, ssn_word);

	if (!non_qos) {
		static const uint32_t ext_magic[PEACH_REO_QUEUE_EXT_COUNT] = {
			PEACH_REO_QUEUE_MAGIC1,
			PEACH_REO_QUEUE_MAGIC2,
			PEACH_REO_QUEUE_MAGIC3,
		};
		uint32_t e;

		for (e = 0u; e < PEACH_REO_QUEUE_EXT_COUNT; e++) {
			uint32_t off = (PEACH_REO_QUEUE_WORDS + e * PEACH_REO_QUEUE_EXT_WORDS) * 4u;

			peach_wr32(at + off, dp_reo_desc_hdr(PEACH_REO_DESC_TYPE_QUEUE_EXT, ext_magic[e]));
		}
	}

	if (dp)
		dp_dma_clean(dp, at, bytes);
}

/* ---- IEEE 802.11 Block Ack (ADDBA / DELBA) helpers ------------------------------------------------ */

bool
peach_ba_parse_action(const uint8_t *frame, uint32_t len, struct peach_ba_req *out)
{
	const uint8_t *body;
	uint32_t body_len;

	if (!out)
		return false;
	memset(out, 0, sizeof(*out));

	if (!frame || len < PEACH_DOT11_HDR_BYTES + 2u)
		return false;
	if ((frame[0] & (PEACH_DOT11_FC_TYPE_MASK | PEACH_DOT11_FC_SUBTYPE_MASK)) != PEACH_DOT11_SUBTYPE_ACTION)
		return false;
	if ((frame[1] & 0x40u) != 0u) /* ignore protected action frames */
		return false;

	body = frame + PEACH_DOT11_HDR_BYTES;
	body_len = len - PEACH_DOT11_HDR_BYTES;
	if (body[0] != PEACH_BA_CATEGORY)
		return false;

	if (body[1] == PEACH_BA_ACTION_ADDBA_REQ) {
		uint16_t params;

		if (body_len < PEACH_BA_ADDBA_REQ_BODY)
			return false;
		params = peach_rd16(body + 3u);
		out->valid = true;
		out->action = PEACH_BA_ACTION_ADDBA_REQ;
		out->dialog_token = body[2];
		out->policy_immediate = (params & 0x0002u) != 0u;
		out->tid = (uint16_t)((params >> 2) & 0xfu);
		out->win_size = (uint16_t)((params >> 6) & 0x3ffu);
		out->timeout = peach_rd16(body + 5u);
		out->ssn = (uint16_t)(peach_rd16(body + 7u) >> 4);
		return true;
	}

	if (body[1] == PEACH_BA_ACTION_DELBA) {
		uint16_t params;

		if (body_len < PEACH_BA_DELBA_BODY)
			return false;
		params = peach_rd16(body + 2u);
		out->valid = true;
		out->action = PEACH_BA_ACTION_DELBA;
		out->tid = (uint16_t)((params >> 12) & 0xfu);
		return true;
	}

	return false;
}

uint32_t
peach_ba_build_addba_resp(uint8_t *out, uint32_t cap,
    const uint8_t dst[6], const uint8_t src[6], const uint8_t bssid[6],
    uint16_t seq, const struct peach_ba_req *req, uint16_t status, uint16_t granted_win)
{
	uint8_t *body;
	uint16_t params;
	uint16_t win;

	if (!out || cap < PEACH_BA_ADDBA_RESP_BYTES || !dst || !src || !bssid || !req)
		return 0u;

	memset(out, 0, PEACH_BA_ADDBA_RESP_BYTES);
	out[0] = PEACH_DOT11_SUBTYPE_ACTION;
	out[1] = 0u;
	memcpy(out + 4u, dst, 6u);
	memcpy(out + 10u, src, 6u);
	memcpy(out + 16u, bssid, 6u);
	peach_wr16(out + 22u, (uint16_t)((seq & 0x0fffu) << 4));

	body = out + PEACH_DOT11_HDR_BYTES;
	body[0] = PEACH_BA_CATEGORY;
	body[1] = PEACH_BA_ACTION_ADDBA_RESP;
	body[2] = req->dialog_token;
	peach_wr16(body + 3u, status);

	win = (status == PEACH_BA_STATUS_SUCCESS) ? (uint16_t)(granted_win & 0x3ffu) : 0u;
	params = (uint16_t)((req->policy_immediate ? 0x0002u : 0u) |
	    ((req->tid & 0xfu) << 2) |
	    (win << 6));
	peach_wr16(body + 5u, params);
	peach_wr16(body + 7u, (status == PEACH_BA_STATUS_SUCCESS) ? req->timeout : 0u);

	return PEACH_BA_ADDBA_RESP_BYTES;
}
