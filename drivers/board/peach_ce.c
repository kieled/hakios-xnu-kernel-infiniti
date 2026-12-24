/*
 * Qualcomm WCN7861 (17cb:110e, Peach v2) Copy Engine (CE0..4), HTC transport,
 * and HTT 6-ring RX buffer management.
 *
 * Portable across XNU kernel (bsd/dev/board) and standalone host unit tests:
 * all hardware access, DMA allocation/cache maintenance, and timing go through
 * struct peach_io. Every NC DMA allocation is <= 64 KiB (Section 3 budget).
 */
#include "peach_hw.h"

#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <string.h>
#endif

/* ---- CE pipe table (matches Peach v2 WLFW service map) -------------------------------------------- */

struct peach_ce_pipe_cfg {
	uint8_t  pipe;
	uint16_t src_entries;
	uint16_t dst_entries;
	uint16_t buf_bytes;
};

static const struct peach_ce_pipe_cfg k_ce_pipes[PEACH_CE_HOST_PIPE_COUNT] = {
	{ PEACH_CE_PIPE_CTRL_OUT, PEACH_CE_PIPE0_SRC_ENTRIES, 0u,                         PEACH_CE_BUF_BYTES },
	{ PEACH_CE_PIPE_DATA_IN,  0u,                         PEACH_CE_PIPE1_DST_ENTRIES, PEACH_CE_BUF_BYTES },
	{ PEACH_CE_PIPE_MSG_IN,   0u,                         PEACH_CE_PIPE2_DST_ENTRIES, PEACH_CE_WMI_BUF_BYTES },
	{ PEACH_CE_PIPE_MSG_OUT,  PEACH_CE_PIPE3_SRC_ENTRIES, 0u,                         PEACH_CE_WMI_BUF_BYTES },
	{ PEACH_CE_PIPE_HTT_OUT,  PEACH_CE_PIPE4_SRC_ENTRIES, 0u,                         PEACH_CE_HTT_BUF_BYTES },
};

/* ---- low-level helpers ---------------------------------------------------------------------------- */

static inline uint32_t
peach_load_ptr(const volatile uint32_t *p)
{
	uint32_t v;

	if (!p)
		return 0u;
	v = *p;
	peach_dma_rmb();
	return v;
}

static inline void
peach_store_ptr(volatile uint32_t *p, uint32_t v)
{
	if (p)
		*p = v;
}

static inline uint32_t
peach_align_up(uint32_t v, uint32_t align)
{
	return (v + align - 1u) & ~(align - 1u);
}

static inline uint32_t
peach_srng_ptr_of(const struct peach_srng *r, uint32_t slot)
{
	return slot * r->words;
}

static inline uint32_t
peach_srng_slot_of(const struct peach_srng *r, uint32_t ptr_words)
{
	uint32_t size = r->entries * r->words;

	if (!size || !r->words)
		return 0u;
	return (ptr_words % size) / r->words;
}

static inline uint32_t
peach_srng_free(const struct peach_srng *r)
{
	uint32_t theirs, used;

	if (!r->entries)
		return 0u;
	theirs = peach_srng_slot_of(r, peach_load_ptr(r->theirs));
	used = (r->ours + r->entries - theirs) % r->entries;
	return r->entries - used - 1u;
}

static inline uint64_t
peach_now_us(const struct peach_io *io)
{
	return (io && io->now_us) ? io->now_us(io->ctx) : 0u;
}

static inline void
peach_sleep_ms(const struct peach_io *io, uint32_t ms)
{
	if (io && io->sleep_ms)
		io->sleep_ms(io->ctx, ms);
}

static inline void
peach_dma_clean(const struct peach_io *io, const void *va, size_t len)
{
	if (io && io->dma_clean && va && len)
		io->dma_clean(io->ctx, va, len);
}

static inline void
peach_dma_inval(const struct peach_io *io, void *va, size_t len)
{
	if (io && io->dma_inval && va && len)
		io->dma_inval(io->ctx, va, len);
}

/* ---- CE ring planning & programming --------------------------------------------------------------- */

static bool
peach_ce_plan_ring(struct peach_srng *r, uint8_t *slab_va, uint32_t slab_iova,
    uint32_t *slab_off, uint32_t slab_cap,
    uint32_t entries, uint32_t words, uint32_t r0, uint32_t r2, uint32_t ring_id,
    uint8_t *ptrs_va, uint32_t ptrs_iova, uint32_t *ptr_idx)
{
	uint32_t bytes, off;

	if (!entries || (entries & (entries - 1u)) != 0u)
		return false;
	if (entries * words > PEACH_CE_RING_SIZE_MAX_WORDS)
		return false;

	bytes = entries * words * 4u;
	off = peach_align_up(*slab_off, 64u);
	if (off + bytes > slab_cap)
		return false;

	r->va = slab_va + off;
	r->iova = slab_iova + off;
	r->entries = entries;
	r->words = words;
	r->r0 = r0;
	r->r2 = r2;
	r->ring_id = ring_id;
	r->theirs = (volatile uint32_t *)(void *)(ptrs_va + (*ptr_idx) * 4u);
	r->theirs_iova = ptrs_iova + (*ptr_idx) * 4u;
	r->ours = 0u;
	r->is_cached = false;

	*slab_off = off + bytes;
	(*ptr_idx)++;
	return true;
}

static void
peach_ce_program_ring(const struct peach_io *io, struct peach_srng *r, bool host_produces)
{
	uint32_t size_words = r->entries * r->words;
	uint32_t msb, rid, misc;

	r->ours = 0u;
	peach_store_ptr(r->theirs, 0u);
	peach_dma_wmb();

	/* Pre-clear PEACH_RING_MISC (disable ring) before programming base/size/id/HP/TP */
	io->chip_wr32(io->ctx, r->r0 + PEACH_RING_MISC, 0u);

	io->chip_wr32(io->ctx, r->r0 + PEACH_RING_BASE_LSB, r->iova);
	msb = (size_words & PEACH_RING_BASE_MSB_SIZE_MASK) << PEACH_RING_BASE_MSB_SIZE_SHIFT;
	io->chip_wr32(io->ctx, r->r0 + PEACH_RING_BASE_MSB, msb);

	rid = (r->words & PEACH_RING_ID_ENTRY_SIZE_MASK) |
	    (host_produces ? 0u : ((r->ring_id & 0xffu) << PEACH_RING_ID_RING_ID_SHIFT));
	io->chip_wr32(io->ctx, r->r0 + PEACH_RING_ID, rid);

	if (host_produces) {
		io->chip_wr32(io->ctx, r->r0 + PEACH_SRC_RING_CONSUMER_INT0, 0u);
		io->chip_wr32(io->ctx, r->r0 + PEACH_SRC_RING_CONSUMER_INT1, 0u);
		io->chip_wr32(io->ctx, r->r0 + PEACH_SRC_RING_TP_ADDR_LO, r->theirs_iova);
		io->chip_wr32(io->ctx, r->r0 + PEACH_SRC_RING_TP_ADDR_HI, 0u);
	} else {
		io->chip_wr32(io->ctx, r->r0 + PEACH_DST_RING_PRODUCER_INT, 0u);
		io->chip_wr32(io->ctx, r->r0 + PEACH_DST_RING_HP_ADDR_LO, r->theirs_iova);
		io->chip_wr32(io->ctx, r->r0 + PEACH_DST_RING_HP_ADDR_HI, 0u);
	}

	io->chip_wr32(io->ctx, r->r2, 0u);
	io->chip_wr32(io->ctx, r->r2 + 4u, 0u);

	misc = PEACH_RING_MISC_ENABLE | (host_produces ? PEACH_RING_MISC_LOOP_CNT_DIS : 0u);
	io->chip_wr32(io->ctx, r->r0 + PEACH_RING_MISC, misc);
}

static uint32_t
peach_ce_post_rx(struct peach_ce_htc *c, uint32_t pipe_idx)
{
	struct peach_ce_pipe *p;
	uint32_t b, posted = 0u;

	if (pipe_idx >= PEACH_CE_HOST_PIPE_COUNT)
		return 0u;
	p = &c->pipes[pipe_idx];
	if (!p->has_dst)
		return 0u;

	for (b = 0u; b < p->rx_count; b++) {
		struct peach_ce_buf *buf = &p->rx[b];
		uint8_t *desc;

		if (buf->busy || !buf->va)
			continue;
		if (!peach_srng_free(&p->dst))
			break;

		/* Discard any speculative/stale CPU lines before firmware writes into buf */
		peach_dma_inval(&c->io, buf->va, buf->bytes);

		desc = p->dst.va + p->dst.ours * p->dst.words * 4u;
		peach_wr32(desc, buf->iova);
		peach_wr32(desc + 4u, (p->dst.ring_id & 0xffu) << PEACH_CE_DESC_RING_ID_SHIFT);

		p->rx_slot[p->dst.ours] = (uint8_t)b;
		buf->busy = true;
		buf->length = 0u;
		p->dst.ours = (p->dst.ours + 1u) % p->dst.entries;
		posted++;
	}

	if (posted) {
		peach_dma_wmb();
		c->io.chip_wr32(c->io.ctx, p->dst.r2, peach_srng_ptr_of(&p->dst, p->dst.ours));
		c->ce_posted += posted;
	}
	return posted;
}

static int
peach_ce_claim_tx(struct peach_ce_htc *c)
{
	uint32_t i;

	for (i = 0u; i < PEACH_CE_TX_BUFS; i++) {
		if (!c->tx[i].busy && c->tx[i].va) {
			c->tx[i].busy = true;
			c->tx[i].length = 0u;
			return (int)i;
		}
	}
	return -1;
}

static bool
peach_ce_send_buf(struct peach_ce_htc *c, uint32_t pipe_idx, uint32_t tx_idx, uint32_t len, uint32_t meta)
{
	struct peach_ce_pipe *p;
	struct peach_ce_buf *tx;
	uint8_t *desc;

	if (pipe_idx >= PEACH_CE_HOST_PIPE_COUNT || tx_idx >= PEACH_CE_TX_BUFS)
		return false;
	p = &c->pipes[pipe_idx];
	tx = &c->tx[tx_idx];
	if (!p->has_src || !tx->busy || !tx->va || !len || len > tx->bytes || len > PEACH_CE_DESC_LEN_MASK)
		return false;
	if (!peach_srng_free(&p->src)) {
		tx->busy = false;
		return false;
	}

	/* Push CPU writes for the cached TX buffer to RAM before ringing CE HP */
	peach_dma_clean(&c->io, tx->va, len);

	desc = p->src.va + p->src.ours * p->src.words * 4u;
	peach_wr32(desc + 0u, tx->iova);
	peach_wr32(desc + 4u, (len & PEACH_CE_DESC_LEN_MASK) << PEACH_CE_DESC_LEN_SHIFT);
	peach_wr32(desc + 8u, meta & PEACH_CE_DESC_META_MASK);
	peach_wr32(desc + 12u, (p->src.ring_id & 0xffu) << PEACH_CE_DESC_RING_ID_SHIFT);

	p->tx_slot[p->src.ours] = (uint8_t)tx_idx;
	tx->length = len;
	p->src.ours = (p->src.ours + 1u) % p->src.entries;

	peach_dma_wmb();
	c->io.chip_wr32(c->io.ctx, p->src.r2, peach_srng_ptr_of(&p->src, p->src.ours));
	c->ce_sent++;
	return true;
}

bool
peach_ce_init(struct peach_ce_htc *c, const struct peach_io *io)
{
	uint32_t slab_off = 0u, ptr_idx = 0u, buf_off = 0u;
	uint8_t *ptrs_va;
	uint32_t ptrs_iova;
	uint32_t i, b;

	if (!c || !io || !io->chip_rd32 || !io->chip_wr32 || !io->dma_alloc || !io->dma_alloc_nc)
		return false;

	memset(c, 0, sizeof(*c));
	c->io = *io;
	c->wmi_ep = -1;
	c->htt_ep = -1;

	/* 16 KiB NC slab for CE descriptors + 7 shadow pointers (<= 64 KiB budget) */
	if (!c->io.dma_alloc_nc(c->io.ctx, PEACH_CE_NC_SLAB_BYTES, 4096u,
	    &c->nc_slab_iova, (void **)&c->nc_slab_va) || !c->nc_slab_va)
		return false;
	memset(c->nc_slab_va, 0, PEACH_CE_NC_SLAB_BYTES);

	/* 320 KiB scattered pool for CE TX/RX payload buffers (64-byte aligned buffers) */
	if (!c->io.dma_alloc(c->io.ctx, PEACH_CE_BUF_POOL_BYTES, 4096u,
	    &c->buf_pool_iova, (void **)&c->buf_pool_va) || !c->buf_pool_va)
		return false;
	memset(c->buf_pool_va, 0, PEACH_CE_BUF_POOL_BYTES);
	peach_dma_clean(&c->io, c->buf_pool_va, PEACH_CE_BUF_POOL_BYTES);

	/* Reserve first 64 bytes of NC slab for CE shadow pointers (7 x u32 = 28B) */
	ptrs_va = c->nc_slab_va;
	ptrs_iova = c->nc_slab_iova;
	slab_off = 64u;

	for (i = 0u; i < PEACH_CE_HOST_PIPE_COUNT; i++) {
		const struct peach_ce_pipe_cfg *cfg = &k_ce_pipes[i];
		struct peach_ce_pipe *p = &c->pipes[i];
		uint32_t src_unit = PEACH_UNIT_CE0_SRC + (uint32_t)cfg->pipe * PEACH_CE_UNIT_STRIDE;
		uint32_t dst_unit = PEACH_UNIT_CE0_DST + (uint32_t)cfg->pipe * PEACH_CE_UNIT_STRIDE;

		p->pipe = cfg->pipe;
		if (cfg->src_entries) {
			if (cfg->src_entries > PEACH_CE_TX_SLOTS_MAX)
				return false;
			if (!peach_ce_plan_ring(&p->src, c->nc_slab_va, c->nc_slab_iova,
			    &slab_off, PEACH_CE_NC_SLAB_BYTES,
			    cfg->src_entries, PEACH_CE_SRC_DESC_WORDS,
			    src_unit, src_unit + PEACH_CE_R2_HP,
			    PEACH_RING_ID_CE0_SRC + cfg->pipe,
			    ptrs_va, ptrs_iova, &ptr_idx))
				return false;
			p->has_src = true;
		}
		if (cfg->dst_entries) {
			if (cfg->dst_entries <= PEACH_CE_DST_KEEP_FREE ||
			    cfg->dst_entries > PEACH_CE_RX_BUFS_MAX + PEACH_CE_DST_KEEP_FREE)
				return false;
			if (!peach_ce_plan_ring(&p->dst, c->nc_slab_va, c->nc_slab_iova,
			    &slab_off, PEACH_CE_NC_SLAB_BYTES,
			    cfg->dst_entries, PEACH_CE_DST_DESC_WORDS,
			    dst_unit, dst_unit + PEACH_CE_R2_HP,
			    PEACH_RING_ID_CE0_DST + cfg->pipe,
			    ptrs_va, ptrs_iova, &ptr_idx))
				return false;
			if (!peach_ce_plan_ring(&p->status, c->nc_slab_va, c->nc_slab_iova,
			    &slab_off, PEACH_CE_NC_SLAB_BYTES,
			    cfg->dst_entries, PEACH_CE_STATUS_DESC_WORDS,
			    dst_unit + PEACH_CE_STATUS_RING_BASE,
			    dst_unit + PEACH_CE_STATUS_R2_HP,
			    PEACH_RING_ID_CE0_DST_STATUS + cfg->pipe,
			    ptrs_va, ptrs_iova, &ptr_idx))
				return false;
			p->has_dst = true;
			p->rx_count = cfg->dst_entries - PEACH_CE_DST_KEEP_FREE;
			for (b = 0u; b < p->rx_count; b++) {
				buf_off = peach_align_up(buf_off, 64u);
				if (buf_off + cfg->buf_bytes > PEACH_CE_BUF_POOL_BYTES)
					return false;
				p->rx[b].va = c->buf_pool_va + buf_off;
				p->rx[b].iova = c->buf_pool_iova + buf_off;
				p->rx[b].bytes = cfg->buf_bytes;
				buf_off += cfg->buf_bytes;
			}
		}
	}

	for (i = 0u; i < PEACH_CE_TX_BUFS; i++) {
		buf_off = peach_align_up(buf_off, 64u);
		if (buf_off + PEACH_CE_WMI_BUF_BYTES > PEACH_CE_BUF_POOL_BYTES)
			return false;
		c->tx[i].va = c->buf_pool_va + buf_off;
		c->tx[i].iova = c->buf_pool_iova + buf_off;
		c->tx[i].bytes = PEACH_CE_WMI_BUF_BYTES;
		buf_off += PEACH_CE_WMI_BUF_BYTES;
	}

	/* Program CE0..4 registers */
	for (i = 0u; i < PEACH_CE_HOST_PIPE_COUNT; i++) {
		struct peach_ce_pipe *p = &c->pipes[i];

		if (p->has_src) {
			p->src_taken = 0u;
			peach_ce_program_ring(&c->io, &p->src, true);
		}
		if (p->has_dst) {
			uint32_t dst_unit = PEACH_UNIT_CE0_DST + (uint32_t)p->pipe * PEACH_CE_UNIT_STRIDE;
			uint32_t ctrl;

			p->dst_taken = 0u;
			peach_ce_program_ring(&c->io, &p->dst, true);
			ctrl = (c->io.chip_rd32(c->io.ctx, dst_unit + PEACH_CE_DST_RING_CTRL) &
			    ~PEACH_CE_DST_RING_CTRL_MAX_LEN) |
			    (k_ce_pipes[i].buf_bytes & PEACH_CE_DST_RING_CTRL_MAX_LEN);
			c->io.chip_wr32(c->io.ctx, dst_unit + PEACH_CE_DST_RING_CTRL, ctrl);
			peach_ce_program_ring(&c->io, &p->status, false);
		}
	}

	/* Post initial RX buffers on CE1 and CE2 */
	for (i = 0u; i < PEACH_CE_HOST_PIPE_COUNT; i++) {
		if (c->pipes[i].has_dst)
			(void)peach_ce_post_rx(c, i);
	}

	c->ce_ready = true;
	return true;
}

static bool
peach_ce_tx_idle(const struct peach_ce_htc *c)
{
	uint32_t i;

	for (i = 0u; i < PEACH_CE_TX_BUFS; i++) {
		if (c->tx[i].busy)
			return false;
	}
	return true;
}

static uint32_t
peach_ce_reap_tx(struct peach_ce_htc *c)
{
	uint32_t i, reaped = 0u;

	for (i = 0u; i < PEACH_CE_HOST_PIPE_COUNT; i++) {
		struct peach_ce_pipe *p = &c->pipes[i];
		uint32_t theirs, in_flight;

		if (!p->has_src)
			continue;
		theirs = peach_srng_slot_of(&p->src, peach_load_ptr(p->src.theirs));
		in_flight = (p->src.ours + p->src.entries - p->src_taken) % p->src.entries;
		while (p->src_taken != theirs && in_flight--) {
			uint32_t tx_idx = p->tx_slot[p->src_taken];

			p->src_taken = (p->src_taken + 1u) % p->src.entries;
			if (tx_idx < PEACH_CE_TX_BUFS && c->tx[tx_idx].busy) {
				c->tx[tx_idx].busy = false;
				c->ce_completions++;
			} else {
				c->ce_dropped++;
			}
			reaped++;
		}
	}
	return reaped;
}

void
peach_ce_stop(struct peach_ce_htc *c)
{
	uint32_t i;

	if (!c || !c->ce_ready)
		return;

	for (i = 0u; i < 20u && !peach_ce_tx_idle(c); i++) {
		(void)peach_ce_reap_tx(c);
		if (!peach_ce_tx_idle(c))
			peach_sleep_ms(&c->io, 1u);
	}

	for (i = 0u; i < PEACH_CE_HOST_PIPE_COUNT; i++) {
		struct peach_ce_pipe *p = &c->pipes[i];

		if (p->has_src)
			c->io.chip_wr32(c->io.ctx, p->src.r0 + PEACH_RING_MISC, 0u);
		if (p->has_dst) {
			c->io.chip_wr32(c->io.ctx, p->dst.r0 + PEACH_RING_MISC, 0u);
			c->io.chip_wr32(c->io.ctx, p->status.r0 + PEACH_RING_MISC, 0u);
		}
	}
	c->ce_ready = false;
}

/* ---- HTC trailer & HTT T2H dispatch --------------------------------------------------------------- */

static void
peach_htc_parse_trailer(struct peach_ce_htc *c, const uint8_t *at, uint32_t len)
{
	c->htc_trailers++;
	while (len >= PEACH_HTC_RECORD_HDR_BYTES) {
		uint32_t rec_id = at[0];
		uint32_t rec_len = at[1];

		if (rec_len + PEACH_HTC_RECORD_HDR_BYTES > len) {
			c->htc_bad++;
			return;
		}
		if (rec_id == PEACH_HTC_RECORD_CREDITS) {
			uint32_t off;

			for (off = 0u; off + PEACH_HTC_CREDIT_REPORT_BYTES <= rec_len;
			    off += PEACH_HTC_CREDIT_REPORT_BYTES) {
				uint8_t ep = at[PEACH_HTC_RECORD_HDR_BYTES + off];
				uint8_t cred = at[PEACH_HTC_RECORD_HDR_BYTES + off + 1u];

				c->htc_credit_reports++;
				if (ep < PEACH_HTC_ENDPOINTS && c->ep[ep].used) {
					c->ep[ep].credits += (int32_t)cred;
					c->htc_credits_given += cred;
				} else {
					c->htc_bad++;
				}
			}
		}
		at += PEACH_HTC_RECORD_HDR_BYTES + rec_len;
		len -= PEACH_HTC_RECORD_HDR_BYTES + rec_len;
	}
}

static __attribute__((noinline)) void
peach_htt_handle_t2h(struct peach_ce_htc *c, const uint8_t *payload, uint32_t len,
    peach_htt_peer_cb on_peer, void *peer_ctx)
{
	uint32_t w0, type;

	if (!payload || len < 4u)
		return;
	w0 = peach_rd32(payload);
	type = w0 & 0xffu;

	if (type == PEACH_HTT_T2H_VERSION_CONF) {
		if (c->htt_rx) {
			c->htt_rx->version_seen = true;
			c->htt_rx->version_minor = (w0 >> 8) & 0xffu;
			c->htt_rx->version_major = (w0 >> 16) & 0xffu;
		}
		return;
	}

	if (type == PEACH_HTT_T2H_PEER_MAP || type == PEACH_HTT_T2H_PEER_MAP2 ||
	    type == PEACH_HTT_T2H_PEER_MAP3 || type == PEACH_HTT_T2H_PEER_UNMAP ||
	    type == PEACH_HTT_T2H_PEER_UNMAP2) {
		struct peach_peer_map_ev ev;
		uint32_t w1, w2, w3;
		bool unmap = (type == PEACH_HTT_T2H_PEER_UNMAP || type == PEACH_HTT_T2H_PEER_UNMAP2);

		if (len < 12u)
			return;
		memset(&ev, 0, sizeof(ev));
		ev.mapped = !unmap;
		ev.vdev_id = (uint8_t)((w0 >> 8) & 0xffu);
		ev.peer_id = (uint16_t)((w0 >> 16) & 0xffffu);

		w1 = peach_rd32(payload + 4u);
		w2 = peach_rd32(payload + 8u);
		ev.mac[0] = (uint8_t)(w1 & 0xffu);
		ev.mac[1] = (uint8_t)((w1 >> 8) & 0xffu);
		ev.mac[2] = (uint8_t)((w1 >> 16) & 0xffu);
		ev.mac[3] = (uint8_t)((w1 >> 24) & 0xffu);
		ev.mac[4] = (uint8_t)(w2 & 0xffu);
		ev.mac[5] = (uint8_t)((w2 >> 8) & 0xffu);

		if (!unmap) {
			w3 = (len >= 16u) ? peach_rd32(payload + 12u) : 0u;
			if (type == PEACH_HTT_T2H_PEER_MAP3) {
				ev.is_v3 = true;
				ev.hw_peer_id = (uint16_t)(w3 & 0xffffu);
				ev.ast_hash = (uint16_t)((w3 >> 16) & 0xfu);
				ev.cache_set = (uint8_t)((w3 >> 16) & 0xfu);
			} else {
				ev.hw_peer_id = (uint16_t)((w2 >> 16) & 0xffffu);
				ev.ast_hash = (type == PEACH_HTT_T2H_PEER_MAP2 && len >= 16u)
				    ? (uint16_t)(w3 & 0xffffu) : 0u;
			}
		}

		if (on_peer)
			on_peer(peer_ctx, &ev);
	}
}

/* ---- internal HTC poll supporting control-message capture during connect -------------------------- */

struct peach_htc_ctrl_capture {
	bool     got;
	uint16_t msg_id;
	uint32_t len;
	uint8_t  buf[PEACH_HTC_MAX_CTRL_MSG];
};

static uint32_t
peach_htc_poll_core(struct peach_ce_htc *c,
    peach_htc_rx_cb on_wmi, void *wmi_ctx,
    peach_htt_peer_cb on_peer, void *peer_ctx,
    struct peach_htc_ctrl_capture *ctrl_cap)
{
	uint32_t i, seen = 0u;

	if (!c || !c->ce_ready)
		return 0u;

	seen += peach_ce_reap_tx(c);

	for (i = 0u; i < PEACH_CE_HOST_PIPE_COUNT; i++) {
		struct peach_ce_pipe *p = &c->pipes[i];
		uint32_t theirs;
		bool moved = false;

		if (!p->has_dst)
			continue;

		theirs = peach_srng_slot_of(&p->status, peach_load_ptr(p->status.theirs));
		while (p->status.ours != theirs) {
			const uint8_t *sdesc = p->status.va + p->status.ours * p->status.words * 4u;
			uint32_t flags = peach_rd32(sdesc);
			uint32_t length = (flags >> PEACH_CE_STATUS_LEN_SHIFT) & PEACH_CE_STATUS_LEN_MASK;
			uint32_t dst_slot, buf_idx;

			p->status.ours = (p->status.ours + 1u) % p->status.entries;
			moved = true;
			seen++;

			dst_slot = p->dst_taken;
			p->dst_taken = (p->dst_taken + 1u) % p->dst.entries;
			buf_idx = p->rx_slot[dst_slot];

			if (buf_idx >= p->rx_count || !p->rx[buf_idx].busy ||
			    !length || length > p->rx[buf_idx].bytes) {
				c->ce_dropped++;
				if (buf_idx < p->rx_count)
					p->rx[buf_idx].busy = false;
				continue;
			}

			/* Invalidate CPU cache before reading DMA payload */
			peach_dma_inval(&c->io, p->rx[buf_idx].va, length);
			p->rx[buf_idx].length = length;
			c->ce_received++;

			/* Decode HTC frame */
			if (length < PEACH_HTC_HDR_BYTES) {
				c->htc_bad++;
			} else {
				const uint8_t *data = p->rx[buf_idx].va;
				uint32_t w0 = peach_rd32(data);
				uint32_t w1 = peach_rd32(data + 4u);
				uint8_t ep = (uint8_t)(w0 & PEACH_HTC_HDR_EP_MASK);
				uint32_t hflags = (w0 >> PEACH_HTC_HDR_FLAGS_SHIFT) & 0xffu;
				uint32_t pay_len = (w0 >> PEACH_HTC_HDR_LEN_SHIFT) & 0xffffu;
				bool ok = true;

				if (ep >= PEACH_HTC_ENDPOINTS ||
				    pay_len + PEACH_HTC_HDR_BYTES > length ||
				    pay_len + PEACH_HTC_HDR_BYTES > PEACH_HTC_MAX_MSG) {
					c->htc_bad++;
					ok = false;
				}

				if (ok) {
					c->htc_rx++;
					if (hflags & PEACH_HTC_FLAG_TRAILER_PRESENT) {
						uint32_t tr_len = (w1 >> PEACH_HTC_CTRL_TRAILER_SHIFT) & 0xffu;

						if (tr_len < PEACH_HTC_RECORD_HDR_BYTES || tr_len > pay_len) {
							c->htc_bad++;
							ok = false;
						} else {
							peach_htc_parse_trailer(c,
							    data + PEACH_HTC_HDR_BYTES + pay_len - tr_len,
							    tr_len);
							pay_len -= tr_len;
						}
					}
				}

				if (ok && pay_len > 0u) {
					const uint8_t *pay = data + PEACH_HTC_HDR_BYTES;

					if (ep == 0u) {
						if (pay_len < 4u) {
							c->htc_bad++;
						} else if (ctrl_cap && !ctrl_cap->got) {
							uint32_t copy = pay_len;

							if (copy > sizeof(ctrl_cap->buf))
								copy = sizeof(ctrl_cap->buf);
							memcpy(ctrl_cap->buf, pay, copy);
							ctrl_cap->len = copy;
							ctrl_cap->msg_id = (uint16_t)(peach_rd32(pay) & PEACH_HTC_MSG_ID_MASK);
							ctrl_cap->got = true;
						}
					} else if (c->ep[ep].used) {
						c->ep[ep].received++;
						if ((int)ep == c->wmi_ep) {
							if (on_wmi)
								on_wmi(wmi_ctx, ep, pay, pay_len);
						} else if ((int)ep == c->htt_ep) {
							peach_htt_handle_t2h(c, pay, pay_len, on_peer, peer_ctx);
						}
					}
				}
			}

			/* Release and immediately repost RX buffer so CE ring never starves */
			p->rx[buf_idx].busy = false;
		}

		if (moved) {
			peach_mb();
			c->io.chip_wr32(c->io.ctx, p->status.r2 + 4u,
			    peach_srng_ptr_of(&p->status, p->status.ours));
			(void)peach_ce_post_rx(c, i);
		}
	}

	return seen;
}

uint32_t
peach_htc_poll(struct peach_ce_htc *c, peach_htc_rx_cb on_wmi, peach_htt_peer_cb on_peer, void *cb_ctx)
{
	peach_htc_rx_cb wcb;
	void *wctx;
	peach_htt_peer_cb pcb;
	void *pctx;

	if (!c)
		return 0u;
	wcb = on_wmi ? on_wmi : c->default_wmi_cb;
	wctx = on_wmi ? cb_ctx : c->default_wmi_ctx;
	pcb = on_peer ? on_peer : c->default_peer_cb;
	pctx = on_peer ? cb_ctx : c->default_peer_ctx;

	return peach_htc_poll_core(c, wcb, wctx, pcb, pctx, NULL);
}

bool
peach_htc_send(struct peach_ce_htc *c, uint8_t ep_id, const void *data, uint32_t len, uint32_t timeout_ms)
{
	struct peach_htc_ep *ep;
	struct peach_ce_pipe *pipe;
	uint32_t total, need = 0u;
	uint64_t deadline;

	if (!c || !c->ce_ready || ep_id >= PEACH_HTC_ENDPOINTS)
		return false;
	ep = &c->ep[ep_id];
	if (!ep->used || ep->ul_pipe >= PEACH_CE_HOST_PIPE_COUNT)
		return false;
	if ((len > 0u && !data) || len > ep->max_msg)
		return false;

	total = len + PEACH_HTC_HDR_BYTES;
	if (total > k_ce_pipes[ep->ul_pipe].buf_bytes || total > PEACH_CE_WMI_BUF_BYTES)
		return false;

	pipe = &c->pipes[ep->ul_pipe];
	if (!pipe->has_src)
		return false;

	if (ep->credit_flow) {
		if (!c->credit_size)
			return false;
		need = (total + c->credit_size - 1u) / c->credit_size;
	}

	deadline = peach_now_us(&c->io) + (uint64_t)timeout_ms * 1000u;
	for (;;) {
		int tx_idx;
		bool credits_ok = !ep->credit_flow || (ep->credits >= (int32_t)need);

		(void)peach_ce_reap_tx(c);
		if (credits_ok && peach_srng_free(&pipe->src) > 0u) {
			tx_idx = peach_ce_claim_tx(c);
			if (tx_idx >= 0) {
				uint8_t *buf = c->tx[tx_idx].va;
				uint32_t hflags = ep->credit_flow ? PEACH_HTC_FLAG_NEED_CREDIT_UPDATE : 0u;

				if (ep->credit_flow)
					ep->credits -= (int32_t)need;

				peach_wr32(buf + 0u,
				    (uint32_t)ep_id |
				    ((hflags & 0xffu) << PEACH_HTC_HDR_FLAGS_SHIFT) |
				    ((len & 0xffffu) << PEACH_HTC_HDR_LEN_SHIFT));
				peach_wr32(buf + 4u, ((uint32_t)ep->seq++) << PEACH_HTC_CTRL_SEQ_SHIFT);
				if (len > 0u)
					memcpy(buf + PEACH_HTC_HDR_BYTES, data, len);

				if (!peach_ce_send_buf(c, ep->ul_pipe, (uint32_t)tx_idx, total, ep_id)) {
					if (ep->credit_flow)
						ep->credits += (int32_t)need;
					return false;
				}
				ep->sent++;
				c->htc_tx++;
				return true;
			}
		}

		/* Pump RX so credit reports and WMI/HTT events are never dropped while waiting */
		(void)peach_htc_poll_core(c,
		    c->default_wmi_cb, c->default_wmi_ctx,
		    c->default_peer_cb, c->default_peer_ctx, NULL);

		if (timeout_ms == 0u || peach_now_us(&c->io) >= deadline)
			return false;
		peach_sleep_ms(&c->io, 1u);
	}
}

static bool
peach_htc_wait_ctrl(struct peach_ce_htc *c, struct peach_htc_ctrl_capture *cap, uint32_t timeout_ms)
{
	uint64_t deadline = peach_now_us(&c->io) + (uint64_t)timeout_ms * 1000u;

	memset(cap, 0, sizeof(*cap));
	for (;;) {
		(void)peach_htc_poll_core(c,
		    c->default_wmi_cb, c->default_wmi_ctx,
		    c->default_peer_cb, c->default_peer_ctx, cap);
		if (cap->got)
			return true;
		if (peach_now_us(&c->io) >= deadline)
			return false;
		peach_sleep_ms(&c->io, 1u);
	}
}

static bool
peach_htc_connect_one(struct peach_ce_htc *c, uint16_t service,
    uint8_t ul_pipe, uint8_t dl_pipe, bool credit_flow, uint32_t recv_alloc, int *ep_out)
{
	uint8_t req[8];
	uint32_t flags;
	struct peach_htc_ctrl_capture cap;
	uint32_t w0, w1, max_msg;
	uint16_t resp_svc;
	uint8_t status, ep_id;

	peach_wr32(req + 0u, (uint32_t)PEACH_HTC_MSG_CONNECT_SERVICE |
	    ((uint32_t)service << PEACH_HTC_SERVICE_SHIFT));
	flags = (recv_alloc & 0xffu) << PEACH_HTC_CONN_RECV_ALLOC_SHIFT;
	if (!credit_flow)
		flags |= PEACH_HTC_CONN_FLAG_DIS_CREDIT_FLOW;
	peach_wr32(req + 4u, flags & PEACH_HTC_CONN_FLAGS_MASK);

	if (!peach_htc_send(c, 0u, req, sizeof(req), 1000u))
		return false;

	if (!peach_htc_wait_ctrl(c, &cap, 3000u))
		return false;
	if (cap.len < 12u || cap.msg_id != PEACH_HTC_MSG_CONNECT_SERVICE_RESP)
		return false;

	w0 = peach_rd32(cap.buf + 0u);
	w1 = peach_rd32(cap.buf + 4u);
	resp_svc = (uint16_t)(w0 >> PEACH_HTC_SERVICE_SHIFT);
	status = (uint8_t)(w1 & PEACH_HTC_RESP_STATUS_MASK);
	ep_id = (uint8_t)((w1 >> PEACH_HTC_RESP_EP_SHIFT) & 0xffu);
	max_msg = w1 >> PEACH_HTC_RESP_MAX_MSG_SHIFT;

	if (resp_svc != service || status != PEACH_HTC_CONN_STATUS_SUCCESS)
		return false;
	if (!ep_id || ep_id >= PEACH_HTC_ENDPOINTS || c->ep[ep_id].used ||
	    !max_msg || max_msg > PEACH_HTC_MAX_MSG)
		return false;

	c->ep[ep_id].service = service;
	c->ep[ep_id].id = ep_id;
	c->ep[ep_id].ul_pipe = ul_pipe;
	c->ep[ep_id].dl_pipe = dl_pipe;
	c->ep[ep_id].used = true;
	c->ep[ep_id].credit_flow = credit_flow;
	c->ep[ep_id].credits = credit_flow ? (int32_t)recv_alloc : 0;
	c->ep[ep_id].max_msg = max_msg;
	c->ep[ep_id].seq = 0u;

	if (ep_out)
		*ep_out = (int)ep_id;
	return true;
}

bool
peach_htc_connect_all(struct peach_ce_htc *c)
{
	struct peach_htc_ctrl_capture cap;
	uint32_t w0, w1, alloc_credits;

	if (!c || !c->ce_ready)
		return false;

	memset(c->ep, 0, sizeof(c->ep));
	c->wmi_ep = -1;
	c->htt_ep = -1;
	c->htc_ready = false;
	c->setup_sent = false;

	/* Endpoint 0: HTC control service (CE0 out / CE2 in, no credit flow) */
	c->ep[0].service = PEACH_SVC_CTRL;
	c->ep[0].id = 0u;
	c->ep[0].ul_pipe = PEACH_CE_PIPE_CTRL_OUT;
	c->ep[0].dl_pipe = PEACH_CE_PIPE_MSG_IN;
	c->ep[0].used = true;
	c->ep[0].credit_flow = false;
	c->ep[0].max_msg = PEACH_HTC_MAX_CTRL_MSG;

	/* Step 1: Wait for HTC Ready on EP 0 */
	if (!peach_htc_wait_ctrl(c, &cap, 3000u))
		return false;
	if (cap.len < 8u || cap.msg_id != PEACH_HTC_MSG_READY)
		return false;

	w0 = peach_rd32(cap.buf + 0u);
	w1 = peach_rd32(cap.buf + 4u);
	c->credits = w0 >> PEACH_HTC_READY_CREDITS_SHIFT;
	c->credit_size = w1 & PEACH_HTC_READY_CREDIT_SIZE_MASK;
	c->max_endpoints = (w1 >> PEACH_HTC_READY_EP_SHIFT) & 0xffu;
	if (cap.len >= 12u) {
		uint32_t w2 = peach_rd32(cap.buf + 8u);

		c->htc_version = w2 & 0xffu;
		c->htc_bundle = (w2 >> 8) & 0xffu;
	}
	if (!c->credits || !c->credit_size)
		return false;
	c->htc_ready = true;

	/* Step 2: Connect HTT data service (0x0300, pipe 4 out / 1 in, no credit flow) */
	if (!peach_htc_connect_one(c, PEACH_SVC_HTT_DATA,
	    PEACH_CE_PIPE_HTT_OUT, PEACH_CE_PIPE_DATA_IN, false, 0u, &c->htt_ep))
		return false;

	/* Step 3: Connect WMI Control service (0x0100, pipe 3 out / 2 in, credit flow) */
	alloc_credits = (c->credits > 0xffu) ? 0xffu : c->credits;
	if (!peach_htc_connect_one(c, PEACH_SVC_WMI_CONTROL,
	    PEACH_CE_PIPE_MSG_OUT, PEACH_CE_PIPE_MSG_IN, true, alloc_credits, &c->wmi_ep))
		return false;

	return true;
}

bool
peach_htc_send_setup_complete(struct peach_ce_htc *c)
{
	uint8_t setup_ex[12];

	if (!c || !c->ce_ready || !c->htc_ready || c->wmi_ep < 0)
		return false;
	if (c->setup_sent)
		return true;

	/* Step 4: Send SetupCompleteEx (no bundling) AFTER WMI RX callback is registered */
	peach_wr32(setup_ex + 0u, PEACH_HTC_MSG_SETUP_COMPLETE_EX);
	peach_wr32(setup_ex + 4u, 0u);
	peach_wr32(setup_ex + 8u, 0u);
	if (!peach_htc_send(c, 0u, setup_ex, sizeof(setup_ex), 1000u))
		return false;

	c->setup_sent = true;
	return true;
}

/* ---- HTT 6-ring setup, RX selection, refill & turn ------------------------------------------------ */

static inline void
peach_htt_put_buf(uint8_t *entry, uint32_t iova, uint32_t rbm, uint32_t cookie)
{
	peach_wr32(entry + 0u, iova);
	peach_wr32(entry + 4u,
	    ((rbm & 0xfu) << PEACH_HTT_RX_BUF_RBM_SHIFT) |
	    ((cookie & PEACH_HTT_RX_BUF_COOKIE_MASK) << PEACH_HTT_RX_BUF_COOKIE_SHIFT));
}

static inline uint32_t
peach_htt_slot_of(uint32_t ptr_words, uint32_t entries, uint32_t entry_words)
{
	if (!entries || !entry_words)
		return 0u;
	return (ptr_words / entry_words) % entries;
}

static bool
peach_htt_send_srng_setup(struct peach_ce_htc *c, uint32_t radio, uint32_t ring_id,
    uint32_t kind, uint32_t ring_iova, uint32_t entries, uint32_t entry_words,
    uint32_t hp_iova, uint32_t tp_iova)
{
	uint8_t msg[PEACH_HTT_SRNG_SETUP_WORDS * 4u];
	uint32_t size_words = entries * entry_words;

	memset(msg, 0, sizeof(msg));
	peach_wr32(msg + 0u,
	    PEACH_HTT_H2T_SRING_SETUP |
	    ((radio & 0xffu) << 8) |
	    ((ring_id & 0xffu) << 16) |
	    ((kind & 0xffu) << 24));
	peach_wr32(msg + 4u, ring_iova);
	peach_wr32(msg + 8u, 0u);
	peach_wr32(msg + 12u,
	    (size_words & 0xffffu) |
	    ((entry_words & 0xffu) << 16) |
	    (kind == PEACH_HTT_SW_TO_HW ? PEACH_HTT_SRNG_LOOP_CNT_DIS : 0u));
	peach_wr32(msg + 16u, hp_iova);
	peach_wr32(msg + 20u, 0u);
	peach_wr32(msg + 24u, tp_iova);
	peach_wr32(msg + 28u, 0u);

	return peach_htc_send(c, (uint8_t)c->htt_ep, msg, sizeof(msg), 1000u);
}

bool
peach_htt_init_rings(struct peach_ce_htc *c, struct peach_htt_rx *rx, uint32_t rbm)
{
	uint8_t *mac_va = NULL, *misc_va = NULL, *ptrs_va;
	uint32_t mac_iova = 0u, misc_iova = 0u, ptrs_iova;
	uint32_t i, radio;
	uint8_t ver_req[4];
	uint64_t deadline;

	if (!c || !rx || !c->ce_ready || c->htt_ep < 0)
		return false;

	memset(rx, 0, sizeof(*rx));
	rx->rbm = rbm;
	rx->buf_count = PEACH_HTT_RX_REFILL_ENTRIES;
	rx->buf_bytes = PEACH_HTT_RX_BUF_BYTES;

	/* NC alloc 1: refill ring (8192 x 8B = 64 KiB) */
	if (!c->io.dma_alloc_nc(c->io.ctx, 65536u, 4096u,
	    &rx->refill_iova, (void **)&rx->refill_va) || !rx->refill_va)
		return false;
	memset(rx->refill_va, 0, 65536u);

	/* NC alloc 2: mac_buf[0..1] (2 x 4096 x 8B = 64 KiB) */
	if (!c->io.dma_alloc_nc(c->io.ctx, 65536u, 4096u,
	    &mac_iova, (void **)&mac_va) || !mac_va)
		return false;
	memset(mac_va, 0, 65536u);
	rx->mac_va[0] = mac_va;
	rx->mac_iova[0] = mac_iova;
	rx->mac_va[1] = mac_va + 32768u;
	rx->mac_iova[1] = mac_iova + 32768u;

	/* NC alloc 3: err_dst (32 KiB) + mon_status[0..1] (1 KiB) + 12 x u32 HP/TP ptrs = 48 KiB */
	if (!c->io.dma_alloc_nc(c->io.ctx, 49152u, 4096u,
	    &misc_iova, (void **)&misc_va) || !misc_va)
		return false;
	memset(misc_va, 0, 49152u);
	rx->err_va = misc_va;
	rx->err_iova = misc_iova;
	rx->mon_va[0] = misc_va + 32768u;
	rx->mon_iova[0] = misc_iova + 32768u;
	rx->mon_va[1] = misc_va + 33280u;
	rx->mon_iova[1] = misc_iova + 33280u;

	ptrs_va = misc_va + 33792u;
	ptrs_iova = misc_iova + 33792u;
	rx->refill_hp = (volatile uint32_t *)(void *)(ptrs_va + 0u);
	rx->refill_hp_iova = ptrs_iova + 0u;
	rx->refill_tp = (volatile uint32_t *)(void *)(ptrs_va + 4u);
	rx->refill_tp_iova = ptrs_iova + 4u;

	rx->mac_hp[0] = (volatile uint32_t *)(void *)(ptrs_va + 8u);
	rx->mac_hp_iova[0] = ptrs_iova + 8u;
	rx->mac_tp[0] = (volatile uint32_t *)(void *)(ptrs_va + 12u);
	rx->mac_tp_iova[0] = ptrs_iova + 12u;

	rx->mac_hp[1] = (volatile uint32_t *)(void *)(ptrs_va + 16u);
	rx->mac_hp_iova[1] = ptrs_iova + 16u;
	rx->mac_tp[1] = (volatile uint32_t *)(void *)(ptrs_va + 20u);
	rx->mac_tp_iova[1] = ptrs_iova + 20u;

	rx->err_hp = (volatile uint32_t *)(void *)(ptrs_va + 24u);
	rx->err_hp_iova = ptrs_iova + 24u;
	rx->err_tp = (volatile uint32_t *)(void *)(ptrs_va + 28u);
	rx->err_tp_iova = ptrs_iova + 28u;

	rx->mon_hp[0] = (volatile uint32_t *)(void *)(ptrs_va + 32u);
	rx->mon_hp_iova[0] = ptrs_iova + 32u;
	rx->mon_tp[0] = (volatile uint32_t *)(void *)(ptrs_va + 36u);
	rx->mon_tp_iova[0] = ptrs_iova + 36u;

	rx->mon_hp[1] = (volatile uint32_t *)(void *)(ptrs_va + 40u);
	rx->mon_hp_iova[1] = ptrs_iova + 40u;
	rx->mon_tp[1] = (volatile uint32_t *)(void *)(ptrs_va + 44u);
	rx->mon_tp_iova[1] = ptrs_iova + 44u;

	/* Scattered alloc 1: 16 MiB RX buffer pool (8192 x 2048B) */
	if (!c->io.dma_alloc(c->io.ctx, rx->buf_count * rx->buf_bytes, 4096u,
	    &rx->buf_pool_iova, (void **)&rx->buf_pool_va) || !rx->buf_pool_va)
		return false;
	memset(rx->buf_pool_va, 0, (size_t)rx->buf_count * rx->buf_bytes);
	peach_dma_clean(&c->io, rx->buf_pool_va, (size_t)rx->buf_count * rx->buf_bytes);

	/* Scattered alloc 2: 256 KiB monitor status buffer pool (2 x 64 x 2048B) */
	if (!c->io.dma_alloc(c->io.ctx, PEACH_HTT_RX_RADIOS * PEACH_HTT_RX_MON_STATUS_ENTRIES * PEACH_HTT_RX_BUF_BYTES,
	    4096u, &rx->mon_buf_iova, (void **)&rx->mon_buf_va) || !rx->mon_buf_va)
		return false;
	memset(rx->mon_buf_va, 0,
	    (size_t)PEACH_HTT_RX_RADIOS * PEACH_HTT_RX_MON_STATUS_ENTRIES * PEACH_HTT_RX_BUF_BYTES);
	peach_dma_clean(&c->io, rx->mon_buf_va,
	    (size_t)PEACH_HTT_RX_RADIOS * PEACH_HTT_RX_MON_STATUS_ENTRIES * PEACH_HTT_RX_BUF_BYTES);

	/* Pre-fill refill ring (8191 buffers) and monitor status rings (2 x 63 buffers) BEFORE announcing */
	for (i = 0u; i + 1u < PEACH_HTT_RX_REFILL_ENTRIES; i++) {
		uint32_t iova = rx->buf_pool_iova + i * rx->buf_bytes;

		peach_htt_put_buf(rx->refill_va + i * PEACH_HTT_RX_BUF_ENTRY_WORDS * 4u,
		    iova, rx->rbm, i);
		rx->refill_slot[i] = (uint16_t)i;
		rx->refill_posted++;
	}
	rx->refill_ours = PEACH_HTT_RX_REFILL_ENTRIES - 1u;
	peach_dma_wmb();
	peach_store_ptr(rx->refill_hp, rx->refill_ours * PEACH_HTT_RX_BUF_ENTRY_WORDS);

	for (radio = 0u; radio < PEACH_HTT_RX_RADIOS; radio++) {
		for (i = 0u; i + 1u < PEACH_HTT_RX_MON_STATUS_ENTRIES; i++) {
			uint32_t iova = rx->mon_buf_iova +
			    (radio * PEACH_HTT_RX_MON_STATUS_ENTRIES + i) * PEACH_HTT_RX_BUF_BYTES;
			uint32_t cookie = 0x80000u | (radio << 12) | i;

			peach_htt_put_buf(rx->mon_va[radio] + i * PEACH_HTT_RX_BUF_ENTRY_WORDS * 4u,
			    iova, rx->rbm, cookie);
			rx->mon_slot_buf[radio][i] = (uint16_t)i;
		}
		rx->mon_ours[radio] = PEACH_HTT_RX_MON_STATUS_ENTRIES - 1u;
		peach_dma_wmb();
		peach_store_ptr(rx->mon_hp[radio], rx->mon_ours[radio] * PEACH_HTT_RX_BUF_ENTRY_WORDS);
	}

	c->htt_rx = rx;

	/* Send 4-byte HTT version request (word 0 = 0, ColorOS Peach v2 V1 tcl_metadata) */
	peach_wr32(ver_req + 0u, PEACH_HTT_H2T_VERSION_REQ);
	if (!peach_htc_send(c, (uint8_t)c->htt_ep, ver_req, sizeof(ver_req), 1000u))
		return false;

	deadline = peach_now_us(&c->io) + 3000000u;
	while (!rx->version_seen) {
		(void)peach_htc_poll(c, NULL, NULL, NULL);
		if (rx->version_seen)
			break;
		if (peach_now_us(&c->io) >= deadline)
			return false;
		peach_sleep_ms(&c->io, 1u);
	}

	/* Announce all 6 HTT rings */
	if (!peach_htt_send_srng_setup(c, 0u, PEACH_HTT_RING_HOST1_TO_FW_RXBUF, PEACH_HTT_SW_TO_SW,
	    rx->refill_iova, PEACH_HTT_RX_REFILL_ENTRIES, PEACH_HTT_RX_BUF_ENTRY_WORDS,
	    rx->refill_hp_iova, rx->refill_tp_iova))
		return false;
	rx->ring_announced[0] = true;

	for (radio = 0u; radio < PEACH_HTT_RX_RADIOS; radio++) {
		if (!peach_htt_send_srng_setup(c, radio + 1u, PEACH_HTT_RING_RXDMA_HOST_BUF, PEACH_HTT_SW_TO_HW,
		    rx->mac_iova[radio], PEACH_HTT_RX_MAC_BUF_ENTRIES, PEACH_HTT_RX_BUF_ENTRY_WORDS,
		    rx->mac_hp_iova[radio], rx->mac_tp_iova[radio]))
			return false;
		rx->ring_announced[1u + radio] = true;
	}

	if (!peach_htt_send_srng_setup(c, 1u, PEACH_HTT_RING_RXDMA_NON_MON_DEST, PEACH_HTT_HW_TO_SW,
	    rx->err_iova, PEACH_HTT_RX_ERR_DST_ENTRIES, PEACH_HTT_RX_ERR_DST_ENTRY_WORDS,
	    rx->err_hp_iova, rx->err_tp_iova))
		return false;
	rx->ring_announced[3] = true;

	for (radio = 0u; radio < PEACH_HTT_RX_RADIOS; radio++) {
		if (!peach_htt_send_srng_setup(c, radio + 1u, PEACH_HTT_RING_RXDMA_MON_STATUS, PEACH_HTT_SW_TO_HW,
		    rx->mon_iova[radio], PEACH_HTT_RX_MON_STATUS_ENTRIES, PEACH_HTT_RX_BUF_ENTRY_WORDS,
		    rx->mon_hp_iova[radio], rx->mon_tp_iova[radio]))
			return false;
		rx->ring_announced[4u + radio] = true;
	}

	rx->ready = true;
	return true;
}

bool
peach_htt_setup_rx_selection(struct peach_ce_htc *c, uint32_t buf_size)
{
	uint8_t msg[PEACH_HTT_RX_SEL_WORDS * 4u];
	uint32_t radio;

	if (!c || !c->ce_ready || c->htt_ep < 0)
		return false;
	if (!buf_size)
		buf_size = PEACH_HTT_RX_BUF_BYTES;

	for (radio = 0u; radio < PEACH_HTT_RX_RADIOS; radio++) {
		memset(msg, 0, sizeof(msg));
		peach_wr32(msg + 0u,
		    PEACH_HTT_H2T_RX_RING_SELECTION_CFG |
		    (((radio + 1u) & 0xffu) << 8) |
		    (PEACH_HTT_RING_RXDMA_HOST_BUF << 16) |
		    PEACH_HTT_RX_SEL_OFFSET_VALID |
		    PEACH_HTT_RX_SEL_RX_MON);
		peach_wr32(msg + 4u, buf_size & 0xffffu);
		peach_wr32(msg + 16u, PEACH_HTT_RX_SEL_CTRL_BAR);
		peach_wr32(msg + 20u,
		    PEACH_HTT_RX_SEL_DATA_MCAST |
		    PEACH_HTT_RX_SEL_DATA_UCAST |
		    PEACH_HTT_RX_SEL_DATA_NULL);
		peach_wr32(msg + 24u, PEACH_HTT_RX_SEL_TLVS);
		peach_wr32(msg + 28u,
		    (PEACH_RX_DESC_BYTES & 0xffffu) |
		    ((PEACH_RX_DESC_PKT_HDR & 0xffffu) << 16));
		peach_wr32(msg + 32u, (PEACH_RX_DESC_MPDU_START_TAG & 0xffffu) << 16);
		peach_wr32(msg + 36u, PEACH_RX_DESC_MSDU_END_TAG & 0xffffu);

		if (!peach_htc_send(c, (uint8_t)c->htt_ep, msg, sizeof(msg), 1000u))
			return false;
	}
	return true;
}

bool
peach_htt_refill_post(struct peach_ce_htc *c, struct peach_htt_rx *rx, uint32_t cookie)
{
	uint32_t tail, next, slot, iova;
	bool queued;

	if (!rx || !rx->ready || cookie + 1u >= rx->buf_count)
		return false;

	tail = rx->ring_announced[0]
	    ? peach_htt_slot_of(peach_load_ptr(rx->refill_tp), PEACH_HTT_RX_REFILL_ENTRIES,
	        PEACH_HTT_RX_BUF_ENTRY_WORDS)
	    : 0u;
	next = (rx->refill_ours + 1u) % PEACH_HTT_RX_REFILL_ENTRIES;
	if (next == tail)
		return false;

	/* Reject duplicate repost while cookie is still queued in refill ring */
	slot = rx->refill_slot[cookie];
	queued = (tail <= rx->refill_ours)
	    ? (tail <= slot && slot < rx->refill_ours)
	    : (slot >= tail || slot < rx->refill_ours);
	if (queued) {
		uint32_t info = peach_rd32(rx->refill_va + slot * PEACH_HTT_RX_BUF_ENTRY_WORDS * 4u + 4u);

		if (((info >> PEACH_HTT_RX_BUF_COOKIE_SHIFT) & PEACH_HTT_RX_BUF_COOKIE_MASK) == cookie)
			return false;
	}

	if (c)
		peach_dma_inval(&c->io, rx->buf_pool_va + (size_t)cookie * rx->buf_bytes, rx->buf_bytes);

	iova = rx->buf_pool_iova + cookie * rx->buf_bytes;
	peach_htt_put_buf(rx->refill_va + rx->refill_ours * PEACH_HTT_RX_BUF_ENTRY_WORDS * 4u,
	    iova, rx->rbm, cookie);
	rx->refill_slot[cookie] = (uint16_t)rx->refill_ours;
	rx->refill_ours = next;
	peach_dma_wmb();
	peach_store_ptr(rx->refill_hp, rx->refill_ours * PEACH_HTT_RX_BUF_ENTRY_WORDS);
	rx->refill_posted++;
	return true;
}

void
peach_htt_turn(struct peach_htt_rx *rx)
{
	uint32_t radio;

	if (!rx || !rx->ready)
		return;

	if (rx->ring_announced[0]) {
		rx->refill_taken = peach_htt_slot_of(peach_load_ptr(rx->refill_tp),
		    PEACH_HTT_RX_REFILL_ENTRIES, PEACH_HTT_RX_BUF_ENTRY_WORDS);
	}

	/* Recycle monitor status buffers consumed by firmware */
	for (radio = 0u; radio < PEACH_HTT_RX_RADIOS; radio++) {
		uint32_t tail, moved = 0u;

		if (!rx->ring_announced[4u + radio])
			continue;
		tail = peach_htt_slot_of(peach_load_ptr(rx->mon_tp[radio]),
		    PEACH_HTT_RX_MON_STATUS_ENTRIES, PEACH_HTT_RX_BUF_ENTRY_WORDS);
		while ((rx->mon_ours[radio] + 1u) % PEACH_HTT_RX_MON_STATUS_ENTRIES != tail) {
			uint32_t taken_slot = (rx->mon_ours[radio] + 1u) % PEACH_HTT_RX_MON_STATUS_ENTRIES;
			uint32_t buf_idx = rx->mon_slot_buf[radio][taken_slot];
			uint32_t iova = rx->mon_buf_iova +
			    (radio * PEACH_HTT_RX_MON_STATUS_ENTRIES +
			    (buf_idx % (PEACH_HTT_RX_MON_STATUS_ENTRIES - 1u))) * PEACH_HTT_RX_BUF_BYTES;
			uint32_t cookie = 0x80000u | (radio << 12) | buf_idx;

			peach_htt_put_buf(rx->mon_va[radio] + rx->mon_ours[radio] * PEACH_HTT_RX_BUF_ENTRY_WORDS * 4u,
			    iova, rx->rbm, cookie);
			rx->mon_slot_buf[radio][rx->mon_ours[radio]] = (uint16_t)buf_idx;
			rx->mon_ours[radio] = (rx->mon_ours[radio] + 1u) % PEACH_HTT_RX_MON_STATUS_ENTRIES;
			moved++;
			if (moved == PEACH_HTT_RX_MON_STATUS_ENTRIES)
				break;
		}
		if (moved) {
			peach_dma_wmb();
			peach_store_ptr(rx->mon_hp[radio], rx->mon_ours[radio] * PEACH_HTT_RX_BUF_ENTRY_WORDS);
			rx->status_recycled += moved;
		}
	}

	/* Drain error destination ring */
	if (rx->ring_announced[3]) {
		uint32_t head = peach_htt_slot_of(peach_load_ptr(rx->err_hp),
		    PEACH_HTT_RX_ERR_DST_ENTRIES, PEACH_HTT_RX_ERR_DST_ENTRY_WORDS);

		if (head != rx->err_ours) {
			rx->errors_seen += (head + PEACH_HTT_RX_ERR_DST_ENTRIES - rx->err_ours) %
			    PEACH_HTT_RX_ERR_DST_ENTRIES;
			rx->err_ours = head;
			peach_dma_mb();
			peach_store_ptr(rx->err_tp, rx->err_ours * PEACH_HTT_RX_ERR_DST_ENTRY_WORDS);
		}
	}
}

uint8_t *
peach_htt_rx_buf_va(const struct peach_htt_rx *rx, uint32_t cookie, uint32_t *iova_out)
{
	if (!rx || !rx->buf_pool_va || cookie >= rx->buf_count)
		return NULL;
	if (iova_out)
		*iova_out = rx->buf_pool_iova + cookie * rx->buf_bytes;
	return rx->buf_pool_va + (size_t)cookie * rx->buf_bytes;
}
