/*
 * SM8850 (OnePlus 15 / infiniti) read-only SOCCP PMIC GLINK fuel gauge driver.
 *
 * On SM8850, Qualcomm moved PMIC GLINK off ADSP onto SOCCP (remoteproc-soccp@a3380000,
 * SMEM host 19, IPCC client 13 signal 0, channel "PMIC_RTR_SOCCP_APPS"). XBL boots SOCCP
 * before UEFI runs; this driver NEVER loads, authenticates, or resets SOCCP.
 *
 * Boot arguments (default OFF until silicon verification passes):
 *   soccp_batt=0  disabled (default safe, zero overhead)
 *   soccp_batt=1  pure read-only dump of SMEM partition (0, 19) items 478/479/480, FIFO
 *                 cursors, recent RX frames, and SMP2P items 616/617 (ZERO writes!)
 *   soccp_batt=2  cursor-preserving GLINK attach to PMIC_RTR_SOCCP_APPS + read-only probe
 *                 dump of 0x30, 0x32, OPlus 0x10000, and 0x01/0x09 (does not override vbat)
 *   soccp_batt=3  live fuel-gauge polling into hakios_battery_report() with plug_watch and
 *                 automatic >30 s yield/fallback coordination with vbat.c
 *   soccp_batt_plug=MS       USB-online check interval between rounds in ms (default 500; 0 off)
 *   soccp_batt_invert_curr=N current sign convention: 1 = invert UEFI/OPlus (default), 0 = raw SBS
 *   soccp_batt_source=N      telemetry source: 0 = auto (0x30/0x32 + 0x10000), 1 = 0x30/0x32, 2 = 0x10000
 *
 * Hardware safety invariants:
 *   - Strictly read-only PMIC GLINK opcode whitelist (0x01, 0x09, 0x30, 0x32, 0x10000 ONLY);
 *     every outbound payload is checked by soccp_batt_payload_allowed() before TX.
 *   - NEVER pokes charger control registers or sends SET/VOOC opcodes (0x31, 0x33, 0x35, 0x48).
 *   - NEVER PAS-resets SOCCP or writes SMP2P.
 *   - NEVER reads IPCC_RECEIVED or clears IPCC_CLEAR_ON_RECV_RD: writes IPCC_SEND only.
 *   - NEVER blindly zeroes non-zero UEFI GLINK FIFO cursors.
 *   - NEVER sends GLINK_CLOSE on a live UEFI-owned PMIC_RTR_* channel while resident SMP UEFI
 *     GLinkDxe owns ipcc_0 on Core 0/1 (aborts attach safely with zero SMEM/IPCC writes).
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <vm/memory_types.h>

#include "kernel.h"
#include "board.h"
#include "cache.h"
#include "log.h"

HAKIOS_DEFINE_SAY(ml_get_interrupts_enabled())

#include "mmio.h"
#include "smem.h"
#include "smp2p.h"
#include "glink_queue.h"
#include "ipc.h"
#include "plug_watch_core.h"
#include "soccp_batt_core.h"

#define GLINK_INTENT_REUSE      1u
#define SOCCP_OUR_LCID          3u
#define SOCCP_POLL_SECONDS      5u
#define SOCCP_POLL_SLICE_MS     20u
#define SOCCP_STOP_TIMEOUT_MS   3000u
#define SOCCP_RPC_TIMEOUT_MS    1000u
#define SOCCP_MAX_RING_SCAN_SZ  65536u
#define SOCCP_MAX_OUR_INTENTS   24u
#define SOCCP_MAX_THEIR_INTENTS 64u
#define SOCCP_MAX_INTENT_SIZE   0x10000u
#define SOCCP_MAX_REPLY_BUF     1024u
#define SOCCP_ATTACH_TRACE_MAX  64u

struct soccp_rx_intent {
	uint32_t size;
	uint32_t fill;
	uint8_t *data;
	bool dropping;
};

struct soccp_tx_intent {
	uint32_t id;
	uint32_t size;
	bool there;
	bool in_use;
};

static struct {
	/* configuration */
	uint32_t mode;
	uint32_t plug_ms;
	uint32_t invert_curr;
	uint32_t source_mode;
	bool stop_requested;
	bool worker_started;
	bool worker_exited;

	/* mapped memory (ipcc_base is NEVER mapped in mode 1) */
	const volatile uint8_t *smem;
	uint32_t smem_size;
	vm_offset_t ipcc_base;

	/* GLINK SMEM items in partition (0, 19) */
	uint32_t desc_off;
	uint32_t ours_off, ours_size;
	uint32_t theirs_off, theirs_size;
	bool up, broken;
	uint32_t features;
	bool version_agreed;
	bool attach_trace;
	uint32_t attach_rx_frames;

	/* single channel: discovered PMIC_RTR_* (default PMIC_RTR_SOCCP_APPS) */
	char chan_name[SOCCP_RING_CH_NAME_MAX];
	bool discovered_name;
	uint32_t ours_cid;
	uint32_t theirs_cid;
	bool asked_open, acked_open, chan_open;
	bool req_answered, req_granted;
	struct soccp_tx_intent their_intents[SOCCP_MAX_THEIR_INTENTS];
	struct soccp_rx_intent our_intents[SOCCP_MAX_OUR_INTENTS];
	uint32_t our_intent_count;
	uint32_t notices;

	/* ring-history scan scratch (owned exclusively by soccp_batt_thread) */
	struct soccp_ring_channel scan_tx[SOCCP_RING_MAX_CHANNELS];
	struct soccp_ring_channel scan_rx[SOCCP_RING_MAX_CHANNELS];

	/* synchronous RPC reply slot (single polling thread owns TX & RX pump) */
	bool reply_ready;
	uint32_t reply_len;
	uint8_t reply_buf[SOCCP_MAX_REPLY_BUF];

	/* freshness state shared atomically with vbat.c */
	bool reported;
	uint64_t last_report_ms;
} soccp;

static uint64_t
soccp_now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

static inline bool
soccp_stop_requested(void)
{
	return __atomic_load_n(&soccp.stop_requested, __ATOMIC_ACQUIRE);
}

static void
soccp_sleep_ms(unsigned ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* ---- Freshness export for drivers/board/vbat.c ------------------------------------------------ */

bool
hakios_soccp_batt_active(void)
{
	struct soccp_batt_freshness f;

	f.reported = __atomic_load_n(&soccp.reported, __ATOMIC_ACQUIRE);
	if (!f.reported) {
		return false;
	}
	f.last_report_ms = __atomic_load_n(&soccp.last_report_ms, __ATOMIC_RELAXED);
	return soccp_batt_freshness_is_live(&f, soccp_now_ms());
}

static void
soccp_record_live_report(void)
{
	__atomic_store_n(&soccp.last_report_ms, soccp_now_ms(), __ATOMIC_RELAXED);
	__atomic_store_n(&soccp.reported, true, __ATOMIC_RELEASE);
}

/* ---- SMEM & IPCC primitives (IPCC_SEND ONLY, never IPCC_RECEIVED / CLEAR_ON_RECV_RD) ---------- */

static bool
soccp_map_smem(void)
{
	const struct hakios_board *b = hakios_board();

	if (soccp.smem != NULL) {
		return true;
	}
	if (b == NULL || b->ipc.smem == 0 || b->ipc.smem_size == 0) {
		say("soccp_batt: SoC ipc { } has no SMEM address/size\n");
		return false;
	}
	soccp.smem = (const volatile uint8_t *)ml_io_map_unmappable(b->ipc.smem, b->ipc.smem_size, VM_WIMG_WCOMB);
	if (soccp.smem == NULL) {
		say("soccp_batt: failed to map SMEM %#x (%#x bytes)\n", b->ipc.smem, b->ipc.smem_size);
		return false;
	}
	soccp.smem_size = b->ipc.smem_size;
	return true;
}

static bool
soccp_map_ipcc(void)
{
	const struct hakios_board *b = hakios_board();

	if (soccp.mode < 2u) {
		return false;                   /* mode 1 is strictly read-only: never map IPCC */
	}
	if (soccp.ipcc_base != 0) {
		return true;
	}
	if (b == NULL || b->ipc.ipcc == 0) {
		say("soccp_batt: SoC ipc { } has no IPCC address\n");
		return false;
	}
	soccp.ipcc_base = ml_io_map(b->ipc.ipcc, 0x1000);
	if (soccp.ipcc_base == 0) {
		say("soccp_batt: failed to map IPCC %#x\n", b->ipc.ipcc);
		return false;
	}
	return true;
}

static inline void
soccp_ring_glink(void)
{
	/*
	 * SAFETY: NEVER touch IPCC_CONFIG, IPCC_ENABLE, IPCC_RECEIVED, or IPCC_CLEAR!
	 * Core 0 (UEFI) owns ipcc_0 with CLEAR_ON_RECV_RD set. Only outbound IPCC_SEND is written.
	 */
	if (soccp.mode >= 2u && soccp.ipcc_base != 0) {
		wr(soccp.ipcc_base + IPCC_SEND, (SOCCP_IPCC_CLIENT << 16) | SOCCP_IPCC_SIGNAL_GLINK);
	}
}

static uint32_t
soccp_smem_word(uint32_t off)
{
	uint32_t v = 0;
	struct hakios_smem area = { soccp.smem, soccp.smem_size };

	(void)hakios_smem_peek(&area, off, &v, sizeof(v));
	return v;
}

static void
soccp_smem_poke(uint32_t off, uint32_t val)
{
	if (soccp.mode < 2u || soccp.smem == NULL || off + 4u > soccp.smem_size) {
		return;
	}
	wr((vm_offset_t)(uintptr_t)soccp.smem + off, val);
}

static const char *
glink_cmd_name(unsigned cmd)
{
	static const char *const names[] = {
		"version", "version-ack", "open", "close", "open-ack", "intent", "done",
		"intent-req", "intent-req-ack", "data", "10", "close-ack", "data-more",
		"read-notify", "done-reuse", "signals"
	};

	return cmd < sizeof(names) / sizeof(names[0]) ? names[cmd] : "?";
}

static void
soccp_printable(char *dst, size_t dst_len, const char *src, size_t src_len)
{
	size_t n = src_len < dst_len - 1 ? src_len : dst_len - 1;
	size_t i;

	for (i = 0; i < n && src[i] != '\0'; i++) {
		unsigned char c = (unsigned char)src[i];
		dst[i] = (c >= 0x20u && c <= 0x7eu) ? (char)c : '?';
	}
	dst[i] = '\0';
}

/* ---- Stage 1 (soccp_batt=1): Pure Read-Only SMEM / GLINK / SMP2P Forensic Dump ---------------- */

static bool
soccp_find_items(struct soccp_glink_cursors *cur_out)
{
	struct hakios_smem area = { soccp.smem, soccp.smem_size };
	uint32_t desc_size = 0;

	soccp.desc_off = hakios_smem_item(&area, SOCCP_SMEM_HOST_APPS, SOCCP_SMEM_HOST_SOCCP,
	    SOCCP_SMEM_ITEM_GLINK_DESC, &desc_size);
	if (soccp.desc_off == 0 || desc_size != GLINK_DESCRIPTOR_SIZE) {
		say("soccp_batt: GLINK descriptor item %u not found in SMEM partition (0, 19) (off=%#x size=%u)\n",
		    SOCCP_SMEM_ITEM_GLINK_DESC, soccp.desc_off, desc_size);
		return false;
	}
	soccp.ours_off = hakios_smem_item(&area, SOCCP_SMEM_HOST_APPS, SOCCP_SMEM_HOST_SOCCP,
	    SOCCP_SMEM_ITEM_GLINK_TX, &soccp.ours_size);
	soccp.theirs_off = hakios_smem_item(&area, SOCCP_SMEM_HOST_APPS, SOCCP_SMEM_HOST_SOCCP,
	    SOCCP_SMEM_ITEM_GLINK_RX, &soccp.theirs_size);
	if (soccp.ours_off == 0 || soccp.theirs_off == 0 ||
	    !glink_queues_usable(soccp.ours_size, soccp.theirs_size)) {
		say("soccp_batt: GLINK FIFOs unusable (tx off=%#x sz=%u, rx off=%#x sz=%u)\n",
		    soccp.ours_off, soccp.ours_size, soccp.theirs_off, soccp.theirs_size);
		return false;
	}
	if (cur_out != NULL) {
		cur_out->our_tail = soccp_smem_word(soccp.desc_off + GLINK_OUR_TAIL);
		cur_out->our_head = soccp_smem_word(soccp.desc_off + GLINK_OUR_HEAD);
		cur_out->their_tail = soccp_smem_word(soccp.desc_off + GLINK_THEIR_TAIL);
		cur_out->their_head = soccp_smem_word(soccp.desc_off + GLINK_THEIR_HEAD);
		cur_out->ours_size = soccp.ours_size;
		cur_out->theirs_size = soccp.theirs_size;
	}
	return true;
}

static void
soccp_dump_smp2p_ro(uint32_t item_id, const char *label)
{
	struct hakios_smem area = { soccp.smem, soccp.smem_size };
	struct smp2p words;
	uint32_t size = 0, off;
	char line[256];
	int at = 0;

	off = hakios_smem_item(&area, SOCCP_SMEM_HOST_APPS, SOCCP_SMEM_HOST_SOCCP, item_id, &size);
	if (off == 0 || size < sizeof(words) || !hakios_smem_peek(&area, off, &words, sizeof(words))) {
		say("soccp_batt: SMP2P %s (item %u): absent (off=%#x sz=%u)\n", label, item_id, off, size);
		return;
	}
	if (words.magic != SMP2P_MAGIC) {
		say("soccp_batt: SMP2P %s (item %u): bad magic %#x\n", label, item_id, words.magic);
		return;
	}
	line[0] = '\0';
	for (unsigned i = 0; i < words.valid && i < 16u && at < (int)sizeof(line) - 36; i++) {
		char name[17];
		soccp_printable(name, sizeof(name), words.entry[i].name, sizeof(words.entry[i].name));
		at += snprintf(line + at, sizeof(line) - (size_t)at, " %s=%#x", name, words.entry[i].value);
	}
	say("soccp_batt: SMP2P %s (item %u): v%u feat=%#x %u->%u flags=%#x (%u/%u):%s\n",
	    label, item_id, words.version & 0xffu, words.version >> 8,
	    words.local, words.remote, words.flags, words.valid, words.total, line);
}

static bool
soccp_scan_single_ring_ro(uint32_t smem_off, uint32_t ring_size, uint32_t tail, uint32_t head,
    bool is_tx, struct soccp_ring_channel *out, size_t max_out, size_t *out_count,
    struct soccp_ring_scan_info *info_out)
{
	struct hakios_smem area = { soccp.smem, soccp.smem_size };
	uint32_t scan_size = ring_size <= SOCCP_MAX_RING_SCAN_SZ ? ring_size : SOCCP_MAX_RING_SCAN_SZ;
	uint8_t *copy;
	bool ok = false;

	*out_count = 0u;
	scan_size &= ~7u;
	soccp_ring_scan_info_init(info_out, ring_size, scan_size, tail, head);
	if (ring_size < 8u || (ring_size & 7u) != 0u || scan_size < 8u ||
	    tail >= ring_size || head >= ring_size || (tail & 7u) != 0u || (head & 7u) != 0u) {
		return false;
	}
	copy = kalloc_data(scan_size, Z_WAITOK);
	if (copy == NULL) {
		say("soccp_batt: ring-history scan OOM (%u B)\n", scan_size);
		return false;
	}
	if (hakios_smem_peek(&area, smem_off, copy, scan_size)) {
		ok = soccp_scan_glink_ring_ex(copy, scan_size, ring_size, tail, head, is_tx,
		    out, max_out, out_count, info_out);
		/*
		 * If the FIFO is larger than our 64 KiB scan buffer and has unread frames whose tail
		 * lies outside [0..scan_size), copy the wrapped unread interval [tail..head) safely
		 * in two bounded peeks for forensic channel discovery (history_truncated remains true).
		 */
		if (ok && ring_size > scan_size && info_out != NULL &&
		    info_out->unread_bytes > 0u && info_out->unread_bytes <= scan_size) {
			uint32_t unread = info_out->unread_bytes;
			uint32_t first = ring_size - tail;
			if (first > unread) {
				first = unread;
			}
			uint32_t second = unread - first;
			if (hakios_smem_peek(&area, smem_off + tail, copy, first) &&
			    (second == 0u || hakios_smem_peek(&area, smem_off, copy + first, second))) {
				uint32_t intent_seq = 0u;
				info_out->unread_complete = soccp_scan_glink_ring_interval(copy, scan_size, 0u,
				    unread, is_tx, out, max_out, out_count, &intent_seq, NULL);
			}
		}
	}
	kfree_data(copy, scan_size);
	return ok;
}

static void
soccp_scan_rings_ro(const struct soccp_glink_cursors *cur, size_t *tx_count_out, size_t *rx_count_out,
    struct soccp_ring_scan_info *tx_info_out, struct soccp_ring_scan_info *rx_info_out)
{
	size_t tx_n = 0u, rx_n = 0u;

	(void)soccp_scan_single_ring_ro(soccp.ours_off, cur->ours_size, cur->our_tail, cur->our_head,
	    true, soccp.scan_tx, SOCCP_RING_MAX_CHANNELS, &tx_n, tx_info_out);
	(void)soccp_scan_single_ring_ro(soccp.theirs_off, cur->theirs_size, cur->their_tail, cur->their_head,
	    false, soccp.scan_rx, SOCCP_RING_MAX_CHANNELS, &rx_n, rx_info_out);
	*tx_count_out = tx_n;
	*rx_count_out = rx_n;
}

static void
soccp_log_pmic_samples(const char *dir, const struct soccp_ring_channel *ch)
{
	if (ch == NULL || ch->sample_count == 0u || !soccp_is_pmic_rtr_name(ch->name)) {
		return;
	}
	for (uint32_t s = 0u; s < ch->sample_count && s < SOCCP_RING_DATA_HDR_SAMPLES; s++) {
		const uint8_t *h = ch->sample_hdrs[s];
		uint32_t owner = soccp_get_le32(h + 0u);
		uint32_t type = soccp_get_le32(h + 4u);
		uint32_t opcode = soccp_get_le32(h + 8u);
		uint32_t w3 = soccp_get_le32(h + 12u);
		say("soccp_batt:   %s \"%s\" data[%u] (%uB): owner=%#x type=%#x opcode=%#x w3=%#x\n",
		    dir, ch->name, s, ch->sample_lens[s], owner, type, opcode, w3);
	}
}

static void
soccp_dump_ring_history_ro(const struct soccp_glink_cursors *cur)
{
	size_t tx_count = 0u, rx_count = 0u;
	struct soccp_ring_scan_info tx_info, rx_info;
	bool rx_seen[SOCCP_RING_MAX_CHANNELS];
	struct soccp_pmic_rtr_match match;

	bzero(rx_seen, sizeof(rx_seen));
	soccp_scan_rings_ro(cur, &tx_count, &rx_count, &tx_info, &rx_info);
	say("soccp_batt: ring-history scan: TX [%#x..%#x)/%#x -> %zu chan(s) (wrap=%u trunc=%u), "
	    "RX [%#x..%#x)/%#x -> %zu chan(s) (wrap=%u trunc=%u)\n",
	    cur->our_tail, cur->our_head, cur->ours_size, tx_count,
	    tx_info.wrapped ? 1u : 0u, tx_info.history_truncated ? 1u : 0u,
	    cur->their_tail, cur->their_head, cur->theirs_size, rx_count,
	    rx_info.wrapped ? 1u : 0u, rx_info.history_truncated ? 1u : 0u);

	for (size_t i = 0u; i < tx_count; i++) {
		const struct soccp_ring_channel *tx = &soccp.scan_tx[i];
		const struct soccp_ring_channel *rx = NULL;
		if (tx->name[0] != '\0') {
			for (size_t j = 0u; j < rx_count; j++) {
				if (!rx_seen[j] && soccp_str_eq(soccp.scan_rx[j].name, tx->name)) {
					rx = &soccp.scan_rx[j];
					rx_seen[j] = true;
					break;
				}
			}
		}
		say("soccp_batt:   ch \"%s\": tx_lcid=%u(%s) rx_rcid=%u(%s) tx_data=%u rx_data=%u tx_intents=%u rx_intents=%u (unused_rx=%u/%uB)\n",
		    tx->name[0] != '\0' ? tx->name : "<unnamed>",
		    tx->cid, tx->ever_opened ? (tx->open ? "open" : "closed") : "unseen",
		    rx != NULL ? rx->cid : 0u,
		    rx != NULL ? (rx->ever_opened ? (rx->open ? "open" : "closed") : "unseen") : "none",
		    tx->data_count, rx != NULL ? rx->data_count : 0u,
		    tx->rx_intent_count, rx != NULL ? rx->rx_intent_count : 0u,
		    rx != NULL ? rx->unused_intent_liid : 0u, rx != NULL ? rx->unused_intent_size : 0u);
		soccp_log_pmic_samples("TX", tx);
		soccp_log_pmic_samples("RX", rx);
	}
	for (size_t j = 0u; j < rx_count; j++) {
		if (rx_seen[j]) {
			continue;
		}
		const struct soccp_ring_channel *rx = &soccp.scan_rx[j];
		say("soccp_batt:   ch \"%s\": tx_lcid=0(none) rx_rcid=%u(%s) tx_data=0 rx_data=%u tx_intents=0 rx_intents=%u (unused_rx=%u/%uB)\n",
		    rx->name[0] != '\0' ? rx->name : "<unnamed>",
		    rx->cid, rx->ever_opened ? (rx->open ? "open" : "closed") : "unseen",
		    rx->data_count, rx->rx_intent_count, rx->unused_intent_liid, rx->unused_intent_size);
		soccp_log_pmic_samples("RX", rx);
	}

	if (soccp_find_pmic_rtr_channel(soccp.scan_tx, tx_count, soccp.scan_rx, rx_count, &match)) {
		say("soccp_batt: discovered UEFI channel \"%s\" lcid=%u rcid=%u unused_rx_intent=%u(%uB) tx_data=%u rx_data=%u\n",
		    match.name, match.uefi_lcid, match.uefi_rcid,
		    match.unused_rx_intent_liid, match.unused_rx_intent_size,
		    match.tx_data_count, match.rx_data_count);
	} else {
		say("soccp_batt: no open PMIC_RTR_* channel found in SMEM ring history\n");
	}
}

static void
soccp_stage1_dump_ro(void)
{
	struct hakios_smem area = { soccp.smem, soccp.smem_size };
	struct smem_item items[64];
	struct soccp_glink_cursors cur;
	struct soccp_attach_state plan;
	uint32_t cacheline = 0, psize = 0;
	uint32_t part = hakios_smem_partition(&area, SOCCP_SMEM_HOST_APPS, SOCCP_SMEM_HOST_SOCCP, &cacheline, &psize);

	say("soccp_batt: stage 1 (PURE READ-ONLY dump, ZERO SMEM/IPCC writes)\n");
	if (part == 0) {
		say("soccp_batt: SMEM partition (0, 19) not present on this board\n");
		return;
	}
	unsigned count = hakios_smem_items(&area, part, cacheline, items, 64u);
	say("soccp_batt: SMEM partition (0, 19) at off %#x size %#x cacheline %u: %u item(s)\n",
	    part, psize, cacheline, count);
	for (unsigned i = 0; i < count && i < 64u; ) {
		char line[256];
		int at = 0;
		for (unsigned n = 0; n < 8u && i < count && i < 64u; n++, i++) {
			at += snprintf(line + at, sizeof(line) - (size_t)at, " %u(%uB)", items[i].item, items[i].size);
		}
		say("soccp_batt:   items:%s\n", line);
	}
	soccp_dump_smp2p_ro(SOCCP_SMEM_ITEM_SMP2P_IN, "in(SOCCP->APPS)");
	soccp_dump_smp2p_ro(SOCCP_SMEM_ITEM_SMP2P_OUT, "out(APPS->SOCCP)");

	if (!soccp_find_items(&cur)) {
		return;
	}
	bool ok = soccp_attach_plan(&cur, &plan);
	say("soccp_batt: GLINK desc=%#x tx=%#x(%uB) rx=%#x(%uB) cursors: OUR_TAIL=%#x OUR_HEAD=%#x THEIR_TAIL=%#x THEIR_HEAD=%#x\n",
	    soccp.desc_off, soccp.ours_off, cur.ours_size, soccp.theirs_off, cur.theirs_size,
	    cur.our_tail, cur.our_head, cur.their_tail, cur.their_head);
	say("soccp_batt: attach plan: valid=%u mode=%s tx_pending=%u rx_unread=%u\n",
	    ok ? 1u : 0u,
	    plan.mode == SOCCP_ATTACH_FRESH ? "FRESH" : plan.mode == SOCCP_ATTACH_ADOPT ? "ADOPT(preserve cursors)" : "INVALID",
	    plan.tx_pending, plan.rx_unread);

	/* Pure read-only ring-history scan of BOTH TX [0..OUR_HEAD) and RX [0..THEIR_HEAD) */
	if (ok) {
		soccp_dump_ring_history_ro(&cur);
	}

	/* Peek up to 16 unread RX frames read-only without moving THEIR_TAIL */
	if (ok && plan.rx_unread >= sizeof(struct glink_message)) {
		uint32_t pos = 0, frames = 0;
		while (pos + sizeof(struct glink_message) <= plan.rx_unread && frames < 16u) {
			struct glink_message m;
			uint32_t piece = 0;
			uint64_t flen;

			glink_queue_peek(soccp.smem + soccp.theirs_off, soccp.theirs_size, cur.their_tail, pos, &m, sizeof(m));
			if (m.command == GLINK_DATA || m.command == GLINK_DATA_MORE) {
				uint32_t words[2] = { 0, 0 };
				if (pos + 16u > plan.rx_unread) {
					break;
				}
				glink_queue_peek(soccp.smem + soccp.theirs_off, soccp.theirs_size, cur.their_tail, pos + 8u, words, 8u);
				piece = words[0];
			}
			flen = glink_message_length(&m, piece);
			if (flen > soccp.theirs_size - 8u || pos + flen > plan.rx_unread) {
				say("soccp_batt:   rx[%u]: cmd=%u(%s) p1=%u p2=%#x len=%llu (truncated/invalid)\n",
				    frames, m.command, glink_cmd_name(m.command), m.param1, m.param2, (unsigned long long)flen);
				break;
			}
			if (m.command == GLINK_OPEN) {
				char ch[33];
				char raw[33];
				uint32_t nlen = m.param2 < 32u ? m.param2 : 32u;
				bzero(raw, sizeof(raw));
				glink_queue_peek(soccp.smem + soccp.theirs_off, soccp.theirs_size, cur.their_tail, pos + 8u, raw, nlen);
				soccp_printable(ch, sizeof(ch), raw, nlen);
				say("soccp_batt:   rx[%u]: OPEN cid=%u name=\"%s\"\n", frames, m.param1, ch);
			} else {
				say("soccp_batt:   rx[%u]: %s p1=%u p2=%#x (%llu B)\n",
				    frames, glink_cmd_name(m.command), m.param1, m.param2, (unsigned long long)flen);
			}
			pos += (uint32_t)flen;
			frames++;
		}
	}
}

/* ---- GLINK-SMEM Engine (Modes 2 & 3, Cursor-Preserving) --------------------------------------- */

static uint32_t
glink_waiting(void)
{
	uint32_t unread = glink_queue_unread(soccp_smem_word(soccp.desc_off + GLINK_THEIR_HEAD),
	    soccp_smem_word(soccp.desc_off + GLINK_THEIR_TAIL), soccp.theirs_size);

	hakios_barrier();
	return unread;
}

static void
glink_peek(void *to, uint32_t offset, uint32_t count)
{
	glink_queue_peek(soccp.smem + soccp.theirs_off, soccp.theirs_size,
	    soccp_smem_word(soccp.desc_off + GLINK_THEIR_TAIL), offset, to, count);
}

static void
glink_advance(uint32_t count)
{
	uint32_t cur_tail = soccp_smem_word(soccp.desc_off + GLINK_THEIR_TAIL);

	hakios_barrier();
	soccp_smem_poke(soccp.desc_off + GLINK_THEIR_TAIL, glink_queue_after(cur_tail, count, soccp.theirs_size));
	hakios_barrier();
}

static uint32_t
glink_room(void)
{
	return glink_queue_room(soccp_smem_word(soccp.desc_off + GLINK_OUR_HEAD),
	    soccp_smem_word(soccp.desc_off + GLINK_OUR_TAIL), soccp.ours_size);
}

static bool
glink_put(const void *first, uint32_t first_len, const void *second, uint32_t second_len)
{
	volatile uint8_t *queue = (volatile uint8_t *)(uintptr_t)soccp.smem + soccp.ours_off;
	uint32_t head = soccp_smem_word(soccp.desc_off + GLINK_OUR_HEAD);
	uint32_t total = first_len + second_len;
	uint32_t padded = (total + 7u) & ~7u;

	if (!soccp.up || soccp.mode < 2u || glink_room() < padded) {
		return false;
	}
	(void)glink_queue_put(queue, soccp.ours_size, head, first, first_len, second, second_len);
	hakios_barrier();
	soccp_smem_poke(soccp.desc_off + GLINK_OUR_HEAD, glink_queue_after(head, padded, soccp.ours_size));
	hakios_barrier();
	soccp_ring_glink();
	return true;
}

static void
glink_say(unsigned command, uint32_t param1, uint32_t param2, const void *more, uint32_t more_len)
{
	struct glink_message m = { .command = (uint16_t)command, .param1 = (uint16_t)param1, .param2 = param2 };

	if (!glink_put(&m, sizeof(m), more, more_len)) {
		say("soccp_batt: glink TX full dropping %s %u %#x\n", glink_cmd_name(command), param1, param2);
	}
}

static bool
glink_offer(uint32_t size)
{
	uint32_t idx = soccp.our_intent_count;
	uint32_t words[2];

	if (idx >= SOCCP_MAX_OUR_INTENTS || size == 0u || size > SOCCP_MAX_INTENT_SIZE) {
		return false;
	}
	if (soccp.our_intents[idx].data != NULL && soccp.our_intents[idx].size != size) {
		kfree_data(soccp.our_intents[idx].data, soccp.our_intents[idx].size);
		soccp.our_intents[idx].data = NULL;
	}
	if (soccp.our_intents[idx].data == NULL) {
		soccp.our_intents[idx].data = kalloc_data(size, Z_WAITOK | Z_ZERO);
	}
	if (soccp.our_intents[idx].data == NULL) {
		return false;
	}
	soccp.our_intents[idx].size = size;
	soccp.our_intents[idx].fill = 0u;
	soccp.our_intents[idx].dropping = false;
	soccp.our_intent_count++;
	words[0] = size;
	words[1] = soccp.our_intent_count;
	glink_say(GLINK_INTENT, soccp.ours_cid, 1u, words, sizeof(words));
	return true;
}

static void
soccp_handle_pmic_data(const uint8_t *data, uint32_t len)
{
	uint32_t owner, type, opcode;

	if (len < 12u) {
		return;
	}
	owner = soccp_get_le32(data + 0);
	type = soccp_get_le32(data + 4);
	opcode = soccp_get_le32(data + 8);
	if (owner != SOCCP_BATTMGR_OWNER) {
		return;
	}
	if (type == SOCCP_BATTMGR_TYPE_NOTIFY) {
		if (soccp.notices++ < 4u) {
			say("soccp_batt: pmic notice opcode=%#x (%u B)\n", opcode, len);
		}
		return;
	}
	if (len <= SOCCP_MAX_REPLY_BUF) {
		memcpy(soccp.reply_buf, data, len);
		soccp.reply_len = len;
		soccp.reply_ready = true;
	}
}

static void
glink_pump(void)
{
	struct glink_message m;
	uint32_t words[2];
	char name[33], clean[33];

	while (soccp.up && !soccp.broken) {
		uint32_t waiting = glink_waiting(), piece = 0u, length;
		uint64_t whole;

		if (waiting < sizeof(m)) {
			return;
		}
		glink_peek(&m, 0u, sizeof(m));
		if (m.command == GLINK_DATA || m.command == GLINK_DATA_MORE) {
			if (waiting < 16u) {
				return;
			}
			glink_peek(words, 8u, 8u);
			piece = words[0];
		}
		whole = glink_message_length(&m, piece);
		length = whole > UINT32_MAX ? UINT32_MAX : (uint32_t)whole;
		if (whole > soccp.theirs_size - 8u) {
			say("soccp_batt: corrupt GLINK frame (%llu B, cmd=%u): halting RX\n",
			    (unsigned long long)whole, m.command);
			soccp.broken = true;
			return;
		}
		if (waiting < length) {
			return;
		}
		if (soccp.attach_trace) {
			uint32_t seq = soccp.attach_rx_frames++;
			if (seq < SOCCP_ATTACH_TRACE_MAX) {
				if (m.command == GLINK_OPEN) {
					bzero(name, sizeof(name));
					glink_peek(name, sizeof(m), m.param2 < sizeof(name) - 1 ? m.param2 : sizeof(name) - 1);
					soccp_printable(clean, sizeof(clean), name, sizeof(name));
					say("soccp_batt:   attach rx[%u]: cmd=%u(%s) p1=%u p2=%#x len=%u name=\"%s\"\n",
					    seq, m.command, glink_cmd_name(m.command), m.param1, m.param2, length, clean);
				} else {
					say("soccp_batt:   attach rx[%u]: cmd=%u(%s) p1=%u p2=%#x len=%u\n",
					    seq, m.command, glink_cmd_name(m.command), m.param1, m.param2, length);
				}
			}
		}
		switch (m.command) {
		case GLINK_VERSION:
			if (m.param1 == GLINK_VERSION_1) {
				soccp.features &= m.param2;
			}
			glink_advance(length);
			glink_say(GLINK_VERSION_ACK, GLINK_VERSION_1, soccp.features, NULL, 0u);
			break;
		case GLINK_VERSION_ACK:
			glink_advance(length);
			if (m.param1 == GLINK_VERSION_1 && m.param2 == soccp.features) {
				soccp.version_agreed = true;
			} else if (m.param1 != 0u) {
				soccp.features &= m.param2;
				glink_say(GLINK_VERSION, GLINK_VERSION_1, soccp.features, NULL, 0u);
			}
			break;
		case GLINK_OPEN:
			bzero(name, sizeof(name));
			glink_peek(name, sizeof(m), m.param2 < sizeof(name) - 1 ? m.param2 : sizeof(name) - 1);
			glink_advance(length);
			if (strcmp(name, soccp.chan_name) != 0 &&
			    (soccp.discovered_name || !soccp_is_pmic_rtr_name(name))) {
				soccp_printable(clean, sizeof(clean), name, sizeof(name));
				say("soccp_batt: ignoring SOCCP channel \"%s\" (rcid=%u)\n", clean, m.param1);
				break;
			}
			if (!soccp.discovered_name && soccp_is_pmic_rtr_name(name)) {
				strlcpy(soccp.chan_name, name, sizeof(soccp.chan_name));
			}
			soccp.theirs_cid = m.param1;
			say("soccp_batt: SOCCP opened \"%s\" (rcid=%u); replying OPEN_ACK%s\n",
			    soccp.chan_name, soccp.theirs_cid,
			    !soccp.asked_open ? " + OPEN" : "");
			glink_say(GLINK_OPEN_ACK, soccp.theirs_cid, 0u, NULL, 0u);
			if (!soccp.asked_open) {
				uint32_t nlen = (uint32_t)strlen(soccp.chan_name) + 1u;
				bzero(name, sizeof(name));
				strlcpy(name, soccp.chan_name, sizeof(name));
				glink_say(GLINK_OPEN, soccp.ours_cid, nlen, name, (nlen + 7u) & ~7u);
				soccp.asked_open = true;
			}
			break;
		case GLINK_OPEN_ACK:
			glink_advance(length);
			if (m.param1 == soccp.ours_cid) {
				soccp.acked_open = true;
			}
			break;
		case GLINK_INTENT:
			if (soccp.theirs_cid != 0u && m.param1 == soccp.theirs_cid) {
				for (uint32_t i = 0; i < m.param2; i++) {
					int existing = -1, free_slot = -1;
					glink_peek(words, 8u + 8u * i, 8u);
					for (unsigned n = 0; n < SOCCP_MAX_THEIR_INTENTS; n++) {
						if (soccp.their_intents[n].there && soccp.their_intents[n].id == words[1]) {
							existing = (int)n;
							break;
						}
						if (!soccp.their_intents[n].there && free_slot < 0) {
							free_slot = (int)n;
						}
					}
					if (existing >= 0) {
						if (!soccp.their_intents[existing].in_use) {
							soccp.their_intents[existing].size = words[0];
						}
					} else if (free_slot >= 0) {
						soccp.their_intents[free_slot].there = true;
						soccp.their_intents[free_slot].in_use = false;
						soccp.their_intents[free_slot].size = words[0];
						soccp.their_intents[free_slot].id = words[1];
					}
				}
			}
			glink_advance(length);
			break;
		case GLINK_DONE:
		case GLINK_DONE_REUSE:
			if (soccp.theirs_cid != 0u && m.param1 == soccp.theirs_cid) {
				for (unsigned n = 0; n < SOCCP_MAX_THEIR_INTENTS; n++) {
					if (soccp.their_intents[n].there && soccp.their_intents[n].id == m.param2) {
						soccp.their_intents[n].in_use = false;
						soccp.their_intents[n].there = (m.command == GLINK_DONE_REUSE);
					}
				}
			}
			glink_advance(length);
			break;
		case GLINK_INTENT_REQUEST:
			glink_advance(length);
			if (soccp.theirs_cid != 0u && m.param1 == soccp.theirs_cid) {
				bool granted = glink_offer(m.param2);
				glink_say(GLINK_INTENT_REQUEST_ACK, soccp.ours_cid, granted ? 1u : 0u, NULL, 0u);
			}
			break;
		case GLINK_INTENT_REQUEST_ACK:
			glink_advance(length);
			if (soccp.theirs_cid != 0u && m.param1 == soccp.theirs_cid) {
				soccp.req_answered = true;
				soccp.req_granted = (m.param2 != 0u);
			}
			break;
		case GLINK_DATA:
		case GLINK_DATA_MORE: {
			uint32_t iid = m.param2 - 1u;
			if (soccp.theirs_cid == 0u || m.param1 != soccp.theirs_cid || iid >= soccp.our_intent_count) {
				glink_advance(length);
				break;
			}
			struct soccp_rx_intent *rx = &soccp.our_intents[iid];
			if (rx->dropping || words[0] > rx->size - rx->fill) {
				rx->dropping = (words[1] != 0u);
				rx->fill = 0u;
				glink_advance(length);
				if (words[1] == 0u) {
					glink_say(GLINK_DONE_REUSE, soccp.ours_cid, m.param2, NULL, 0u);
				}
				break;
			}
			glink_peek(rx->data + rx->fill, 16u, words[0]);
			rx->fill += words[0];
			glink_advance(length);
			if (words[1] == 0u) {
				soccp_handle_pmic_data(rx->data, rx->fill);
				rx->fill = 0u;
				glink_say(GLINK_DONE_REUSE, soccp.ours_cid, m.param2, NULL, 0u);
			}
			break;
		}
		case GLINK_READ_NOTIFY:
			glink_advance(length);
			soccp_ring_glink();
			break;
		case GLINK_CLOSE:
			glink_advance(length);
			if (soccp.theirs_cid != 0u && m.param1 == soccp.theirs_cid) {
				glink_say(GLINK_CLOSE_ACK, m.param1, 0u, NULL, 0u);
				say("soccp_batt: SOCCP closed \"%s\" (rcid=%u)\n", soccp.chan_name, m.param1);
				if (soccp.asked_open) {
					glink_say(GLINK_CLOSE, soccp.ours_cid, 0u, NULL, 0u);
				}
				soccp.chan_open = false;
				soccp.theirs_cid = 0u;
				soccp.asked_open = soccp.acked_open = false;
				bzero(soccp.their_intents, sizeof(soccp.their_intents));
				soccp.our_intent_count = 0u;
			}
			break;
		case GLINK_CLOSE_ACK:
			glink_advance(length);
			break;
		case GLINK_SIGNALS:
			glink_advance(length);
			break;
		default:
			say("soccp_batt: unknown GLINK cmd %u (%u, %#x): halting RX\n", m.command, m.param1, m.param2);
			soccp.broken = true;
			return;
		}

		if (soccp.theirs_cid != 0u && soccp.acked_open && !soccp.chan_open) {
			static const struct { uint32_t size, count; } offers[3] = {
				{ 0x200u, 6u }, { 0x600u, 4u }, { 0x1000u, 2u },
			};
			soccp.chan_open = true;
			say("soccp_batt: \"%s\" OPEN both ways (lcid=%u rcid=%u); offering RX intents\n",
			    soccp.chan_name, soccp.ours_cid, soccp.theirs_cid);
			for (unsigned i = 0; i < 3u; i++) {
				for (unsigned n = 0; n < offers[i].count; n++) {
					(void)glink_offer(offers[i].size);
				}
			}
		}
	}
}

/*
 * Strictly read-only outbound PMIC GLINK send.
 * HARD-ENFORCES soccp_batt_payload_allowed() before touching the TX FIFO!
 */
static int
soccp_pmic_send(const uint8_t *payload, uint32_t len)
{
	struct {
		struct glink_message message;
		uint32_t size, left;
	} hdr = { { GLINK_DATA, (uint16_t)soccp.ours_cid, 0u }, len, 0u };
	bool asked = false;
	int found = -1;

	if (!soccp_batt_payload_allowed(payload, len)) {
		say("soccp_batt: BLOCKED non-whitelisted outbound PMIC GLINK payload (len=%u)\n", len);
		return EPERM;
	}
	if (!soccp.up || !soccp.chan_open || soccp.broken) {
		return ENOTCONN;
	}
	if (len + sizeof(hdr) + 8u > soccp.ours_size - GLINK_RESERVE) {
		return EMSGSIZE;
	}
	for (unsigned ms = 0; ms < SOCCP_RPC_TIMEOUT_MS && !soccp_stop_requested(); ms++) {
		bool fits = false;
		glink_pump();
		if (!soccp.up || !soccp.chan_open || soccp.broken) {
			return ENOTCONN;
		}
		found = -1;
		for (unsigned n = 0; n < SOCCP_MAX_THEIR_INTENTS; n++) {
			if (!soccp.their_intents[n].there || soccp.their_intents[n].size < len) {
				continue;
			}
			fits = true;
			if (!soccp.their_intents[n].in_use &&
			    (found < 0 || soccp.their_intents[n].size < soccp.their_intents[found].size)) {
				found = (int)n;
			}
		}
		if (found >= 0 && glink_room() >= ((len + (uint32_t)sizeof(hdr) + 7u) & ~7u)) {
			break;
		}
		if (!fits && !asked) {
			soccp.req_answered = false;
			glink_say(GLINK_INTENT_REQUEST, soccp.ours_cid, len, NULL, 0u);
			asked = true;
		}
		if (!fits && asked && soccp.req_answered && !soccp.req_granted) {
			return ENOBUFS;
		}
		soccp_sleep_ms(1u);
	}
	if (found < 0) {
		return EAGAIN;
	}
	soccp.their_intents[found].in_use = true;
	hdr.message.param2 = soccp.their_intents[found].id;
	if (!glink_put(&hdr, sizeof(hdr), payload, len)) {
		soccp.their_intents[found].in_use = false;
		return EAGAIN;
	}
	return 0;
}

static bool
soccp_rpc_call(const uint8_t *req, uint32_t req_len, uint8_t *rsp, uint32_t rsp_cap, uint32_t *rsp_len_out)
{
	soccp.reply_ready = false;
	soccp.reply_len = 0u;
	if (soccp_pmic_send(req, req_len) != 0) {
		return false;
	}
	for (unsigned ms = 0; ms < SOCCP_RPC_TIMEOUT_MS && !soccp_stop_requested(); ms++) {
		glink_pump();
		if (soccp.reply_ready) {
			uint32_t copy = soccp.reply_len < rsp_cap ? soccp.reply_len : rsp_cap;
			memcpy(rsp, soccp.reply_buf, copy);
			if (rsp_len_out != NULL) {
				*rsp_len_out = soccp.reply_len;
			}
			soccp.reply_ready = false;
			return true;
		}
		if (soccp.broken || !soccp.chan_open) {
			return false;
		}
		soccp_sleep_ms(1u);
	}
	return false;
}

static bool
soccp_prop_get(uint32_t opcode, uint32_t prop_id, uint32_t *val_out)
{
	uint8_t req[SOCCP_PROP_MSG_SIZE], rsp[64];
	uint32_t rlen = 0u;
	struct soccp_prop_reply parsed;

	if (soccp_batt_build_prop_get(req, opcode, prop_id) == 0u) {
		return false;
	}
	if (!soccp_rpc_call(req, sizeof(req), rsp, sizeof(rsp), &rlen)) {
		return false;
	}
	if (!soccp_batt_parse_prop_reply(rsp, rlen, opcode, prop_id, &parsed)) {
		return false;
	}
	*val_out = parsed.value;
	return true;
}

static bool
soccp_oem_read(struct soccp_oem_gauge *out, uint32_t *raw_len_out)
{
	uint8_t req[SOCCP_OEM_REQ_SIZE], rsp[SOCCP_MAX_REPLY_BUF];
	uint32_t rlen = 0u;

	if (soccp_batt_build_oem_read(req, SOCCP_OEM_MAX_WORDS * 4u) == 0u) {
		return false;
	}
	if (!soccp_rpc_call(req, sizeof(req), rsp, sizeof(rsp), &rlen)) {
		return false;
	}
	if (raw_len_out != NULL) {
		*raw_len_out = rlen;
	}
	return soccp_batt_parse_oem_reply(rsp, rlen, out);
}

/*
 * Cursor-preserving attach sequence:
 *   - NEVER zeroes non-zero UEFI FIFO pointers.
 *   - NEVER sends GLINK_CLOSE on a live UEFI-owned PMIC_RTR_* channel while resident SMP UEFI
 *     GLinkDxe owns ipcc_0 on Core 0/1; aborts safely before mapping IPCC or mutating cursors.
 */
static bool
soccp_glink_attach(void)
{
	struct soccp_glink_cursors cur;
	struct soccp_attach_state st;
	struct soccp_reopen_plan reopen;
	struct soccp_ring_scan_info tx_info, rx_info;
	size_t tx_count = 0u, rx_count = 0u;

	if (soccp_stop_requested() || !soccp_find_items(&cur)) {
		return false;
	}
	if (!soccp_attach_plan(&cur, &st)) {
		say("soccp_batt: invalid GLINK FIFO state (OUR %#x/%#x THEIR %#x/%#x)\n",
		    cur.our_tail, cur.our_head, cur.their_tail, cur.their_head);
		return false;
	}
	say("soccp_batt: attaching (%s): OUR_TAIL=%#x OUR_HEAD=%#x THEIR_TAIL=%#x THEIR_HEAD=%#x (rx_unread=%u)\n",
	    st.mode == SOCCP_ATTACH_FRESH ? "FRESH" : "ADOPT",
	    cur.our_tail, cur.our_head, cur.their_tail, cur.their_head, st.rx_unread);

	/*
	 * Pure read-only ring-history scan BEFORE mapping IPCC or touching THEIR_TAIL/OUR_HEAD.
	 * Fail-closed: if a live UEFI-owned PMIC_RTR_* channel is open OR ring history is wrapped/
	 * truncated/has unread traffic, abort cleanly without touching SMEM cursors or IPCC.
	 */
	soccp_scan_rings_ro(&cur, &tx_count, &rx_count, &tx_info, &rx_info);
	soccp_plan_channel_reopen(soccp.scan_tx, tx_count, soccp.scan_rx, rx_count,
	    &tx_info, &rx_info, SOCCP_OUR_LCID, &reopen);
	if (reopen.uefi_owned) {
		say("soccp_batt: ABORTING attach: UEFI GLinkDxe ownership block \"%s\" "
		    "(discovered=%u trunc=%u tx_wrap=%u rx_wrap=%u tx_unread=%u rx_unread=%u "
		    "lcid=%u rcid=%u unused_rx_intent=%u/%uB); refusing GLINK_CLOSE and leaving "
		    "OUR_HEAD=%#x THEIR_TAIL=%#x untouched (vbat fallback remains active)\n",
		    reopen.channel_name, reopen.discovered ? 1u : 0u, reopen.history_truncated ? 1u : 0u,
		    tx_info.wrapped ? 1u : 0u, rx_info.wrapped ? 1u : 0u,
		    tx_info.unread_bytes, rx_info.unread_bytes,
		    reopen.stale_lcid, reopen.stale_rcid,
		    reopen.unused_rx_intent_liid, reopen.unused_rx_intent_size,
		    cur.our_head, cur.their_tail);
		return false;
	}
	say("soccp_batt: no live UEFI PMIC_RTR_* channel in ring history (tx=%zu rx=%zu); attaching \"%s\" lcid=%u\n",
	    tx_count, rx_count, reopen.channel_name, reopen.new_lcid);

	if (!soccp_map_ipcc()) {
		return false;
	}

	soccp.up = true;
	soccp.broken = false;
	soccp.features = GLINK_INTENT_REUSE;
	soccp.version_agreed = false;
	soccp.attach_trace = true;
	soccp.attach_rx_frames = 0u;
	strlcpy(soccp.chan_name, reopen.channel_name, sizeof(soccp.chan_name));
	soccp.discovered_name = false;
	soccp.ours_cid = reopen.new_lcid;
	soccp.theirs_cid = 0u;
	soccp.asked_open = soccp.acked_open = soccp.chan_open = false;

	/* Phase 1: Drain stale unread RX frames cleanly without zeroing THEIR_TAIL */
	if (st.phase == SOCCP_PHASE_DRAIN_RX) {
		uint32_t drained = 0u, rem = st.rx_unread;
		while (rem >= sizeof(struct glink_message)) {
			struct glink_message m;
			uint32_t piece = 0u;
			uint64_t flen;

			glink_peek(&m, 0u, sizeof(m));
			if (m.command == GLINK_DATA || m.command == GLINK_DATA_MORE) {
				uint32_t w[2] = { 0, 0 };
				if (rem < 16u) {
					break;
				}
				glink_peek(w, 8u, 8u);
				piece = w[0];
			}
			flen = glink_message_length(&m, piece);
			if (flen > soccp.theirs_size - 8u || flen > rem) {
				break;
			}
			glink_advance((uint32_t)flen);
			rem -= (uint32_t)flen;
			drained++;
		}
		soccp_attach_drain_done(&st, soccp_smem_word(soccp.desc_off + GLINK_THEIR_TAIL));
		say("soccp_batt: drained %u stale RX frame(s); preserved THEIR_TAIL=%#x\n", drained, st.rx_tail);
	}

	/* Phase 2: Send GLINK_VERSION at preserved OUR_HEAD and wait for GLINK_VERSION_ACK */
	glink_say(GLINK_VERSION, GLINK_VERSION_1, soccp.features, NULL, 0u);
	for (unsigned ms = 0u; ms < 2000u && !soccp.version_agreed && !soccp.broken && !soccp_stop_requested(); ms += 5u) {
		glink_pump();
		if (soccp.version_agreed) {
			break;
		}
		soccp_sleep_ms(5u);
	}
	if (!soccp.version_agreed || soccp.broken || soccp_stop_requested()) {
		soccp.attach_trace = false;
		say("soccp_batt: GLINK_VERSION handshake failed (version_agreed=%u broken=%u rx_frames=%u)\n",
		    soccp.version_agreed ? 1u : 0u, soccp.broken ? 1u : 0u, soccp.attach_rx_frames);
		return false;
	}
	if (st.phase == SOCCP_PHASE_VERSION) {
		soccp_attach_version_agreed(&st);
	}

	/* Phase 3: Open PMIC_RTR_* channel with fresh new_lcid and complete two-way OPEN */
	if (!soccp.asked_open && !soccp.chan_open && !soccp.broken) {
		char cname[SOCCP_RING_CH_NAME_MAX];
		uint32_t nlen = (uint32_t)strlen(soccp.chan_name) + 1u;

		bzero(cname, sizeof(cname));
		strlcpy(cname, soccp.chan_name, sizeof(cname));
		say("soccp_batt: sending OPEN for \"%s\" (lcid=%u)\n", soccp.chan_name, soccp.ours_cid);
		glink_say(GLINK_OPEN, soccp.ours_cid, nlen, cname, (nlen + 7u) & ~7u);
		soccp.asked_open = true;
	}
	for (unsigned ms = 0u; ms < 3000u && !soccp.chan_open && !soccp.broken && !soccp_stop_requested(); ms += 5u) {
		glink_pump();
		if (soccp.chan_open) {
			break;
		}
		soccp_sleep_ms(5u);
	}
	soccp.attach_trace = false;
	if (!soccp.chan_open || soccp_stop_requested()) {
		say("soccp_batt: attach timed out on \"%s\" (version_agreed=%u lcid=%u rcid=%u acked=%u broken=%u rx_frames=%u)\n",
		    soccp.chan_name, soccp.version_agreed ? 1u : 0u, soccp.ours_cid, soccp.theirs_cid,
		    soccp.acked_open ? 1u : 0u, soccp.broken ? 1u : 0u, soccp.attach_rx_frames);
		return false;
	}
	soccp_attach_channel_ready(&st);
	return true;
}

/* ---- Stage 2 (soccp_batt=2): Read-Only Telemetry Probe Dump ----------------------------------- */

static void
soccp_stage2_probe(void)
{
	struct soccp_oem_gauge oem;
	uint32_t rlen = 0u;

	say("soccp_batt: stage 2 read-only probe dump on \"%s\" (vbat NOT overridden)\n", soccp.chan_name);
	for (uint32_t p = 0; p <= 26u && !soccp_stop_requested(); p++) {
		uint32_t v = 0u;
		if (soccp_prop_get(SOCCP_OP_BATT_PROP_GET, p, &v)) {
			say("soccp_batt:   0x30 batt[%u] = %u (%d)\n", p, v, (int32_t)v);
		}
	}
	for (uint32_t p = 0; p <= 10u && !soccp_stop_requested(); p++) {
		uint32_t v = 0u;
		if (soccp_prop_get(SOCCP_OP_USB_PROP_GET, p, &v)) {
			say("soccp_batt:   0x32 usb[%u]  = %u (%d)\n", p, v, (int32_t)v);
		}
	}
	if (soccp_stop_requested()) {
		return;
	}
	{
		uint32_t v = 0u;
		if (soccp_prop_get(SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_OPLUS_IN_STATUS, &v)) {
			say("soccp_batt:   0x32 usb[50] (OPlus IN_STATUS) = %u (%d)\n", v, (int32_t)v);
		}
	}
	if (soccp_stop_requested()) {
		return;
	}
	if (soccp_oem_read(&oem, &rlen)) {
		struct soccp_batt_raw raw;
		struct soccp_batt_sample norm;
		enum soccp_curr_sign sign = soccp.invert_curr ? SOCCP_CURR_SIGN_INVERTED : SOCCP_CURR_SIGN_DARWIN;

		say("soccp_batt:   0x10000 OEM (%u B, has_id=%u sz=%u): T=%d I=%d mA V=%d mV SOC=%d%% RM=%d mAh "
		    "CYC=%d FCC=%d mAh CC=%d SOH=%d%% SUSP=%d\n",
		    rlen, oem.has_buf_id ? 1u : 0u, oem.data_size, oem.temp_raw, oem.current_ma, oem.voltage_mv,
		    oem.soc_pct, oem.rm_mah, oem.cycles, oem.fcc_mah, oem.cc_mah, oem.soh_pct, oem.suspend);
		soccp_batt_oem_to_raw(&oem, false, 0, 0, 0, 7300000, &raw);
		if (soccp_batt_normalize(&raw, sign, &norm)) {
			say("soccp_batt:   normalized (%uS, invert=%u): V=%d uV I=%d uA T=%d (0.01C) SOC=%d (0.01%%) "
			    "RM=%d uAh FCC=%d uAh\n",
			    norm.cell_scale, soccp.invert_curr, norm.voltage_uv, norm.current_ua,
			    norm.temperature_hundredths, norm.percent_hundredths, norm.charge_uah, norm.full_uah);
		}
	} else {
		say("soccp_batt:   0x10000 OEM: no answer or unrecognized layout (rlen=%u)\n", rlen);
	}
	if (soccp_stop_requested()) {
		return;
	}
	{
		uint8_t req[SOCCP_SIMPLE_REQ_SIZE], rsp[128];
		uint32_t slen = 0u;
		if (soccp_batt_build_simple_get(req, SOCCP_OP_BAT_STATUS, 0u) > 0u &&
		    soccp_rpc_call(req, sizeof(req), rsp, sizeof(rsp), &slen)) {
			say("soccp_batt:   0x01 BAT_STATUS reply (%u B)\n", slen);
		}
		if (!soccp_stop_requested() &&
		    soccp_batt_build_simple_get(req, SOCCP_OP_BAT_INFO, 0u) > 0u &&
		    soccp_rpc_call(req, sizeof(req), rsp, sizeof(rsp), &slen)) {
			say("soccp_batt:   0x09 BAT_INFO reply (%u B)\n", slen);
		}
	}
}

/* ---- Stage 3 (soccp_batt=3): Production Live Polling & hakios_battery_report() ---------------- */

static bool
soccp_poll_once(unsigned round, struct soccp_batt_sample *out, int *usb_online_out)
{
	struct soccp_batt_raw raw;
	enum soccp_curr_sign sign = soccp.invert_curr ? SOCCP_CURR_SIGN_INVERTED : SOCCP_CURR_SIGN_DARWIN;
	uint32_t usb_online = 0u, usb_type = 0u, usb_volt = 0u, usb_curr = 0u;
	bool got_usb = false, got_batt = false;
	static uint32_t cached_full, cached_design, cached_cycles;

	bzero(&raw, sizeof(raw));
	raw.temperature_c100 = SOCCP_BATT_TEMP_UNKNOWN;

	got_usb = soccp_prop_get(SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_ONLINE, &usb_online);
	if (usb_online_out != NULL) {
		*usb_online_out = got_usb ? (usb_online != 0u ? 1 : 0) : -1;
	}
	if (got_usb && usb_online != 0u) {
		(void)soccp_prop_get(SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_TYPE, &usb_type);
		(void)soccp_prop_get(SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_VOLT_NOW, &usb_volt);
		(void)soccp_prop_get(SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_CURR_NOW, &usb_curr);
	}

	if (soccp.source_mode != 2u) {
		uint32_t cap = 0u, status = 0u, pres = 0u, volt = 0u, curr = 0u, temp = 0u, chg = 0u;
		bool ok_core = soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CAPACITY, &cap) &&
		    soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, &volt) &&
		    soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CURR_NOW, &curr);

		if (ok_core) {
			(void)soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_STATUS, &status);
			if (!soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_PRESENT, &pres)) {
				pres = 1u;
			}
			if (!soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_TEMP, &temp)) {
				(void)soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_TEMP_SM8350, &temp);
			}
			(void)soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CHG_COUNTER, &chg);
			if (round % 30u == 0u || cached_full == 0u) {
				(void)soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CHG_FULL, &cached_full);
				(void)soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CHG_FULL_DESIGN, &cached_design);
				(void)soccp_prop_get(SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CYCLE_COUNT, &cached_cycles);
			}
			raw.percent_hundredths = cap > 10000u ? 10000 : (int32_t)cap;
			raw.voltage_uv = (int64_t)(int32_t)volt;
			raw.current_ua = (int64_t)(int32_t)curr;
			raw.temperature_c100 = (temp != 0u) ? (int32_t)temp : SOCCP_BATT_TEMP_UNKNOWN;
			raw.charge_uah = (int64_t)chg;
			raw.full_uah = (int64_t)cached_full;
			raw.design_uah = (int64_t)cached_design;
			raw.cycles = cached_cycles > (uint32_t)INT32_MAX ? 0 : (int32_t)cached_cycles;
			raw.status = status <= 4u ? (int32_t)status : 0;
			raw.present = pres != 0u;
			raw.external = usb_online != 0u;
			raw.has_current = true;
			raw.usb_type = usb_type <= 32u ? (int32_t)usb_type : 0;
			raw.usb_voltage_uv = (int64_t)usb_volt;
			raw.usb_current_ua = (int64_t)usb_curr;
			got_batt = true;
		}
	}

	if (!got_batt && soccp.source_mode != 1u) {
		struct soccp_oem_gauge oem;
		if (soccp_oem_read(&oem, NULL)) {
			soccp_batt_oem_to_raw(&oem, usb_online != 0u, usb_type <= 32u ? (int32_t)usb_type : 0,
			    (int64_t)usb_volt, (int64_t)usb_curr, cached_design != 0u ? (int64_t)cached_design : 7300000ll, &raw);
			got_batt = true;
		}
	}

	return got_batt && soccp_batt_normalize(&raw, sign, out);
}

static void
soccp_stage3_loop(void)
{
	struct plug_watch watch;
	uint32_t look_ms = plug_watch_look_ms(soccp.plug_ms);

	plug_watch_reset(&watch);
	for (unsigned round = 0; !soccp_stop_requested() && soccp.up && soccp.chan_open && !soccp.broken; round++) {
		struct soccp_batt_sample sample;
		int usb_online = -1;

		if (soccp_poll_once(round, &sample, &usb_online)) {
			struct hakios_battery_state s;

			bzero(&s, sizeof(s));
			s.size = sizeof(s);
			s.percent_hundredths = sample.percent_hundredths;
			s.voltage_uv = sample.voltage_uv;
			s.current_ua = sample.current_ua;
			s.temperature_hundredths = sample.temperature_hundredths;
			s.present = sample.present;
			s.external = sample.external;
			s.status = sample.status;
			s.charge_uah = sample.charge_uah;
			s.full_uah = sample.full_uah;
			s.design_uah = sample.design_uah;
			s.cycles = sample.cycles;
			s.usb_type = sample.usb_type;
			s.usb_voltage_uv = sample.usb_voltage_uv;
			s.usb_current_ua = sample.usb_current_ua;
			hakios_battery_report(&s);
			soccp_record_live_report();
			if (round < 3u || round % 12u == 0u) {
				say("soccp_batt: %uS SOC=%d.%02d%% V=%d mV I=%d mA T=%d.%02d C RM=%d/%d mAh CYC=%d ext=%d st=%d\n",
				    sample.cell_scale, sample.percent_hundredths / 100, sample.percent_hundredths % 100,
				    sample.voltage_uv / 1000, sample.current_ua / 1000,
				    sample.temperature_hundredths == SOCCP_BATT_TEMP_UNKNOWN ? -273 : sample.temperature_hundredths / 100,
				    sample.temperature_hundredths == SOCCP_BATT_TEMP_UNKNOWN ? 0 :
				    (sample.temperature_hundredths < 0 ? -(sample.temperature_hundredths % 100) : sample.temperature_hundredths % 100),
				    sample.charge_uah / 1000, sample.full_uah / 1000, sample.cycles, sample.external, sample.status);
			}
		} else if (!soccp_stop_requested() && (round < 3u || round % 12u == 0u)) {
			say("soccp_batt: round %u failed to read valid telemetry (vbat resumes if silent >30 s)\n", round);
		}
		plug_watch_round(&watch, usb_online);

		for (unsigned ms = 0, next_look = look_ms;
		    ms < SOCCP_POLL_SECONDS * 1000u && !soccp_stop_requested() && soccp.chan_open && !soccp.broken;
		    ms += SOCCP_POLL_SLICE_MS) {
			soccp_sleep_ms(SOCCP_POLL_SLICE_MS);
			if (soccp_stop_requested()) {
				break;
			}
			glink_pump();
			if (look_ms != 0u && ms + SOCCP_POLL_SLICE_MS >= next_look) {
				uint32_t online = 0u;
				bool ok = soccp_prop_get(SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_ONLINE, &online);
				next_look += look_ms;
				if (plug_watch_look(&watch, ok ? (online != 0u ? 1 : 0) : -1, soccp_now_ms())) {
					break;
				}
			}
			if (plug_watch_due(&watch, soccp_now_ms())) {
				break;
			}
		}
	}
}

static void
soccp_batt_thread(__unused void *parameter, __unused wait_result_t result)
{
	thread_set_thread_name(current_thread(), "hakios.soccp_batt");

	if (!soccp_stop_requested() && soccp_map_smem()) {
		if (soccp.mode == 1u) {
			soccp_stage1_dump_ro();
		} else if (soccp_glink_attach()) {
			if (soccp.mode == 2u) {
				soccp_stage2_probe();
			} else if (soccp.mode == 3u) {
				soccp_stage3_loop();
			}
		}
	}

	/* Clean teardown on stop: optionally close ONLY the channel XNU opened; NEVER reset SOCCP or zero cursors! */
	if (soccp.mode >= 2u && soccp.up && soccp.asked_open && !soccp.broken) {
		glink_say(GLINK_CLOSE, soccp.ours_cid, 0u, NULL, 0u);
		soccp.asked_open = false;
		soccp.chan_open = false;
	}
	__atomic_store_n(&soccp.worker_exited, true, __ATOMIC_RELEASE);
	thread_terminate(current_thread());
}

void
hakios_soccp_batt_stop(void)
{
	if (!__atomic_load_n(&soccp.worker_started, __ATOMIC_ACQUIRE)) {
		return;
	}
	__atomic_store_n(&soccp.stop_requested, true, __ATOMIC_RELEASE);
	for (unsigned ms = 0; ms < SOCCP_STOP_TIMEOUT_MS && !__atomic_load_n(&soccp.worker_exited, __ATOMIC_ACQUIRE); ms += 10u) {
		soccp_sleep_ms(10u);
	}
	if (!__atomic_load_n(&soccp.worker_exited, __ATOMIC_ACQUIRE)) {
		say("soccp_batt: stop timed out after %u ms waiting for worker exit\n", SOCCP_STOP_TIMEOUT_MS);
	}
}

void
hakios_soccp_batt_init(void)
{
	uint32_t mode = 0u, plug_ms = PLUG_LOOK_MS_DEFAULT, inv = 1u, src = 0u;
	thread_t thread;

	/* Boot-arg soccp_batt=N: 0 off (default), 1 read-only SMEM dump, 2 GLINK probe, 3 live telemetry. */
	if (!PE_parse_boot_argn("soccp_batt", &mode, sizeof(mode)) || mode == 0u) {
		return;
	}
	if (mode > 3u) {
		say("soccp_batt: invalid mode %u (expected 0..3): disabled\n", mode);
		return;
	}
	if (hakios_board() == NULL || hakios_board()->ipc.smem == 0 || hakios_board()->ipc.smem_size == 0) {
		say("soccp_batt: disabled: board SoC ipc { } has no SMEM\n");
		return;
	}
	/* Boot-arg soccp_batt_plug=MS: USB-online check interval between rounds in ms (default 500; 0 off). */
	(void)PE_parse_boot_argn("soccp_batt_plug", &plug_ms, sizeof(plug_ms));
	/* Boot-arg soccp_batt_invert_curr=N: 1 invert UEFI/OPlus current sign (default), 0 raw SBS sign. */
	(void)PE_parse_boot_argn("soccp_batt_invert_curr", &inv, sizeof(inv));
	/* Boot-arg soccp_batt_source=N: 0 auto (0x30/0x32 + 0x10000), 1 0x30/0x32 only, 2 OPlus 0x10000. */
	(void)PE_parse_boot_argn("soccp_batt_source", &src, sizeof(src));

	soccp.mode = mode;
	soccp.plug_ms = plug_ms;
	soccp.invert_curr = inv != 0u ? 1u : 0u;
	soccp.source_mode = src <= 2u ? src : 0u;
	__atomic_store_n(&soccp.stop_requested, false, __ATOMIC_RELEASE);
	__atomic_store_n(&soccp.worker_exited, false, __ATOMIC_RELEASE);
	__atomic_store_n(&soccp.reported, false, __ATOMIC_RELEASE);
	__atomic_store_n(&soccp.worker_started, true, __ATOMIC_RELEASE);

	say("soccp_batt: starting mode=%u (invert_curr=%u, source=%u, plug_ms=%u)\n",
	    soccp.mode, soccp.invert_curr, soccp.source_mode, soccp.plug_ms);
	if (kernel_thread_start(soccp_batt_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		__atomic_store_n(&soccp.worker_exited, true, __ATOMIC_RELEASE);
		__atomic_store_n(&soccp.worker_started, false, __ATOMIC_RELEASE);
	}
}
