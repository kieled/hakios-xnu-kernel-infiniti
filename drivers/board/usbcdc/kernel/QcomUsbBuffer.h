/* SPDX-License-Identifier: MIT */
#ifndef SOCRATES_USB_BUFFER_H
#define SOCRATES_USB_BUFFER_H
#include <stddef.h>
#include <stdint.h>

/* CPU-only backlog: never DMA mapped. Callers mask local IRQ/FIQ before
 * taking this nonspinning guard, including for drain/snapshot operations.
 * A recursive/competing producer returns immediately and counts lost bytes.
 * Preserve oldest bytes: an unavailable host must not overwrite early panic
 * or startup evidence. Finite capacity is reported, never called lossless. */
#define SOC_USB_LOG_BUFFER_BYTES (16u * 1024u)
#define SOC_USB_LOG_WRITE_BUDGET 16384u
#define SOC_USB_LOG_DRAIN_BUDGET 4096u
#define SOC_USB_LOG_DRAIN_SLICE  512u
#define SOC_USB_BUF_SPIN_LIMIT   4096u
struct soc_usb_buffer {
    uint8_t *data;
    size_t capacity, head, tail, used, high_water;
    unsigned int busy;
    uint64_t accepted, overflow, contended;
};
typedef size_t (*soc_usb_buffer_sink)(void *, const void *, size_t);

/* Freestanding unaligned-safe 8-byte copy (zero external memcpy dependency, UBSan-clean). */
static inline void soc_usb_buf_copy(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n >= 8u) {
        uint64_t v;
        __builtin_memcpy(&v, s, sizeof(v));
        __builtin_memcpy(d, &v, sizeof(v));
        d += 8u;
        s += 8u;
        n -= 8u;
    }
    while (n--) *d++ = *s++;
}

/* ---- Pure Wave-5/22 TTAS bounded spin acquisition (host-testable, deadlock-free, FP_ARITH=0) ---- */
static inline int soc_usb_buffer_try_acquire(struct soc_usb_buffer *b, unsigned int max_spins)
{
    unsigned int i;
    for (i = 0; i <= max_spins; i++) {
        if (__atomic_load_n(&b->busy, __ATOMIC_RELAXED) == 0u &&
            !__atomic_exchange_n(&b->busy, 1u, __ATOMIC_ACQUIRE))
            return 1;
#if defined(__aarch64__)
        /* Oryon executes bare yield as a ~1-cycle NOP (~0.5ns @ 4GHz); periodic ISB stretches
         * the bounded spin window (~10-15us) past a 512B drain slice while still bailing promptly
         * on any stuck lock without deadlock. */
        __asm__ volatile("yield" ::: "memory");
        if ((i & 15u) == 15u) __asm__ volatile("isb" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
        __asm__ volatile("pause" ::: "memory");
#endif
    }
    return 0;
}
/* ---- End Wave-5/22 TTAS bounded spin acquisition ---- */

/* Wave 25 non-dropping write helper for retryable staging flushers (e.g. per-CPU SPSC rings):
 * writes as many bytes as fit right now and returns accepted count WITHOUT incrementing
 * b->contended or b->overflow for unconsumed bytes that remain safely queued in the caller. */
static inline size_t soc_usb_buffer_try_write_no_drop(struct soc_usb_buffer *b,
                                                      const void *bytes, size_t count)
{
    const uint8_t *p = (const uint8_t *)bytes;
    size_t n, first, new_used;
    if (!b || !bytes || !count || !b->capacity) return 0u;
    if (!soc_usb_buffer_try_acquire(b, SOC_USB_BUF_SPIN_LIMIT)) {
        return 0u;
    }
    n = count;
    if (n > SOC_USB_LOG_WRITE_BUDGET) n = SOC_USB_LOG_WRITE_BUDGET;
    if (n > b->capacity - b->used) n = b->capacity - b->used;
    if (n) {
        first = b->capacity - b->head;
        if (first > n) first = n;
        soc_usb_buf_copy(b->data + b->head, p, first);
        if (n > first) soc_usb_buf_copy(b->data, p + first, n - first);
        b->head += n;
        if (b->head >= b->capacity) b->head -= b->capacity;
        new_used = b->used + n;
        __atomic_store_n(&b->used, new_used, __ATOMIC_RELEASE);
        if (new_used > b->high_water) __atomic_store_n(&b->high_water, new_used, __ATOMIC_RELEASE);
        __atomic_fetch_add(&b->accepted, n, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&b->busy, 0u, __ATOMIC_RELEASE);
    return n;
}

static inline size_t soc_usb_buffer_write(struct soc_usb_buffer *b,
                                          const void *bytes, size_t count)
{
    const uint8_t *p = (const uint8_t *)bytes;
    size_t n, first, new_used;
    if (!bytes || !count || !b->capacity) return 0;
    if (!soc_usb_buffer_try_acquire(b, SOC_USB_BUF_SPIN_LIMIT)) {
        __atomic_fetch_add(&b->contended, count, __ATOMIC_RELAXED);
        return 0;
    }
    n = count;
    if (n > SOC_USB_LOG_WRITE_BUDGET) n = SOC_USB_LOG_WRITE_BUDGET;
    if (n > b->capacity - b->used) n = b->capacity - b->used;
    if (n) {
        first = b->capacity - b->head;
        if (first > n) first = n;
        soc_usb_buf_copy(b->data + b->head, p, first);
        if (n > first) soc_usb_buf_copy(b->data, p + first, n - first);
        b->head += n;
        if (b->head >= b->capacity) b->head -= b->capacity;
    }
    new_used = b->used + n;
    __atomic_store_n(&b->used, new_used, __ATOMIC_RELEASE);
    if (new_used > b->high_water) __atomic_store_n(&b->high_water, new_used, __ATOMIC_RELEASE);
    __atomic_fetch_add(&b->accepted, n, __ATOMIC_RELAXED);
    __atomic_fetch_add(&b->overflow, count - n, __ATOMIC_RELAXED);
    __atomic_store_n(&b->busy, 0u, __ATOMIC_RELEASE);
    return n;
}

/* The sink only copies CPU memory; it must never poll hardware, print, wait,
 * allocate or invoke a scheduler. Consume only the accepted prefix so USB
 * backpressure and partial copies preserve the exact FIFO order.
 * Wave 22: slice drains into <= 512B lock windows so competing producers never
 * wait behind a monolithic 4 KiB copy. */
static inline size_t soc_usb_buffer_drain(struct soc_usb_buffer *b,
                                          soc_usb_buffer_sink sink, void *cookie,
                                          size_t budget)
{
    size_t total = 0u;
    if (!b || !sink || !b->capacity || !budget) return 0u;
    if (budget > SOC_USB_LOG_DRAIN_BUDGET) budget = SOC_USB_LOG_DRAIN_BUDGET;
    while (total < budget) {
        size_t want = budget - total;
        size_t n, accepted, new_used;
        if (want > SOC_USB_LOG_DRAIN_SLICE) want = SOC_USB_LOG_DRAIN_SLICE;
        if (!soc_usb_buffer_try_acquire(b, SOC_USB_BUF_SPIN_LIMIT)) break;
        n = b->used;
        if (n > want) n = want;
        if (n > b->capacity - b->tail) n = b->capacity - b->tail;
        accepted = n ? sink(cookie, b->data + b->tail, n) : 0u;
        /* Defensive sink contract: never advance outside initialized bytes. */
        if (accepted > n) accepted = 0u;
        b->tail += accepted;
        if (b->tail >= b->capacity) b->tail -= b->capacity;
        new_used = b->used - accepted;
        __atomic_store_n(&b->used, new_used, __ATOMIC_RELEASE);
        __atomic_store_n(&b->busy, 0u, __ATOMIC_RELEASE);
        total += accepted;
        if (accepted < n || n == 0u) break;
    }
    return total;
}
static inline size_t soc_usb_buffer_pending(const struct soc_usb_buffer *b)
{
    return __atomic_load_n(&b->used, __ATOMIC_ACQUIRE);
}
static inline uint64_t soc_usb_buffer_dropped(const struct soc_usb_buffer *b)
{
    return __atomic_load_n(&b->overflow, __ATOMIC_RELAXED) +
           __atomic_load_n(&b->contended, __ATOMIC_RELAXED);
}

/* ---- Wave 22 Per-CPU Lock-Free SPSC Console Staging Rings (0 cross-CPU contention) ----
 * Each CPU writes into its own cache-line-isolated 16 KiB SPSC ring under local DAIF mask
 * (plus a same-CPU reentrancy guard for synchronous exceptions). Only the boot-CPU drainer
 * holding usb_busy advances each ring's tail into the 4 MiB main backlog.
 * Pre-init / out-of-range CPU / rare >16 KiB single-CPU burst cleanly falls back to main_buf. */
#define SOC_USB_PCPU_LOG_CPUS  16u
#define SOC_USB_PCPU_LOG_BYTES 16384u
#define SOC_USB_PCPU_LOG_MASK  (SOC_USB_PCPU_LOG_BYTES - 1u)
#define SOC_USB_PCPU_FLUSH_SLICE 1024u

struct soc_usb_pcpu_ring {
    uint32_t head;     /* written only by owning CPU under local IRQ/FIQ mask + in_push */
    uint32_t tail;     /* written only by sole consumer (boot CPU holding usb_busy) */
    uint32_t in_push;  /* same-CPU synchronous-exception reentrancy guard */
    uint32_t pad;
    uint8_t  data[SOC_USB_PCPU_LOG_BYTES];
} __attribute__((aligned(64)));

struct soc_usb_pcpu_log {
    struct soc_usb_pcpu_ring cpu[SOC_USB_PCPU_LOG_CPUS];
    uint32_t drain_cursor;
};

static inline size_t soc_usb_pcpu_ring_used(const struct soc_usb_pcpu_ring *r)
{
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    return (size_t)(h - t);
}

static inline size_t soc_usb_pcpu_pending_total(const struct soc_usb_pcpu_log *p)
{
    size_t total = 0u;
    unsigned int c;
    if (!p) return 0u;
    for (c = 0u; c < SOC_USB_PCPU_LOG_CPUS; c++) {
        total += soc_usb_pcpu_ring_used(&p->cpu[c]);
    }
    return total;
}

static inline size_t soc_usb_pcpu_write(struct soc_usb_pcpu_log *p,
                                        struct soc_usb_buffer *main_buf,
                                        unsigned int cpu_id,
                                        const void *bytes, size_t count)
{
    const uint8_t *src = (const uint8_t *)bytes;
    struct soc_usb_pcpu_ring *r;
    size_t capped, avail, n, accepted = 0u;
    uint32_t h, t;

    if (!bytes || !count || !main_buf) return 0u;
    if (!p || cpu_id >= SOC_USB_PCPU_LOG_CPUS) {
        return soc_usb_buffer_write(main_buf, bytes, count);
    }
    r = &p->cpu[cpu_id];
    /* Guard against synchronous-exception reentrancy on the same CPU without ever spinning. */
    if (__atomic_exchange_n(&r->in_push, 1u, __ATOMIC_ACQUIRE) != 0u) {
        return soc_usb_buffer_write(main_buf, bytes, count);
    }
    capped = count > SOC_USB_LOG_WRITE_BUDGET ? SOC_USB_LOG_WRITE_BUDGET : count;
    h = __atomic_load_n(&r->head, __ATOMIC_RELAXED);
    t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    avail = SOC_USB_PCPU_LOG_BYTES - (size_t)(h - t);
    n = capped < avail ? capped : avail;
    if (n > 0u) {
        uint32_t pos = h & SOC_USB_PCPU_LOG_MASK;
        size_t first = SOC_USB_PCPU_LOG_BYTES - pos;
        if (first > n) first = n;
        soc_usb_buf_copy(r->data + pos, src, first);
        if (n > first) soc_usb_buf_copy(r->data, src + first, n - first);
        __atomic_store_n(&r->head, h + (uint32_t)n, __ATOMIC_RELEASE);
        accepted = n;
    }
    __atomic_store_n(&r->in_push, 0u, __ATOMIC_RELEASE);

    /* Rare burst exceeding 16 KiB per-CPU ring overflows cleanly into the 4 MiB main backlog. */
    if (n < capped) {
        accepted += soc_usb_buffer_write(main_buf, src + n, capped - n);
    }
    if (count > capped) {
        __atomic_fetch_add(&main_buf->overflow, count - capped, __ATOMIC_RELAXED);
    }
    return accepted;
}

static inline size_t soc_usb_pcpu_flush_to_main(struct soc_usb_pcpu_log *p,
                                                struct soc_usb_buffer *main_buf,
                                                uint8_t *stage, size_t stage_cap,
                                                size_t max_bytes)
{
    size_t moved = 0u;
    unsigned int step;
    if (!p || !main_buf || !stage || !stage_cap || !max_bytes || !main_buf->capacity) return 0u;

    for (step = 0u; step < SOC_USB_PCPU_LOG_CPUS && moved < max_bytes; step++) {
        unsigned int cid = (p->drain_cursor + step) & (SOC_USB_PCPU_LOG_CPUS - 1u);
        struct soc_usb_pcpu_ring *r = &p->cpu[cid];
        uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);
        uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
        size_t avail = (size_t)(h - t);
        size_t main_used, main_free, want, first, wrote;

        if (!avail) continue;
        main_used = soc_usb_buffer_pending(main_buf);
        if (main_used >= main_buf->capacity) break;
        main_free = main_buf->capacity - main_used;

        want = avail;
        if (want > stage_cap) want = stage_cap;
        if (want > SOC_USB_PCPU_FLUSH_SLICE) want = SOC_USB_PCPU_FLUSH_SLICE;
        if (want > main_free) want = main_free;
        if (want > max_bytes - moved) want = max_bytes - moved;
        if (!want) break;

        {
            uint32_t pos = t & SOC_USB_PCPU_LOG_MASK;
            first = SOC_USB_PCPU_LOG_BYTES - pos;
            if (first > want) first = want;
            soc_usb_buf_copy(stage, r->data + pos, first);
            if (want > first) soc_usb_buf_copy(stage + first, r->data, want - first);
        }
        wrote = soc_usb_buffer_try_write_no_drop(main_buf, stage, want);
        if (wrote > 0u) {
            __atomic_store_n(&r->tail, t + (uint32_t)wrote, __ATOMIC_RELEASE);
            moved += wrote;
        }
        if (wrote < want) break;
    }
    p->drain_cursor = (p->drain_cursor + 1u) & (SOC_USB_PCPU_LOG_CPUS - 1u);
    return moved;
}
/* ---- End Wave 22 Per-CPU Lock-Free SPSC Console Staging Rings ---- */
#endif
