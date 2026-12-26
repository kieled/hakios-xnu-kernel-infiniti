/* SPDX-License-Identifier: MIT
 * Native XNU backend for the freestanding DWC3 core. No EFI state,
 * Android, pstore, partition, filesystem, allocation or scheduler dependency.
 */
#include "../include/QcomXnuUsbDebug.h"
#include "QcomUsbBuffer.h"
#include "QcomUsbControl.h"
#include "QcomUsbScreenshot.h"
#include "../usb/Dwc3.h"
#include "../usb/UsbCdcNcm.h"
#include "../usb/UsbMtp.h"
#include "../soc/QcomUsbQualify.h"
#include "../soc/QcomUsbDmaDomain.h"
#include "../soc/QcomUsbBypass.h"
#include "../include/QcomUsbPrepare.h"
#include "../include/QcomSm8750Phy.h"
#include <machine/machine_routines.h>
/* XNU 17.7.11 keeps ml_io_map in osfmk/arm/machine_routines.h, which the
 * generic <machine/machine_routines.h> does not pull in for this SDK. */
extern vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys, vm_size_t size);

#ifndef QUD_SM8750_PHY_WAKE
#define QUD_SM8750_PHY_WAKE 0
#endif
#ifndef QUD_LOADER_RETURN_REBOOT
#define QUD_LOADER_RETURN_REBOOT 0
#endif
#include <kern/cpu_number.h>
#include <kern/processor.h>
#include <pexpert/pexpert.h>

#define NATIVE_CONTEXT_BYTES DWC3_CONTEXT_BYTES
#define GCC_BYTES QUD_GCC_BYTES
#define USB_BYTES QUD_DWC3_BYTES
#define PAGE_BYTES 4096u
#define USB_GCTL 0xc110u
#define USB_DCTL 0xc704u
#define USB_DSTS 0xc70cu
#define USB_GHWPARAMS0 0xc140u
#define USB_GUSB2PHYCFG 0xc200u
#define USB_GEVNTSIZ0 0xc408u
#define USB_GEVNTSIZ_INTMASK (1u << 31)
#define USB_EVENT_BYTES 4096u
#define USB_PHY_KEEP_AWAKE_MASK ((1u << 6) | (1u << 8))
#define USB_RUN_STOP (1u << 31)
#define PHY_MAP_BYTES 0x1000u
#define USB_HALTED (1u << 22)
#define USB_HS_PHY_CTRL QUD_QSCRATCH_HS_PHY_CTRL_OFFSET
#define USB_SW_VBUS_MASK QUD_QSCRATCH_VBUS_MASK
#define COUNTER_MAX_FREQUENCY UINT64_C(1000000000)
#define CONTROL_PE_RESTART_CPU 1u

/* The platform callback ABI is unchanged from Darwin22 IOPlatformExpert.h.
 * Only the control opt-in may atomically install into this NULL global. */
extern int (*PE_halt_restart)(unsigned int);

static uint8_t usb_dma[DWC3_DMA_BYTES] __attribute__((aligned(DWC3_DMA_ALIGNMENT)));
static uint8_t usb_tables[QUSB_DOMAIN_PT_BYTES] __attribute__((aligned(PAGE_BYTES)));
static uint8_t usb_context[NATIVE_CONTEXT_BYTES] __attribute__((aligned(DWC3_CONTEXT_ALIGNMENT)));
static volatile unsigned int usb_busy;
static volatile unsigned int usb_host_suspended;
static volatile unsigned int usb_mode_switching;
static volatile unsigned int usb_irq_armed;
static volatile unsigned int usb_ncm_fallback_locked;
static volatile uint32_t usb_current_mode = QCOM_USB_MODE_DEBUG;
static volatile uint32_t usb_apple_ncm_enable = 0u;
static char usb_apple_serial[48] = "000087500000789A00000001";
static qcom_usb_irq_quiesce_cb usb_irq_quiesce_cb;
static volatile unsigned int usb_diag_enabled, usb_diag_checkpoint, usb_diag_resetting, usb_diag_target;
static volatile unsigned int usb_diag_mode, usb_diag_polling;
static uint8_t usb_log_bytes[SOC_USB_LOG_BUFFER_BYTES];
static struct soc_usb_buffer usb_log_buffer = {
    .data = usb_log_bytes, .capacity = sizeof(usb_log_bytes)
};
static struct soc_usb_pcpu_log usb_pcpu_log;
static uint8_t usb_pcpu_stage[SOC_USB_PCPU_FLUSH_SLICE];
static volatile unsigned int usb_pcpu_enabled;
static uint32_t usb_resume_epoch;
static uint64_t usb_log_replayed, usb_log_loss_reported;
static struct {
    struct qcom_usb_debug_status status;
    vm_offset_t gcc_va, usb_va, smmu_va, phy_va;
    struct dwc3 *core;
    QUSB_DOMAIN_LEASE lease;
    QUSB_DMA_LEASE dma_lease;
    QUSB_BYPASS_LEASE bypass_lease;
    QUSB_DOMAIN_PLATFORM domain_platform;
    uint64_t deadline;
    unsigned int deadline_active, deadline_expired, core_initialized;
} native;
static struct {
    struct sxnu_control_parser parser;
    struct sxnu_control_state state;
    uint64_t seed;
} usb_control_context;
static uint8_t control_wire[SXNU_CONTROL_REPLY_BYTES + 1u];
static char control_reply_buf[SXNU_CONTROL_REPLY_BYTES];
static volatile unsigned int control_activity;
static volatile unsigned int control_started, control_enabled;
static volatile unsigned int control_hook_owned, control_reboot_requested;
static volatile unsigned int control_reboot_taken, control_reboot_armed;
static volatile uint32_t control_rejected, control_reply_count, control_failures;
static volatile uint32_t control_reboot_seq, control_reboot_generation;
static volatile uint64_t control_reboot_session;

static void platform_smc_reset(void) __attribute__((noreturn));
static void data_reset_cached_owned(void);
static void data_sync_init_owned(void);
static void data_mark_down_owned(void);
static void ncm_sync_init_owned(void);
static void ncm_mark_down_owned(void);
static void mtp_sync_init_owned(void);
static void mtp_mark_down_owned(void);
static void mux_sync_init_owned(void);
static void mux_mark_down_owned(void);
#if !QUD_LOADER_RETURN_REBOOT
static int qcom_usb_control_halt_restart(unsigned int type);
#endif

static void bytes_zero(void *pointer, size_t bytes)
{
    volatile uint8_t *p = pointer;
    while (bytes--) *p++ = 0;
}
static void bytes_copy(void *to, const void *from, size_t bytes)
{
    volatile uint8_t *d = to;
    const volatile uint8_t *s = from;
    while (bytes--) *d++ = *s++;
}
static uint64_t counter(void)
{
    uint64_t value;
    /* Match XNU nonspeculative_timebase and the hardware-qualified UEFI
     * TimerLib: intervals use CNTVCT with CNTFRQ, not the physical counter. */
    __asm__ volatile("isb\nmrs %0, cntvct_el0" : "=r"(value) :: "memory");
    return value;
}
static void diag_reset(unsigned int seconds);
static void platform_smc_reset(void)
{
    /* Existing hardware-qualified final reset sequence. The diagnostic path
     * and the opted-in control callback share this exact clobber contract. */
#if QUD_PSCI_SMC_RESET
    __asm__ volatile("movz w0, #9\nmovk w0, #0x8400, lsl #16\n"
                     "mov x1, xzr\nmov x2, xzr\nmov x3, xzr\ndsb sy\nsmc #0"
                     ::: "x0", "x1", "x2", "x3", "x4", "x5", "x6", "x7",
                         "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15",
                         "x16", "x17", "memory");
#endif
    for (;;) __asm__ volatile("wfe" ::: "memory");
}
#if !QUD_LOADER_RETURN_REBOOT
static int qcom_usb_control_halt_restart(unsigned int type)
{
    if (type == CONTROL_PE_RESTART_CPU &&
        __atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&control_reboot_armed, __ATOMIC_ACQUIRE))
        platform_smc_reset();
    return -1;
}
#endif
static void diag_checkpoint(unsigned int checkpoint)
{
    if (!usb_diag_enabled) return;
    usb_diag_checkpoint = checkpoint;
    native.status.diag_checkpoint = checkpoint;
    __asm__ volatile("dsb ishst" ::: "memory");
    if (usb_diag_target == checkpoint) diag_reset(0);
}
static void diag_reset(unsigned int seconds)
{
    uint64_t frequency, start, ticks;
    if (!usb_diag_enabled) return;
    /* Standalone early-panic path: no CPU-data, USB guard, EFI or deadline
     * dependency. A second panic while timing goes directly to reset. */
    __asm__ volatile("msr daifset, #15" ::: "memory");
    if (__atomic_exchange_n(&usb_diag_resetting, 1u, __ATOMIC_RELAXED)) seconds = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    /* Probe204 uses the separately device-verified 19.2MHz reference so
     * an incorrect advertised CNTFRQ cannot corrupt its own classification. */
    if (usb_diag_mode == 204u) frequency = UINT64_C(19200000);
    if (frequency >= 1000u && frequency <= COUNTER_MAX_FREQUENCY && seconds <= 256u) {
        start = counter(); ticks = frequency * seconds;
        while (counter() - start < ticks) __asm__ volatile("yield" ::: "memory");
    }
    platform_smc_reset();
}
static void barrier(void *cookie)
{
    (void)cookie;
    __asm__ volatile("dsb sy" ::: "memory");
}
static int deadline_expired(void)
{
    if (native.deadline_active && counter() >= native.deadline) {
        native.deadline_expired = 1;
        return 1;
    }
    return 0;
}
int qcom_usb_debug_boot_cpu(void)
{
    return cpu_number();
}
static int acquire(uint64_t *saved_daif)
{
    __asm__ volatile("mrs %0, daif\nmsr daifset, #3" : "=r"(*saved_daif) :: "memory");
    if (__atomic_exchange_n(&usb_busy, 1u, __ATOMIC_ACQUIRE)) {
        __asm__ volatile("msr daif, %0" :: "r"(*saved_daif) : "memory");
        return 0;
    }
    return 1;
}
static void release(uint64_t saved_daif)
{
    __atomic_store_n(&usb_busy, 0u, __ATOMIC_RELEASE);
    __asm__ volatile("msr daif, %0" :: "r"(saved_daif) : "memory");
}
/* hummer fix: ml_io_map() reaches the kernel allocator (kmem_alloc/zalloc),
 * and XNU refuses to allocate while interrupts are masked (zalloc.c:6932,
 * "Calling {k,z}alloc from interrupt disabled context isn't allowed").
 * acquire() has masked DAIF before this is reached, so map each window with
 * PSTATE.I/F forced enabled (bits 6/7 of the DAIF field cleared) and then
 * restore the caller's prior DAIF.  usb_busy is already held, so no other
 * producer can enter the init body; a console hook that fires during the
 * brief unmask re-masks itself (backlog_write) before touching the ring. */
static vm_offset_t io_map_mode_irq_on(uint64_t daif, vm_offset_t phys, vm_size_t bytes, int wcomb)
{
    const uint64_t on = daif & ~(uint64_t)0xc0;   /* clear PSTATE.I and .F */
    __asm__ volatile("msr daif, %0" :: "r"(on) : "memory");
    vm_offset_t va = wcomb ? ml_io_map_wcomb(phys, bytes) : ml_io_map(phys, bytes);
    __asm__ volatile("msr daif, %0" :: "r"(daif) : "memory");
    return va;
}
static vm_offset_t io_map_irq_on(uint64_t daif, vm_offset_t phys, vm_size_t bytes)
{
    return io_map_mode_irq_on(daif, phys, bytes, 0);
}
static size_t backlog_pending_total(void)
{
    size_t pending = soc_usb_buffer_pending(&usb_log_buffer);
    if (__atomic_load_n(&usb_pcpu_enabled, __ATOMIC_ACQUIRE) != 0u) {
        pending += soc_usb_pcpu_pending_total(&usb_pcpu_log);
    }
    return pending;
}
static size_t pcpu_flush_to_main_owned(size_t max_bytes)
{
    if (__atomic_load_n(&usb_pcpu_enabled, __ATOMIC_ACQUIRE) == 0u) return 0u;
    return soc_usb_pcpu_flush_to_main(&usb_pcpu_log, &usb_log_buffer,
                                      usb_pcpu_stage, sizeof(usb_pcpu_stage),
                                      max_bytes);
}
static size_t backlog_write(const void *bytes, size_t count)
{
    uint64_t flags;
    size_t accepted;
    /* Before ACTIVE (e.g. early PE_init_kprintf before CPU-data init), never call
     * cpu_number(): write directly into the main backlog on the single boot CPU.
     * Once SMP is active, push lock-free into the calling CPU's 16 KiB SPSC ring
     * under local DAIF mask so multi-core printf/kprintf has 0 lock contention. */
    __asm__ volatile("mrs %0, daif\nmsr daifset, #3" : "=r"(flags) :: "memory");
    if (__atomic_load_n(&usb_pcpu_enabled, __ATOMIC_ACQUIRE) != 0u) {
        int cid = cpu_number();
        unsigned int ucid = cid >= 0 ? (unsigned int)cid : SOC_USB_PCPU_LOG_CPUS;
        accepted = soc_usb_pcpu_write(&usb_pcpu_log, &usb_log_buffer, ucid, bytes, count);
    } else {
        accepted = soc_usb_buffer_write(&usb_log_buffer, bytes, count);
    }
    __asm__ volatile("msr daif, %0" :: "r"(flags) : "memory");
    return accepted;
}
static size_t backlog_sink(void *cookie, const void *bytes, size_t count)
{
    (void)cookie;
    return dwc3_queue(native.core, bytes, count);
}
static unsigned int backlog_drain_owned(void)
{
    struct qcom_usb_screenshot_info shot_info;
    size_t free_bytes = DWC3_TX_BYTES - dwc3_queued(native.core);
    size_t reserve = qcom_usb_shot_info(&shot_info) ? (SXNU_CONTROL_REPLY_BYTES + 256u) : 0u;
    size_t moved;
    /* Stage per-CPU lock-free rings into the 4 MiB main backlog first (sole consumer
     * under usb_busy), then drain into DWC3 TX ring. */
    moved = pcpu_flush_to_main_owned(SOC_USB_LOG_DRAIN_BUDGET * 2u);
    /* usb_busy already owns DWC3 and masks local IRQ/FIQ. Only queue CPU
     * memory while the backlog guard is held; MMIO is serviced afterwards. */
    if (free_bytes > reserve) {
        size_t drained = soc_usb_buffer_drain(&usb_log_buffer, backlog_sink, 0, free_bytes - reserve);
        usb_log_replayed += drained;
        moved += drained;
        /* If main backlog just freed room, sweep any remaining per-CPU bytes immediately. */
        moved += pcpu_flush_to_main_owned(SOC_USB_LOG_DRAIN_BUDGET);
    }
    return moved > 0u ? 1u : 0u;
}
static void buffer_status_owned(void)
{
    size_t pcpu_pending = __atomic_load_n(&usb_pcpu_enabled, __ATOMIC_ACQUIRE) != 0u ?
                          soc_usb_pcpu_pending_total(&usb_pcpu_log) : 0u;
    size_t main_pending = soc_usb_buffer_pending(&usb_log_buffer);
    size_t total_pending = main_pending + pcpu_pending;
    size_t main_hw = __atomic_load_n(&usb_log_buffer.high_water, __ATOMIC_RELAXED);
    native.status.buffer_capacity = sizeof(usb_log_bytes);
    native.status.buffer_pending = total_pending;
    native.status.buffer_high_water = total_pending > main_hw ? total_pending : main_hw;
    native.status.buffer_accepted = __atomic_load_n(&usb_log_buffer.accepted, __ATOMIC_RELAXED) + pcpu_pending;
    native.status.buffer_overflow = __atomic_load_n(&usb_log_buffer.overflow, __ATOMIC_RELAXED);
    native.status.buffer_contended = __atomic_load_n(&usb_log_buffer.contended, __ATOMIC_RELAXED);
    native.status.buffer_replayed = usb_log_replayed;
    native.status.transport_pending = native.core_initialized ? dwc3_queued(native.core) : 0;
    native.status.dropped = soc_usb_buffer_dropped(&usb_log_buffer) +
                           (native.core_initialized ? dwc3_dropped(native.core) : 0);
    native.status.rx_pending = native.core_initialized ? (uint32_t)dwc3_rx_pending(native.core) : 0;
    native.status.rx_overflow = native.core_initialized ? dwc3_rx_overflow(native.core) : 0;
    native.status.rx_generation = native.core_initialized ? dwc3_rx_generation(native.core) : 0;
    native.status.control_enabled = __atomic_load_n(&control_enabled, __ATOMIC_ACQUIRE);
    native.status.control_hook_owned = __atomic_load_n(&control_hook_owned, __ATOMIC_ACQUIRE);
    native.status.control_rejected = __atomic_load_n(&control_rejected, __ATOMIC_RELAXED);
    native.status.control_replies = __atomic_load_n(&control_reply_count, __ATOMIC_RELAXED);
    native.status.control_reboot_state = !__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) ? 0u :
        (__atomic_load_n(&control_reboot_taken, __ATOMIC_ACQUIRE) ? 2u : 1u);
}
static char *append_text(char *to, const char *text)
{
    while (*text) *to++ = *text++;
    return to;
}
static char *append_decimal(char *to, uint64_t value)
{
    char digits[20];
    unsigned int n = 0;
    do { digits[n++] = (char)('0' + value % 10u); value /= 10u; } while (value);
    while (n) *to++ = digits[--n];
    return to;
}
static char *append_signed(char *to, int value)
{
    uint64_t mag;
    if (value < 0) {
        *to++ = '-';
        mag = (uint64_t)(-(int64_t)value);
    } else {
        mag = (uint64_t)value;
    }
    return append_decimal(to, mag);
}
static char *append_hex32(char *to, uint32_t value)
{
    static const char hex[] = "0123456789abcdef";
    int shift;
    *to++ = '0';
    *to++ = 'x';
    for (shift = 28; shift >= 0; shift -= 4) {
        *to++ = hex[(value >> shift) & 0xfu];
    }
    return to;
}
static void ncm_log_init_diag_owned(void)
{
    struct dwc3_init_diag dg;
    char line[224];
    char *p;
    if (!native.core_initialized) return;
    dwc3_get_init_diag(native.core, &dg);
    p = append_text(line, "QCOM USB NCM init: en=");
    p = append_decimal(p, dg.ncm_enabled);
    p = append_text(p, " rsn=");
    p = append_decimal(p, dg.ncm_disable_reason);
    p = append_text(p, " eps=");
    p = append_decimal(p, dg.total_eps);
    *p++ = '/';
    p = append_decimal(p, dg.in_eps);
    p = append_text(p, " ram=");
    p = append_decimal(p, dg.ram_depth);
    p = append_text(p, " md=");
    p = append_decimal(p, dg.mdbytes);
    p = append_text(p, " txf5=");
    p = append_hex32(p, dg.txf5_before);
    p = append_text(p, "->");
    p = append_hex32(p, dg.txf5_after);
    p = append_text(p, " txf6=");
    p = append_hex32(p, dg.txf6_before);
    p = append_text(p, "->");
    p = append_hex32(p, dg.txf6_after);
    *p++ = '\n';
    (void)backlog_write(line, (size_t)(p - line));
    p = append_text(line, "QCOM USB MTP init: en=");
    p = append_decimal(p, dg.mtp_enabled);
    p = append_text(p, " rsn=");
    p = append_decimal(p, dg.mtp_disable_reason);
    p = append_text(p, " txf7=");
    p = append_hex32(p, dg.txf7_before);
    p = append_text(p, "->");
    p = append_hex32(p, dg.txf7_after);
    p = append_text(p, " txf8=");
    p = append_hex32(p, dg.txf8_before);
    p = append_text(p, "->");
    p = append_hex32(p, dg.txf8_after);
    *p++ = '\n';
    (void)backlog_write(line, (size_t)(p - line));
}
/* Small in-band accounting records use no printf/console recursion. */
static size_t loss_record(char *text, int final)
{
    char *p = append_text(text, final ? "\nQCOM USB DRAIN pending=0" : "\nQCOM USB LOSS");
    p = append_text(p, " overflow=");
    p = append_decimal(p, __atomic_load_n(&usb_log_buffer.overflow, __ATOMIC_RELAXED));
    p = append_text(p, " contention=");
    p = append_decimal(p, __atomic_load_n(&usb_log_buffer.contended, __ATOMIC_RELAXED));
    p = append_text(p, " transport=");
    p = append_decimal(p, dwc3_dropped(native.core));
    *p++ = '\n';
    return (size_t)(p - text);
}
static void loss_notice_owned(void)
{
    char text[160];
    size_t bytes;
    uint64_t dropped = soc_usb_buffer_dropped(&usb_log_buffer) + dwc3_dropped(native.core);
    if (dropped == usb_log_loss_reported || backlog_pending_total() != 0u) return;
    bytes = loss_record(text, 0);
    if (DWC3_TX_BYTES - dwc3_queued(native.core) >= bytes &&
        dwc3_queue(native.core, text, bytes) == bytes) usb_log_loss_reported = dropped;
}
static void fail(unsigned int error, int core_result)
{
    native.status.error = error;
    native.status.core_result = core_result;
    native.status.phase = QCOM_USB_DEBUG_REFUSED;
    native.status.dma_lease_active = native.lease.active;
}
static int in_range(uint64_t address, uint64_t base, uint64_t bytes)
{
    return !(address & 3u) && address >= base && address - base <= bytes - 4;
}
static volatile uint32_t *mmio(uint64_t physical)
{
    vm_offset_t base = 0;
    uint64_t offset = 0;
    if (in_range(physical, QUSB_GCC_BASE, GCC_BYTES)) {
        base = native.gcc_va; offset = physical - QUSB_GCC_BASE;
    } else if (in_range(physical, QUSB_DWC3_BASE, USB_BYTES)) {
        base = native.usb_va; offset = physical - QUSB_DWC3_BASE;
    } else if (in_range(physical, QUSB_SMMU_BASE, QUSB_SMMU_BYTES)) {
        base = native.smmu_va; offset = physical - QUSB_SMMU_BASE;
    } else if (native.phy_va && in_range(physical, QUD_PHY_BASE, PHY_MAP_BYTES)) {
        base = native.phy_va; offset = physical - QUD_PHY_BASE;
    }
    if (!base) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    return (volatile uint32_t *)(uintptr_t)(base + offset);
}
static int physical_read(void *cookie, QUSB_U64 address, QUSB_U32 *value)
{
    volatile uint32_t *p;
    (void)cookie;
    if (!value || deadline_expired()) {
        native.status.io_failed = 1;
        return 0;
    }
    p = mmio(address);
    if (!p) return 0;
    barrier(0); *value = *p; barrier(0);
    return 1;
}
static int physical_write(void *cookie, QUSB_U64 address, QUSB_U32 value)
{
    volatile uint32_t *p;
    (void)cookie;
    if (deadline_expired()) { native.status.io_failed = 1; return 0; }
    /* Only USB registers or shared-policy-approved selected-domain registers
     * can be written. Private CB, local TLB and exact SID40 SMR/S2CR writes
     * must match the recorded phase/value. Global SMMU/GCC writes are denied. */
    if (!in_range(address, QUSB_DWC3_BASE, USB_BYTES) &&
        !in_range(address, QUSB_SMMU_BASE, QUSB_SMMU_BYTES)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    if (in_range(address, QUSB_SMMU_BASE, QUSB_SMMU_BYTES)) {
        QUSB_U32 cr0;
        QUSB_U32 expected_cr0;
        /* Two audited writers: the private translated domain, or (when the
         * bootloader already routes our SID) the identity/bypass lease. */
        if (!QcomUsbDomainWriteAllowed(&native.lease, address, value, 4) &&
            !QcomUsbDmaWriteAllowed(&native.dma_lease, address, value) &&
            !QcomUsbBypassWriteAllowed(&native.bypass_lease, address, value)) {
            native.status.io_failed = 1;
            native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
            return 0;
        }
        expected_cr0 = native.dma_lease.active ? native.dma_lease.original_cr0 :
                       native.bypass_lease.active ? native.bypass_lease.original_cr0 :
                                                    native.lease.original_cr0;
        if (!physical_read(0, QUSB_SMMU_BASE, &cr0) ||
            (cr0 & 0x409u) != (expected_cr0 & 0x409u)) {
            native.status.io_failed = 1;
            native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
            return 0;
        }
    }
    p = mmio(address);
    if (!p) return 0;
    barrier(0); *p = value; barrier(0);
    return 1;
}
/* Prepare-only writer: the device-mode bring-up must touch GCC clocks/resets
 * and the HS PHY, which physical_write deliberately refuses. SMMU stays out of
 * reach here. */
static int prepare_write(void *cookie, QUSB_U64 address, QUSB_U32 value)
{
    volatile uint32_t *p;
    (void)cookie;
    if (deadline_expired()) { native.status.io_failed = 1; return 0; }
    if (!in_range(address, QUSB_GCC_BASE, QUD_GCC_BYTES) &&
        !in_range(address, QUSB_DWC3_BASE, USB_BYTES) &&
        !(native.phy_va && in_range(address, QUD_PHY_BASE, PHY_MAP_BYTES))) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    p = mmio(address);
    if (!p) return 0;
    barrier(0); *p = value; barrier(0);
    return 1;
}
static int physical_read64(void *cookie, QUSB_U64 address, QUSB_U64 *value)
{
    volatile QUSB_U64 *p;
    (void)cookie;
    if (!value || (address & 7u) || address < QUSB_SMMU_BASE ||
        address - QUSB_SMMU_BASE > QUSB_SMMU_BYTES - 8u || !native.smmu_va || deadline_expired()) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    p = (volatile QUSB_U64 *)(uintptr_t)(native.smmu_va + address - QUSB_SMMU_BASE);
    barrier(0); *value = *p; barrier(0);
    return 1;
}
static int physical_write64(void *cookie, QUSB_U64 address, QUSB_U64 value)
{
    volatile QUSB_U64 *p;
    QUSB_U32 cr0;
    (void)cookie;
    if ((address & 7u) || address < QUSB_SMMU_BASE ||
        address - QUSB_SMMU_BASE > QUSB_SMMU_BYTES - 8u || !native.smmu_va || deadline_expired() ||
        !QcomUsbDomainWriteAllowed(&native.lease, address, value, 8) ||
        !physical_read(0, QUSB_SMMU_BASE, &cr0) ||
        (cr0 & 0x409u) != (native.lease.original_cr0 & 0x409u)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    /* One aligned volatile 64-bit access: never split a high TTBR into two
     * 32-bit writes with an intermediate truncated translation-table base. */
    p = (volatile QUSB_U64 *)(uintptr_t)(native.smmu_va + address - QUSB_SMMU_BASE);
    barrier(0); *p = value; barrier(0);
    return 1;
}
static uint32_t core_read(void *cookie, uint32_t offset)
{
    QUSB_U32 value;
    if (offset >= USB_BYTES || (offset & 3u) ||
        !physical_read(cookie, QUSB_DWC3_BASE + offset, &value)) return UINT32_MAX;
    if (usb_diag_polling && usb_diag_mode == 201u && offset == 0xc40cu)
        diag_reset(value == 0u ? 0u : (value <= 4096u && !(value & 3u)) ? 4u : 8u);
    return value;
}
static void core_write(void *cookie, uint32_t offset, uint32_t value)
{
    if (offset >= USB_BYTES || (offset & 3u)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return;
    }
    (void)physical_write(cookie, QUSB_DWC3_BASE + offset, value);
}
static void delay_us(void *cookie, uint32_t usec)
{
    uint64_t start, ticks, iterations;
    (void)cookie;
    if (!usec || deadline_expired()) return;
    /* Core and qualification delays are 1us or 1ms; refuse unbounded input. */
    if (usec > 10000u || !native.status.counter_frequency) {
        native.status.io_failed = 1;
        return;
    }
    start = counter();
    ticks = (native.status.counter_frequency * usec + 999999u) / 1000000u;
    iterations = ((uint64_t)usec + 1u) * 65536u;
    while (counter() - start < ticks && iterations--) {
        if (deadline_expired()) return;
        __asm__ volatile("yield" ::: "memory");
    }
    if (counter() - start < ticks) native.status.io_failed = 1;
}
static int cache_sync(void *cpu, size_t bytes, enum dwc3_sync_direction direction,
                       const void *arena, size_t arena_bytes)
{
    uintptr_t address = (uintptr_t)cpu, start, end;
    uintptr_t base = (uintptr_t)arena;
    size_t line = (size_t)native.status.cache_line;
    if (!bytes) return 1;
    if (!line || address < base || address - base >= arena_bytes ||
        bytes > arena_bytes - (address - base)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    start = address & ~(line - 1u);
    end = (address + bytes + line - 1u) & ~(line - 1u);
    for (; start < end; start += line) {
        if (direction == DWC3_TO_DEVICE)
            __asm__ volatile("dc cvac, %0" :: "r"(start) : "memory");
        else
            __asm__ volatile("dc ivac, %0" :: "r"(start) : "memory");
    }
    barrier(0);
    return 1;
}
static void dma_sync(void *cookie, void *cpu, size_t bytes,
                     enum dwc3_sync_direction direction)
{
    (void)cookie;
    if (usb_diag_polling && usb_diag_mode == 202u && direction == DWC3_FROM_DEVICE)
        diag_reset(0);
    if (cache_sync(cpu, bytes, direction, usb_dma, sizeof(usb_dma)) &&
        usb_diag_polling && usb_diag_mode == 203u && direction == DWC3_FROM_DEVICE)
        diag_reset(0);
}
static int clean_tables(void *cookie, void *cpu, QUSB_U32 bytes)
{
    (void)cookie;
    if (deadline_expired()) return 0;
    return cache_sync(cpu, bytes, DWC3_TO_DEVICE, usb_tables, sizeof(usb_tables));
}
static void core_trace(void *cookie, enum dwc3_trace event, uint32_t a, uint32_t b)
{
    (void)cookie;
    native.status.last_trace = (uint32_t)event;
    native.status.trace_a = a; native.status.trace_b = b;
    native.status.traces++;
}
static int halt_inherited(void)
{
    QUSB_U32 control, status;
    unsigned int i;
    if (!physical_read(0, QUSB_DWC3_BASE + USB_DCTL, &control) ||
        !physical_write(0, QUSB_DWC3_BASE + USB_DCTL, control & ~USB_RUN_STOP)) return 0;
    for (i = 0; i < 10000u; i++) {
        if (!physical_read(0, QUSB_DWC3_BASE + USB_DCTL, &control) ||
            !physical_read(0, QUSB_DWC3_BASE + USB_DSTS, &status)) return 0;
        if (!(control & USB_RUN_STOP) && (status & USB_HALTED)) return 1;
        delay_us(0, 1);
    }
    return 0;
}
static int restore_lease(void)
{
    QUSB_DOMAIN_RESULT result;
    if (!native.lease.active) return 1;
    if (!halt_inherited()) return 0;
    result = QcomUsbDomainRestore(&native.domain_platform, &native.lease);
    native.status.restore_result = (uint32_t)result;
    native.status.dma_lease_active = native.lease.active;
    /* domain_* describe the install attempt and are never rewritten here: the
     * restore reuses the same lease, and clobbering them would replace the
     * failure evidence with the rollback's own last register access. */
    return result == QusbDomainOkay;
}
static int restore_identity(void)
{
    QUSB_RESULT result;
    if (!native.dma_lease.active) return 1;
    if (!halt_inherited()) return 0;
    result = QcomUsbRestoreDma(physical_read, physical_write, barrier, 0, &native.dma_lease);
    native.status.restore_result = (uint32_t)result;
    native.status.dma_lease_active = native.dma_lease.active;
    /* domain_* keep describing the install attempt; a failed commit leaves an
     * unrecognised value in the entry and RestoreDma reports OwnershipChanged
     * (18) without touching it. */
    return result == QusbQualified;
}
static int restore_bypass(void)
{
    QUSB_RESULT result;
    if (!native.bypass_lease.active) return 1;
    if (!halt_inherited()) return 0;
    result = QcomUsbBypassRestore(physical_read, physical_write, barrier, 0, &native.bypass_lease);
    native.status.restore_result = (uint32_t)result;
    native.status.dma_lease_active = native.bypass_lease.active;
    return result == QusbQualified;
}
static void capture_bypass_status(QUSB_RESULT result)
{
    native.status.domain_result = (uint32_t)result;
    native.status.domain_stage = native.bypass_lease.phase;
    native.status.domain_slot = native.bypass_lease.slot;
    native.status.domain_bank = native.bypass_lease.bank;
    native.status.domain_asid = native.bypass_lease.original_cr0;
    native.status.domain_last_address = native.bypass_lease.original_smr;
    native.status.domain_last_expected = native.bypass_lease.original_s2cr;
    native.status.domain_last_readback = native.bypass_lease.readback;
    native.status.dma_lease_active = native.bypass_lease.active;
}
static int acquire_vbus(void)
{
    QUSB_U32 saved, check;
    if (!halt_inherited() ||
        !physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &saved)) return 0;
    native.status.vbus_saved = saved;
    if ((saved & USB_SW_VBUS_MASK) == USB_SW_VBUS_MASK) return 1;
    /* The pinned dwc3-msm-core.c uses QSCRATCH software session-valid/VBUS.
     * Mark ownership before a write because even a failed readback can leave
     * a side effect. Only these two bits will be restored after a proven halt. */
    native.status.vbus_owned = 1;
    if (!physical_write(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, saved | USB_SW_VBUS_MASK) ||
        !physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &check)) return 0;
    return (check & USB_SW_VBUS_MASK) == USB_SW_VBUS_MASK;
}
static int restore_vbus(void)
{
    QUSB_U32 current, wanted, check;
    if (!native.status.vbus_owned) return 1;
    if (!halt_inherited() ||
        !physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &current)) return 0;
    /* Preserve all unrelated bits. If our failed set never took effect, the
     * original selected bits already prove no restoration write is needed. */
    if ((current & USB_SW_VBUS_MASK) == (native.status.vbus_saved & USB_SW_VBUS_MASK)) {
        native.status.vbus_owned = 0;
        return 1;
    }
    if ((current & USB_SW_VBUS_MASK) != USB_SW_VBUS_MASK) return 0;
    wanted = (current & ~USB_SW_VBUS_MASK) | (native.status.vbus_saved & USB_SW_VBUS_MASK);
    if (!physical_write(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, wanted) ||
        !physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &check) ||
        (check & USB_SW_VBUS_MASK) != (wanted & USB_SW_VBUS_MASK)) return 0;
    native.status.vbus_owned = 0;
    return 1;
}
static int phy_core_halted(void)
{
    QUSB_U32 control, status;
    return physical_read(0, QUSB_DWC3_BASE + USB_DCTL, &control) &&
           physical_read(0, QUSB_DWC3_BASE + USB_DSTS, &status) &&
           !(control & USB_RUN_STOP) && (status & USB_HALTED);
}
static int acquire_phy(void)
{
    QUSB_U32 current, check;
    if (native.status.phy_owned || !phy_core_halted() ||
        !physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &current)) return 0;
    native.status.phy_saved = current & USB_PHY_KEEP_AWAKE_MASK;
    native.status.phy_applied = native.status.phy_restoring = 0;
    /* DT dis_u2_susphy requires bit6 clear. Holding bit8 clear is this
     * HS-only, non-LPM polling diagnostic's keep-awake policy. Save only the
     * selected controls and record a possible side effect before writing. */
    native.status.phy_owned = 1;
    if (!physical_write(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG,
                         current & ~USB_PHY_KEEP_AWAKE_MASK) ||
        !physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &check) ||
        (check & USB_PHY_KEEP_AWAKE_MASK)) return 0;
    native.status.phy_applied = 1;
    return 1;
}
static int restore_phy(void)
{
    QUSB_U32 current, selected, wanted, check;
    if (!native.status.phy_owned) return 1;
    if (native.status.stop_failed || native.status.vbus_owned || native.lease.active ||
        !phy_core_halted() ||
        !physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &current)) return 0;
    selected = current & USB_PHY_KEEP_AWAKE_MASK;
    if ((!native.status.phy_applied || native.status.phy_restoring) &&
        selected == native.status.phy_saved) {
        /* Failed acquire never changed the controls, or a prior restore
         * write completed despite its callback/readback failing. */
        native.status.phy_owned = native.status.phy_applied = native.status.phy_restoring = 0;
        return 1;
    }
    if (selected) return 0; /* Unexpected owner changed our active lease. */
    wanted = (current & ~USB_PHY_KEEP_AWAKE_MASK) | native.status.phy_saved;
    native.status.phy_restoring = 1;
    if (!physical_write(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, wanted) ||
        !physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &check) ||
        (check & USB_PHY_KEEP_AWAKE_MASK) != native.status.phy_saved) return 0;
    native.status.phy_owned = native.status.phy_applied = native.status.phy_restoring = 0;
    return 1;
}
static int restore_after_failure(void)
{
    /* A failed stop must retain both leases and all static DMA buffers.
     * Never change VBUS or SMMU merely because another status bit looked idle. */
    if (native.status.stop_failed) return 0;
    if ((native.core_initialized && dwc3_stop(native.core)) || !halt_inherited()) {
        native.status.stop_failed = 1; return 0;
    }
    if (!restore_vbus() || !restore_identity() || !restore_bypass() || !restore_lease() || !restore_phy()) return 0;
    return 1;
}
static int dma_addressable(uint64_t physical, size_t bytes, uint32_t width)
{
    uint64_t last;
    if (!bytes || width < 32u || width > 64u || physical > UINT64_MAX - (bytes - 1u)) return 0;
    last = physical + bytes - 1u;
    return width == 64u || (last >> width) == 0;
}
static int validate_static_pages(const uint8_t *arena, size_t arena_bytes, uint64_t *address)
{
    uint64_t base, physical;
    size_t offset;
    if (!arena_bytes || (arena_bytes & (PAGE_BYTES - 1u))) return 0;
    base = (uint64_t)ml_static_vtop((vm_offset_t)(uintptr_t)arena);
    if ((base & (PAGE_BYTES - 1u)) || base > UINT64_MAX - arena_bytes) return 0;
    for (offset = 0; offset < arena_bytes; offset += PAGE_BYTES) {
        physical = (uint64_t)ml_static_vtop((vm_offset_t)(uintptr_t)(arena + offset));
        if (physical != base + offset) return 0;
        physical = (uint64_t)ml_static_vtop((vm_offset_t)(uintptr_t)(arena + offset + PAGE_BYTES - 1));
        if (physical != base + offset + PAGE_BYTES - 1) return 0;
    }
    *address = base;
    return 1;
}

#if QUD_SM8750_PHY_WAKE
static struct {
    uint64_t phys;
    uint64_t bytes;
    int wcomb;
    vm_offset_t va;
} sm8750_wins[10] = {
    { QUD_SM8750_GCC_BASE,         QUD_SM8750_GCC_BYTES,         0, 0 },
    { QUD_SM8750_DWC3_BASE,        USB_BYTES,                    0, 0 },
    { QUD_SM8750_EUD_BASE,         QUD_SM8750_EUD_BYTES,         0, 0 },
    { QUD_SM8750_HS_PHY_BASE,      QUD_SM8750_HS_PHY_BYTES,      0, 0 },
    { QUD_SM8750_SS_PHY_BASE,      QUD_SM8750_SS_PHY_BYTES,      0, 0 },
    { QUD_SM8750_QSCRATCH_BASE,    QUD_SM8750_QSCRATCH_BYTES,    0, 0 },
    { QUD_SM8750_TLMM_GPIO61_BASE, QUD_SM8750_TLMM_GPIO61_BYTES, 0, 0 },
    { QUD_SM8750_TCSR_CC_BASE,     QUD_SM8750_TCSR_CC_BYTES,     0, 0 },
    { QUD_SM8750_RSC_DRV2_BASE,    QUD_SM8750_RSC_DRV2_BYTES,    0, 0 },
    { QUD_SM8750_CMD_DB_BASE,      QUD_SM8750_CMD_DB_BYTES,      1, 0 }
};

static volatile uint32_t *sm8750_phy_mmio(uint64_t address)
{
    for (unsigned i = 0; i < sizeof(sm8750_wins) / sizeof(sm8750_wins[0]); ++i) {
        if (sm8750_wins[i].va && in_range(address, sm8750_wins[i].phys, sm8750_wins[i].bytes)) {
            return (volatile uint32_t *)(uintptr_t)(sm8750_wins[i].va + (address - sm8750_wins[i].phys));
        }
    }
    return 0;
}

static int sm8750_phy_read(void *cookie, uint64_t address, uint32_t *value)
{
    volatile uint32_t *p;
    (void)cookie;
    if (!value || deadline_expired()) {
        native.status.io_failed = 1;
        return 0;
    }
    p = sm8750_phy_mmio(address);
    if (!p) {
        native.status.io_failed = 1;
        return 0;
    }
    barrier(0);
    *value = *p;
    barrier(0);
    return 1;
}

static int sm8750_phy_write(void *cookie, uint64_t address, uint32_t value)
{
    volatile uint32_t *p;
    (void)cookie;
    if (deadline_expired()) {
        native.status.io_failed = 1;
        return 0;
    }
    p = sm8750_phy_mmio(address);
    if (!p) {
        native.status.io_failed = 1;
        return 0;
    }
    barrier(0);
    *p = value;
    barrier(0);
    return 1;
}

static int sm8750_wake_phy(uint64_t daif, QCOM_SM8750_PHY_DIAG *diag)
{
    QCOM_SM8750_PHY_PLATFORM phy_plat;
    QCOM_SM8750_PHY_RESULT res;

    sm8750_wins[0].va = native.gcc_va;
    sm8750_wins[1].va = native.usb_va;
    for (unsigned i = 2; i < sizeof(sm8750_wins) / sizeof(sm8750_wins[0]); ++i) {
        if (!sm8750_wins[i].va) {
            sm8750_wins[i].va = io_map_mode_irq_on(daif, (vm_offset_t)sm8750_wins[i].phys,
                                                   (vm_size_t)sm8750_wins[i].bytes,
                                                   sm8750_wins[i].wcomb);
        }
        if (!sm8750_wins[i].va) {
            diag->stage = QSM8750_PHY_ERR_IO;
            diag->suberror = (int32_t)i;
            diag->last_readback = (uint32_t)sm8750_wins[i].phys;
            return (int)QSM8750_PHY_ERR_IO;
        }
    }
    phy_plat.read32 = sm8750_phy_read;
    phy_plat.write32 = sm8750_phy_write;
    phy_plat.cookie = 0;
    phy_plat.delay_us = delay_us;
    res = QcomSm8750UsbPhyWake(&phy_plat, diag);
    return (int)res;
}
#endif /* QUD_SM8750_PHY_WAKE */

int qcom_usb_debug_init(void)
{
    uint64_t flags, frequency, ctr;
    uint64_t dma_device;
    int enabled = 0, ret = 0;
#if QUD_SM8750_PHY_WAKE
    int sm8750_phy_woken = 0;
#endif
    QUSB_RESULT result;
    QUSB_DOMAIN_RESULT domain_result;
    QUSB_INHERITED inherited;
    struct dwc3_platform platform;
    static const struct dwc3_identity identity = {
        QUD_USB_VID, QUD_USB_PID, "UniXNU", QUD_USB_PRODUCT, QUD_USB_SERIAL
    };
    if (native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED) {
        int diagnostic = 0;
        if (QUD_PSCI_SMC_RESET &&
            PE_parse_boot_argn("qcom-usb-diag", &diagnostic, sizeof(diagnostic)) &&
            (diagnostic == 1 || diagnostic == 2 || (diagnostic >= 101 && diagnostic <= 119) ||
             (diagnostic >= 201 && diagnostic <= 205))) {
            usb_diag_enabled = 1;
            usb_diag_mode = (unsigned int)diagnostic;
            native.status.diag_enabled = 1;
            usb_diag_target = diagnostic >= 101 && diagnostic <= 119 ? (unsigned int)diagnostic - 100u : 0u;
            diag_checkpoint(QCOM_USB_DEBUG_DIAG_BEFORE_ACQUIRE);
            /* Mode2 measures this exact kernel/handoff path's zero-delay
             * reboot baseline before interpreting mode1's encoded delays. */
            if (diagnostic == 2) diag_reset(0);
        }
    }
    if (!acquire(&flags)) {
        if (usb_diag_enabled && native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED) {
            fail(QCOM_USB_DEBUG_ACQUIRE_REFUSED, 0);
            diag_reset(12u + 4u * native.status.error);
        } else if (native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED) {
            /* hummer (local change): the silent `return 0` here is why v166
             * looked like "the console was never built". acquire() refuses when
             * the caller is not master_cpu, and at PE_init_kprintf time that
             * comparison still has to be trusted. Record the refusal and both
             * operands so the board's probe can print them. */
            native.status.phase = QCOM_USB_DEBUG_REFUSED;
            native.status.error = QCOM_USB_DEBUG_ACQUIRE_REFUSED;
            native.status.trace_a = (uint32_t)cpu_number();
            native.status.trace_b = (uint32_t)qcom_usb_debug_boot_cpu();
        }
        return 0;
    }
    if (native.status.phase != QCOM_USB_DEBUG_NOT_INITIALIZED) {
        ret = native.status.phase == QCOM_USB_DEBUG_ACTIVE; goto out;
    }
    /* Caller (hakios_usbmux_init or sysctl kern.hakios.usb_enable) gates opt-in. */
    (void)enabled;
    native.status.phase = QCOM_USB_DEBUG_PREPARING;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_AFTER_ACQUIRE);
    if (dwc3_context_bytes() > sizeof(usb_context)) {
        fail(QCOM_USB_DEBUG_CONTEXT_TOO_SMALL, 0); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_COUNTER_CACHE);
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    if (usb_diag_mode == 204u)
        diag_reset(frequency == UINT64_C(19200000) ? 0u :
                   frequency == UINT64_C(24000000) ? 4u :
                   frequency == UINT64_C(1000000000) ? 8u : 12u);
    if (frequency < 1000u || frequency > COUNTER_MAX_FREQUENCY) {
        fail(QCOM_USB_DEBUG_BAD_COUNTER, 0); goto out;
    }
    if (usb_diag_mode == 205u) {
        uint64_t v0 = counter(), p0, p1, vd, pd;
        unsigned int samples = 100000000u;
        __asm__ volatile("isb\nmrs %0, cntpct_el0" : "=r"(p0) :: "memory");
        while (samples-- && counter() - v0 < frequency / 4u) __asm__ volatile("yield" ::: "memory");
        __asm__ volatile("isb\nmrs %0, cntpct_el0" : "=r"(p1) :: "memory");
        vd = counter() - v0; pd = p1 - p0;
        /*4s=matching progress;8s=physical frozen;12s=different rate;
         *16s=virtual sampling budget exhausted. Waits use virtual time. */
        diag_reset(vd < frequency / 4u ? 16u : !pd ? 8u :
                   (pd > vd ? pd - vd : vd - pd) > vd / 10u ? 12u : 4u);
    }
    native.status.counter_frequency = frequency;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    native.status.cache_line = UINT64_C(4) << ((ctr >> 16) & 15u);
    if (native.status.cache_line > 64u || native.status.cache_line < 16u) {
        fail(QCOM_USB_DEBUG_CACHE_GRANULE_UNSUPPORTED, 0); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_DATA_VTOP);
    if (!validate_static_pages(usb_dma, sizeof(usb_dma), &native.status.dma_pa)) {
        fail(QCOM_USB_DEBUG_DMA_NOT_CONTIGUOUS, 0); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_TABLE_VTOP);
    if (!validate_static_pages(usb_tables, sizeof(usb_tables), &native.status.tables_pa)) {
        fail(QCOM_USB_DEBUG_TABLES_NOT_CONTIGUOUS, 0); goto out;
    }
    native.status.dma_iova = QUSB_DOMAIN_IOVA;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_MAP_GCC);
    native.gcc_va = io_map_irq_on(flags, (vm_offset_t)QUSB_GCC_BASE, GCC_BYTES);
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_MAP_USB);
    native.usb_va = io_map_irq_on(flags, (vm_offset_t)QUSB_DWC3_BASE, USB_BYTES);
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_MAP_SMMU);
    native.smmu_va = io_map_irq_on(flags, (vm_offset_t)QUSB_SMMU_BASE, QUSB_SMMU_BYTES);
    if (!native.gcc_va || !native.usb_va || !native.smmu_va) {
        fail(QCOM_USB_DEBUG_MAP_FAILED, 0); goto out;
    }
    /* Optional: bring the controller up to device mode first. ABL hands it over
     * in host mode, so without this the inherited-state gate below refuses. */
    {
        int prepare = 0;
        (void)PE_parse_boot_argn("qcom-usb-prepare", &prepare, sizeof(prepare));
        if (prepare == 1) {
            QCOM_PREPARE_PLATFORM platform;
            QCOM_PREPARE_RESULT prepared;
            uint32_t stage = 0, readback = 0;

            native.phy_va = io_map_irq_on(flags, (vm_offset_t)QUD_PHY_BASE, PHY_MAP_BYTES);
            if (!native.phy_va) {
                fail(QCOM_USB_DEBUG_MAP_FAILED, 0); goto out;
            }
            bytes_zero(&platform, sizeof(platform));
            platform.read32 = physical_read;
            platform.write32 = prepare_write;
            platform.delay_us = delay_us;
            platform.deadline = native.deadline_active ? native.deadline : 0;
            prepared = QcomUsbPrepare(&platform, &stage, &readback);
            native.status.prepare_result = (uint32_t)prepared;
            native.status.prepare_stage = stage;
            native.status.prepare_readback = readback;
            if (prepared != QPREP_OK) {
                fail(QCOM_USB_DEBUG_PREPARE_FAILED, (int)prepared); goto out;
            }
        }
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_INSPECT);
    result = QcomUsbInspectInherited(physical_read, 0, &inherited);
#if QUD_SM8750_PHY_WAKE
    if (result == QusbPowerDomainOff || result == QusbClockOff || result == QusbResetAsserted ||
        (result == QusbQualified && (((inherited.gctl >> 12) & 3u) != 2u))) {
        QCOM_SM8750_PHY_DIAG wake_diag;
        int wake_res = sm8750_wake_phy(flags, &wake_diag);
        native.status.prepare_result = (uint32_t)wake_res;
        native.status.prepare_stage = wake_diag.stage;
        native.status.prepare_readback = wake_res ? wake_diag.last_readback : wake_diag.final_pipe_cbcr;
        if (wake_res != QSM8750_PHY_OK) {
            native.status.trace_a = (uint32_t)wake_diag.suberror;
            native.status.trace_b = wake_diag.init_ss_pcs;
            fail(QCOM_USB_DEBUG_PREPARE_FAILED, -wake_res);
            goto out;
        }
        sm8750_phy_woken = 1;
        result = QcomUsbInspectInherited(physical_read, 0, &inherited);
    }
#endif
    native.status.qcom_result = (uint32_t)result;
    native.status.trace_a = inherited.gctl;
    native.status.trace_b = inherited.gsnpsid;
    native.status.hwparams0 = inherited.gcc_cfg_gdscr;
    if (result != QusbQualified) {
#if !QUD_SM8750_PHY_WAKE
        /* SM8850 (canoe-gcc) uses different GCC CBCR/GDSCR offsets than SM8750.
         * Only when QcomUsbInspectInherited stopped on an unverified GCC register check
         * (never on read/DWC3/argument failure), verify the full inherited DWC3 register
         * set directly without touching unverified GCC registers. SMMU SID 0x40
         * qualification still runs unconditionally below. */
        if (result == QusbPowerDomainOff || result == QusbClockOff || result == QusbResetAsserted) {
            QUSB_U32 snpsid = 0, gctl = 0, gusb2phycfg = 0, dcfg = 0, dctl = 0, dsts = 0;
            int dwc3_ok = physical_read(0, QUSB_DWC3_BASE + 0xc120u, &snpsid) &&
                          physical_read(0, QUSB_DWC3_BASE + 0xc110u, &gctl) &&
                          physical_read(0, QUSB_DWC3_BASE + 0xc200u, &gusb2phycfg) &&
                          physical_read(0, QUSB_DWC3_BASE + 0xc700u, &dcfg) &&
                          physical_read(0, QUSB_DWC3_BASE + 0xc704u, &dctl) &&
                          physical_read(0, QUSB_DWC3_BASE + 0xc70cu, &dsts) &&
                          (((snpsid >> 16) == 0x5533u) || ((snpsid >> 16) == 0x3331u) || ((snpsid >> 16) == 0x3332u)) &&
                          gusb2phycfg != 0xffffffffu && dcfg != 0xffffffffu && dctl != 0xffffffffu && dsts != 0xffffffffu &&
                          !(gusb2phycfg & (1u << 31)) &&
                          (((gctl >> 12) & 3u) == 2u);
            if (dwc3_ok) {
                inherited.gsnpsid = snpsid;
                inherited.gctl = gctl;
                inherited.gusb2phycfg = gusb2phycfg;
                inherited.dcfg = dcfg;
                inherited.dctl = dctl;
                inherited.dsts = dsts;
                inherited.gcc_gdscr = 0;
                native.status.trace_a = gctl;
                native.status.trace_b = snpsid;
                result = QusbQualified;
            }
        }
#endif
        if (result != QusbQualified) {
            fail(QCOM_USB_DEBUG_INHERITED_STATE_REFUSED, (int)inherited.gcc_cbcr[0]); goto out;
        }
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_GATES_WIDTH);
    /* GDSCR HW_CONTROL is bit1; CFG_GDSCR.POWER_UP_COMPLETE is a separate
     * register's bit16, already checked by QcomUsbInspectInherited. */
    if (inherited.gcc_gdscr & 3u) {
        fail(QCOM_USB_DEBUG_UNSTABLE_POWER_STATE, 0); goto out;
    }
    if (((inherited.gctl >> 12) & 3u) != 2u) {
        fail(QCOM_USB_DEBUG_CORE_NOT_DEVICE, 0); goto out;
    }
    {
        QUSB_U32 hwparams0;
        if (!physical_read(0, QUSB_DWC3_BASE + USB_GHWPARAMS0, &hwparams0)) {
            fail(QCOM_USB_DEBUG_DMA_WIDTH_UNSUPPORTED, 0); goto out;
        }
        native.status.hwparams0 = hwparams0;
        /* Linux drivers/usb/dwc3/core.h DWC3_GHWPARAMS0_AWIDTH and TI
         * SPRUHJ7A table3-91: bits31:24 are master address width in bits.
         * DWC3 sees only the fixed IOVA span. The domain backend separately
         * checks high physical DMA/table addresses against SMMU output width.
         * No truncation, identity mapping or BYPASS fallback is used. */
        native.status.dma_address_width = (hwparams0 >> 24) & 0xffu;
        if (!dma_addressable(native.status.dma_iova, sizeof(usb_dma), native.status.dma_address_width)) {
            fail(QCOM_USB_DEBUG_DMA_WIDTH_UNSUPPORTED, 0); goto out;
        }
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_HALT);
    if (!halt_inherited()) { fail(QCOM_USB_DEBUG_HALT_TIMEOUT, 0); goto out; }
    bytes_zero(&native.domain_platform, sizeof(native.domain_platform));
    native.domain_platform.read32 = physical_read;
    native.domain_platform.write32 = physical_write;
    native.domain_platform.read64 = physical_read64;
    native.domain_platform.write64 = physical_write64;
    native.domain_platform.barrier = barrier;
    native.domain_platform.delay_us = delay_us;
    native.domain_platform.clean_tables = clean_tables;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_DOMAIN);
    dma_device = native.status.dma_iova;
    if (QUD_DMA_PREFER_IDENTITY) {
        QUSB_RESULT dma_result;
        if (QUD_DMA_BYPASS_BANK) {
            /* This firmware rejects a TYPE=BYPASS S2CR (it reads back as
             * FAULT), so route the stream at a pass-through context bank the
             * way the board's own UFS takeover does: SCTLR=0,
             * CBAR=S1_TRANS_S2_BYPASS, CBA2R.VA64=1, selected by an ordinary
             * TYPE=TRANSLATE S2CR. Reads of these registers do not return the
             * written value, so the verdict is left to real DMA traffic. */
            native.status.dma_mode = QCOM_USB_DEBUG_DMA_BYPASS_BANK;
            /* v174 (hummer): publish what *this* module reads through its own
             * physical_read, so the board's probe can compare it with the same
             * registers read from its own mapping. A zero here while the probe
             * reads real values means the module's SMMU window is wrong, not the
             * SMMU content. */
            {
                QUSB_U32 mcr0 = 0, mid0 = 0, mid2 = 0;
                (void)physical_read(0, QUSB_SMMU_BASE, &mcr0);
                (void)physical_read(0, QUSB_SMMU_BASE + 0x20u, &mid0);
                (void)physical_read(0, QUSB_SMMU_BASE + 0x28u, &mid2);
                native.status.trace_a = mcr0;
                native.status.trace_b = mid0;
                native.status.last_poll_events = mid2;
            }
            dma_result = QcomUsbBypassPlan(physical_read, 0, native.status.dma_pa,
                                           (QUSB_U32)sizeof(usb_dma), &native.bypass_lease);
            if (dma_result == QusbQualified)
                dma_result = QcomUsbBypassEnter(physical_read, physical_write, barrier, 0,
                                                &native.bypass_lease);
            capture_bypass_status(dma_result);
            if (dma_result != QusbQualified || native.status.io_failed) {
                fail(QCOM_USB_DEBUG_DMA_REFUSED, 0); (void)restore_bypass(); goto out;
            }
        } else {
            /* The bootloader already routes this SID, so a private translated
             * domain cannot be installed (StreamExists). Use the module's
             * audited identity lease: reuse an inherited bypass, or rewrite the
             * existing translated pair to TYPE-only bypass saving the original,
             * and program the core with the static buffer's physical address. */
            QUSB_SMMU_STATE smmu;
            bytes_zero(&smmu, sizeof(smmu));
            dma_result = QcomUsbEnterIdentityDma(physical_read, physical_write, barrier, 0,
                                                 &native.dma_lease, &smmu);
            /* The status struct is shared verbatim with the kernel adapter, so
             * the identity outcome is reported through the existing fields. */
            native.status.domain_result = (uint32_t)dma_result;
            native.status.domain_stage = native.dma_lease.phase;
            native.status.domain_slot = native.dma_lease.index;
            native.status.domain_last_address = native.dma_lease.smr;
            native.status.domain_last_expected = native.dma_lease.original_s2cr;
            native.status.domain_last_readback = native.dma_lease.readback;
            native.status.dma_lease_active = native.dma_lease.active;
            {
                /* GR0_IDR0 proves the SMMU is alive, sACR says whether EL1 may
                 * write the stream table at all. */
                QUSB_U32 idr0 = 0, sacr = 0;
                if (!physical_read(0, QUSB_SMMU_BASE + 0x20u, &idr0) ||
                    !physical_read(0, QUSB_SMMU_BASE + 0x10u, &sacr)) {
                    native.status.io_failed = 1;
                }
                native.status.domain_bank = idr0;
                native.status.domain_asid = sacr;
            }
            /* Mark the path before checking the result, so a failure is
             * reported as an identity-lease failure (QUSB_RESULT) and not
             * misread as a QUSB_DOMAIN_RESULT from the private backend. */
            native.status.dma_mode = QCOM_USB_DEBUG_DMA_INHERITED_IDENTITY;
            if (dma_result != QusbQualified || native.status.io_failed) {
                fail(QCOM_USB_DEBUG_DMA_REFUSED, 0); (void)restore_identity(); goto out;
            }
        }
        if (!dma_addressable(native.status.dma_pa, sizeof(usb_dma), native.status.dma_address_width)) {
            fail(QCOM_USB_DEBUG_DMA_WIDTH_UNSUPPORTED, 0);
            if (QUD_DMA_BYPASS_BANK) (void)restore_bypass(); else (void)restore_identity();
            goto out;
        }
        dma_device = native.status.dma_pa;
        diag_checkpoint(QCOM_USB_DEBUG_DIAG_VERIFY_DOMAIN);
    }
    if (native.status.dma_mode == QCOM_USB_DEBUG_DMA_NONE) {
        domain_result = QcomUsbDomainInstall(&native.domain_platform, usb_tables, native.status.tables_pa,
                                             sizeof(usb_tables), native.status.dma_pa, sizeof(usb_dma), &native.lease);
        native.status.domain_result = (uint32_t)domain_result;
        native.status.domain_stage = native.lease.stage;
        native.status.domain_bank = native.lease.cb;
        native.status.domain_slot = native.lease.index;
        native.status.domain_asid = native.lease.asid;
        native.status.domain_last_address = native.lease.last_address;
        native.status.domain_last_expected = native.lease.last_expected;
        native.status.domain_last_readback = native.lease.last_readback;
        native.status.dma_lease_active = native.lease.active;
        if (domain_result != QusbDomainOkay) {
            fail(QCOM_USB_DEBUG_DMA_REFUSED, 0); (void)restore_lease(); goto out;
        }
        diag_checkpoint(QCOM_USB_DEBUG_DIAG_VERIFY_DOMAIN);
        {
            QUSB_U32 sctlr, s2cr;
            if (!native.lease.active || native.status.io_failed ||
                native.lease.iova != native.status.dma_iova ||
                native.lease.dma_pa != native.status.dma_pa || native.lease.table_pa != native.status.tables_pa ||
                !in_range(native.lease.cb_base, QUSB_SMMU_BASE, QUSB_SMMU_BYTES) ||
                native.lease.index >= native.lease.stream_count ||
                !physical_read(0, native.lease.cb_base, &sctlr) || !(sctlr & 1u) ||
                !physical_read(0, QUSB_SMMU_BASE + 0xc00u + 4u * native.lease.index, &s2cr) ||
                ((s2cr >> 16) & 3u) != 0u || (s2cr & 0xffu) != native.lease.cb) {
                fail(QCOM_USB_DEBUG_DOMAIN_STATE_INVALID, 0); (void)restore_lease(); goto out;
            }
        }
        native.status.dma_mode = QCOM_USB_DEBUG_DMA_PRIVATE_TRANSLATED;
    }
#if QUD_SM8750_PHY_WAKE
    if (!sm8750_phy_woken) {
        QCOM_SM8750_PHY_DIAG wake_diag;
        int wake_res = sm8750_wake_phy(flags, &wake_diag);
        native.status.prepare_result = (uint32_t)wake_res;
        native.status.prepare_stage = wake_diag.stage;
        native.status.prepare_readback = wake_res ? wake_diag.last_readback : wake_diag.final_pipe_cbcr;
        if (wake_res != QSM8750_PHY_OK) {
            native.status.trace_a = (uint32_t)wake_diag.suberror;
            native.status.trace_b = wake_diag.init_ss_pcs;
            fail(QCOM_USB_DEBUG_PREPARE_FAILED, -wake_res);
            (void)restore_after_failure();
            ret = 0;
            goto out;
        }
    }
#endif
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_VBUS);
    if (!acquire_phy()) {
        fail(QCOM_USB_DEBUG_PHY_LEASE_FAILED, 0); (void)restore_after_failure(); goto out;
    }
    if (!acquire_vbus()) {
        fail(QCOM_USB_DEBUG_VBUS_FAILED, 0); (void)restore_after_failure(); goto out;
    }
    bytes_zero(&platform, sizeof(platform));
    platform.read32 = core_read; platform.write32 = core_write;
    platform.delay_us = delay_us; platform.dma_sync = dma_sync;
    platform.barrier = barrier; platform.trace = core_trace;
    native.core = (struct dwc3 *)(void *)usb_context;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_CORE_INIT);
    ret = dwc3_init(usb_context, sizeof(usb_context), &platform, &identity, usb_dma,
                         dma_device, sizeof(usb_dma));
    if (ret || native.status.io_failed) {
        fail(QCOM_USB_DEBUG_CORE_INIT_FAILED, ret); (void)restore_after_failure(); ret = 0; goto out;
    }
    native.core_initialized = 1;
    {
        static const char banner[] = "QCOM XNU USB CDC ACM v2 (dual-port)\n";
        (void)backlog_write(banner, sizeof(banner) - 1);
        ncm_log_init_diag_owned();
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_CORE_START);
    ret = dwc3_start(native.core);
    if (ret || native.status.io_failed) {
        fail(QCOM_USB_DEBUG_CORE_START_FAILED, ret);
        (void)restore_after_failure(); ret = 0; goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_CORE_STARTED);
    usb_diag_polling = 1;
    /* Let the host complete EP0 enumeration before early kernel startup can
     * reach a path with no more log output. Once-per-character polling alone
     * may stop before the host has even requested the device descriptor.
     * This is bounded without installing an asynchronous worker or IRQ. */
    {
        uint64_t start = counter();
        unsigned int attempts = 50000u;
        int ncm_fallback_done = 0;
        while (attempts-- && counter() - start < frequency * 5u) {
            int events;
            (void)backlog_drain_owned();
            events = dwc3_poll(native.core, 64);
            native.status.poll_calls++;
            native.status.last_poll_events = events < 0 ? 0u : (uint32_t)events;
            if (events < 0 || native.status.io_failed) {
                /* Self-healing COM6/COM7 hard-isolation: if any unexpected early-boot
                 * USB failure occurs while 3rd-IAD NCM is enabled, log exact register
                 * telemetry to COM6 backlog and cleanly re-enumerate in 2-IAD mode. */
                if (events < 0 && !native.status.io_failed &&
                    dwc3_ncm_enabled(native.core) && !ncm_fallback_done) {
                    struct dwc3_snapshot snap;
                    struct dwc3_ncm_stats nst;
                    char fb[224];
                    char *p;
                    dwc3_snapshot(native.core, &snap);
                    dwc3_ncm_get_stats(native.core, &nst);
                    p = append_text(fb, "QCOM USB NCM fallback: err=");
                    p = append_signed(p, events);
                    p = append_text(p, " ev=");
                    p = append_hex32(p, snap.last_event);
                    p = append_text(p, " tr=");
                    p = append_decimal(p, native.status.last_trace);
                    *p++ = '(';
                    p = append_hex32(p, native.status.trace_a);
                    *p++ = ',';
                    p = append_hex32(p, native.status.trace_b);
                    p = append_text(p, ") req=");
                    p = append_hex32(p, nst.last_setup_req);
                    p = append_text(p, " -> 2-IAD\n");
                    (void)backlog_write(fb, (size_t)(p - fb));
                    (void)dwc3_stop(native.core);
                    if (dwc3_init_flags(usb_context, sizeof(usb_context), &platform, &identity,
                                        usb_dma, dma_device, sizeof(usb_dma),
                                        DWC3_INIT_FLAG_NO_NCM | DWC3_INIT_FLAG_NO_MTP) == 0 &&
                        !native.status.io_failed &&
                        dwc3_start(native.core) == 0) {
                        __atomic_store_n(&usb_ncm_fallback_locked, 1u, __ATOMIC_RELEASE);
                        ncm_fallback_done = 1;
                        start = counter();
                        attempts = 50000u;
                        continue;
                    }
                }
                usb_diag_polling = 0;
                fail(QCOM_USB_DEBUG_CORE_POLL_FAILED, events);
                (void)restore_after_failure(); ret = 0; goto out;
            }
            if (native.status.poll_calls == 1u) diag_checkpoint(QCOM_USB_DEBUG_DIAG_FIRST_POLL);
            if (dwc3_ready(native.core)) break;
            delay_us(0, 100);
        }
    }
    usb_diag_polling = 0;
    if (usb_diag_mode >= 201u && usb_diag_mode <= 203u) diag_reset(12);
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_ENUM_DONE);
    data_reset_cached_owned();
    ncm_sync_init_owned();
    mtp_sync_init_owned();
    native.status.phase = QCOM_USB_DEBUG_ACTIVE;
    __atomic_store_n(&usb_pcpu_enabled, 1u, __ATOMIC_RELEASE);
    ret = 1;
out:
    buffer_status_owned();
    release(flags);
    if (usb_diag_enabled && native.status.phase == QCOM_USB_DEBUG_REFUSED)
        diag_reset(12u + 4u * native.status.error);
    return ret;
}

static int poll_owned_ex(unsigned int *log_moved_out)
{
    int ret;
    unsigned int log_moved;
    if (log_moved_out) *log_moved_out = 0u;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE) != 0u) return 0;
    log_moved = backlog_drain_owned();
    if (log_moved_out) *log_moved_out = log_moved;
    loss_notice_owned();
    ret = dwc3_poll(native.core, 16u);
    native.status.poll_calls++;
    native.status.last_poll_events = ret < 0 ? 0u : (uint32_t)ret;
    buffer_status_owned();
    if (ret < 0 || native.status.io_failed) {
        native.status.core_result = ret;
        native.status.error = native.deadline_active && native.deadline_expired ? QCOM_USB_DEBUG_DEADLINE_EXPIRED :
                                                      QCOM_USB_DEBUG_CORE_POLL_FAILED;
        native.status.phase = QCOM_USB_DEBUG_IO_FAILED;
        return 0;
    }
    return 1;
}
static int poll_owned(void)
{
    return poll_owned_ex(0);
}
static uint64_t control_mix(uint64_t value)
{
    value ^= value >> 30;
    value *= UINT64_C(0xbf58476d1ce4e5b9);
    value ^= value >> 27;
    value *= UINT64_C(0x94d049bb133111eb);
    value ^= value >> 31;
    return value;
}
static void control_rotate_session_owned(void)
{
    qcom_usb_shot_cancel();
    uint64_t next = 0;
    unsigned int attempt;
    for (attempt = 0; attempt < 4u; attempt++) {
        usb_control_context.seed += UINT64_C(0x9e3779b97f4a7c15);
        next = control_mix(counter() ^ usb_control_context.seed);
        if (!next) next = UINT64_C(0x53584e55314b4559); /* "SXNU1KEY" */
        if (next != usb_control_context.state.session) break;
    }
    /* A transport generation change must never restart sequence numbering in
     * the same session. The bounded fallback also covers a theoretical mix
     * collision with the previous value. */
    if (next == usb_control_context.state.session)
        next = next == UINT64_MAX ? 1u : next + 1u;
    sxnu_control_state_reset(&usb_control_context.state, next,
                             usb_control_context.state.generation);
    sxnu_control_parser_reset(&usb_control_context.parser);
}
static size_t control_reply_queue(const char *reply, size_t bytes)
{
    uint64_t flags;
    int queued = 0;
    if (!reply || !bytes || bytes > SXNU_CONTROL_REPLY_BYTES || !acquire(&flags)) return 0;
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE) {
        unsigned int tries;
        for (tries = 0; tries < 200u && DWC3_TX_BYTES - dwc3_queued(native.core) < bytes + 1u; tries++) {
            if (dwc3_poll(native.core, 16) < 0 || native.status.io_failed) break;
            delay_us(0, 100);
        }
        if (DWC3_TX_BYTES - dwc3_queued(native.core) >= bytes + 1u) {
            control_wire[0] = (uint8_t)'\n';
            bytes_copy(control_wire + 1u, reply, bytes);
            if (dwc3_queue(native.core, control_wire, bytes + 1u) == bytes + 1u) {
                queued = 1;
                (void)dwc3_poll(native.core, 8);
            }
        }
    }
    release(flags);
    if (queued) (void)__atomic_add_fetch(&control_reply_count, 1u, __ATOMIC_RELAXED);
    return queued ? bytes : 0;
}
static size_t control_reply_hello(char *reply, size_t capacity,
                                  const struct sxnu_control_frame *frame)
{
    struct sxnu_control_writer writer;
    sxnu_control_writer_init(&writer, reply, capacity);
    if (!sxnu_control_reply_start(&writer, usb_control_context.state.session, frame->seq,
                                  frame->verb, "OK") ||
        !sxnu_control_writer_text(&writer, " session=") ||
        !sxnu_control_writer_hex(&writer, usb_control_context.state.session,
                                 SXNU_CONTROL_SESSION_HEX) ||
        !sxnu_control_writer_text(&writer, " last_seq=") ||
        !sxnu_control_writer_hex(&writer, usb_control_context.state.last_seq,
                                 SXNU_CONTROL_SEQ_HEX) ||
        !sxnu_control_writer_text(&writer, " control=1")) return 0;
    return sxnu_control_reply_finish(&writer);
}
static size_t control_reply_ping(char *reply, size_t capacity,
                                 const struct sxnu_control_frame *frame,
                                 const struct qcom_usb_debug_status *status)
{
    struct sxnu_control_writer writer;
    sxnu_control_writer_init(&writer, reply, capacity);
    if (!sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, "OK") ||
        !sxnu_control_writer_text(&writer, " rx=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_pending) ||
        !sxnu_control_writer_text(&writer, " rxo=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_overflow) ||
        !sxnu_control_writer_text(&writer, " tx=") ||
        !sxnu_control_writer_decimal(&writer, status->transport_pending) ||
        !sxnu_control_writer_text(&writer, " poll=") ||
        !sxnu_control_writer_decimal(&writer, status->poll_calls)) return 0;
    return sxnu_control_reply_finish(&writer);
}
static size_t control_reply_status(char *reply, size_t capacity,
                                   const struct sxnu_control_frame *frame,
                                   const struct qcom_usb_debug_status *status)
{
    struct sxnu_control_writer writer;
    sxnu_control_writer_init(&writer, reply, capacity);
    if (!sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, "OK") ||
        !sxnu_control_writer_text(&writer, " usb=") ||
        !sxnu_control_writer_decimal(&writer, status->phase) ||
        !sxnu_control_writer_text(&writer, " er=") ||
        !sxnu_control_writer_decimal(&writer, status->error) ||
        !sxnu_control_writer_text(&writer, " rx=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_pending) ||
        !sxnu_control_writer_text(&writer, " rxo=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_overflow) ||
        !sxnu_control_writer_text(&writer, " tx=") ||
        !sxnu_control_writer_decimal(&writer, status->transport_pending) ||
        !sxnu_control_writer_text(&writer, " bp=") ||
        !sxnu_control_writer_decimal(&writer, status->buffer_pending) ||
        !sxnu_control_writer_text(&writer, " bo=") ||
        !sxnu_control_writer_decimal(&writer, status->buffer_overflow) ||
        !sxnu_control_writer_text(&writer, " poll=") ||
        !sxnu_control_writer_decimal(&writer, status->poll_calls) ||
        !sxnu_control_writer_text(&writer, " ev=") ||
        !sxnu_control_writer_decimal(&writer, status->last_poll_events) ||
        !sxnu_control_writer_text(&writer, " gen=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_generation) ||
        !sxnu_control_writer_text(&writer, " rej=") ||
        !sxnu_control_writer_decimal(&writer, status->control_rejected)) return 0;
    return sxnu_control_reply_finish(&writer);
}
static size_t control_reply_reboot(char *reply, size_t capacity,
                                   const struct sxnu_control_frame *frame,
                                   const char *status, const char *reason)
{
    struct sxnu_control_writer writer;
    sxnu_control_writer_init(&writer, reply, capacity);
    if (!sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, status) ||
        !sxnu_control_writer_text(&writer, " state=") ||
        !sxnu_control_writer_text(&writer, reason)) return 0;
    return sxnu_control_reply_finish(&writer);
}
static void control_handle_frame(const struct sxnu_control_frame *frame,
                                 const struct qcom_usb_debug_status *status,
                                 uint32_t generation)
{
    enum sxnu_control_verb accepted = sxnu_control_accept(&usb_control_context.state, frame);
    char *reply = control_reply_buf;
    const size_t reply_cap = sizeof(control_reply_buf);
    size_t reply_bytes = 0;
    int queued = 0;
    int reboot_accepted = 0;
    size_t shot_bytes = 0;

    if (accepted == SXNU_CONTROL_VERB_INVALID) {
        (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        return;
    }
    switch (accepted) {
    case SXNU_CONTROL_VERB_HELLO:
        reply_bytes = control_reply_hello(reply, reply_cap, frame);
        break;
    case SXNU_CONTROL_VERB_PING:
        reply_bytes = control_reply_ping(reply, reply_cap, frame, status);
        break;
    case SXNU_CONTROL_VERB_STATUS:
        reply_bytes = control_reply_status(reply, reply_cap, frame, status);
        break;
    case SXNU_CONTROL_VERB_SCREENSHOT: {
        struct qcom_usb_screenshot_info info;
        struct sxnu_control_writer writer;
        int result = __atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) ?
                     -3 : qcom_usb_shot_capture(frame->seq);
        if (result != 1 || !qcom_usb_shot_info(&info)) {
            reply_bytes = control_reply_reboot(reply, reply_cap, frame, "ERR",
                result == -1 ? "unavailable" : result == -3 ? "busy" : "capture-failed");
            break;
        }
        sxnu_control_writer_init(&writer, reply, reply_cap);
        (void)sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, "OK");
        (void)sxnu_control_writer_text(&writer, " state=ready width=");
        (void)sxnu_control_writer_decimal(&writer, info.width);
        (void)sxnu_control_writer_text(&writer, " height=");
        (void)sxnu_control_writer_decimal(&writer, info.height);
        (void)sxnu_control_writer_text(&writer, " bytes=");
        (void)sxnu_control_writer_decimal(&writer, info.bytes);
        (void)sxnu_control_writer_text(&writer, " encoded=");
        (void)sxnu_control_writer_decimal(&writer, info.encoded_bytes);
        (void)sxnu_control_writer_text(&writer, " crc32=");
        (void)sxnu_control_writer_hex(&writer, info.crc32, 8);
        (void)sxnu_control_writer_text(&writer, " frame=");
        (void)sxnu_control_writer_decimal(&writer, info.frame);
        (void)sxnu_control_writer_text(&writer, info.rle ? " encoding=rle" : " encoding=rgb");
        reply_bytes = sxnu_control_reply_finish(&writer);
        break;
    }
    case SXNU_CONTROL_VERB_SHOTNEXT: {
        struct qcom_usb_screenshot_info info;
        struct sxnu_control_writer writer;
        uint8_t chunk[QUD_SCREENSHOT_CHUNK];
        uint32_t offset;
        if (!qcom_usb_shot_info(&info)) {
            reply_bytes = control_reply_reboot(reply, reply_cap, frame, "ERR", "noimage");
            break;
        }
        shot_bytes = qcom_usb_shot_peek(chunk, sizeof(chunk), &offset);
        if (!shot_bytes) {
            reply_bytes = control_reply_reboot(reply, reply_cap, frame, "ERR", "done");
            break;
        }
        sxnu_control_writer_init(&writer, reply, reply_cap);
        (void)sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, "OK");
        (void)sxnu_control_writer_text(&writer, " state=data frame=");
        (void)sxnu_control_writer_decimal(&writer, info.frame);
        (void)sxnu_control_writer_text(&writer, " offset=");
        (void)sxnu_control_writer_decimal(&writer, offset);
        (void)sxnu_control_writer_text(&writer, " data=");
        for (size_t i = 0; i < shot_bytes; ++i)
            (void)sxnu_control_writer_hex(&writer, chunk[i], 2);
        reply_bytes = sxnu_control_reply_finish(&writer);
        break;
    }
    case SXNU_CONTROL_VERB_REBOOT:
        if (!__atomic_load_n(&control_hook_owned, __ATOMIC_ACQUIRE))
            reply_bytes = control_reply_reboot(reply, reply_cap, frame, "ERR", "nohook");
        else if (__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) ||
                 __atomic_load_n(&control_reboot_taken, __ATOMIC_ACQUIRE))
            reply_bytes = control_reply_reboot(reply, reply_cap, frame, "ERR", "busy");
        else {
            reply_bytes = control_reply_reboot(reply, reply_cap, frame, "OK", "queued");
            reboot_accepted = 1;
        }
        break;
    default:
        return;
    }
    if (!reply_bytes) {
        (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        return;
    }
    queued = control_reply_queue(reply, reply_bytes) == reply_bytes;
    if (!queued || !sxnu_control_commit(&usb_control_context.state, frame, accepted)) {
        (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        return;
    }
    if (shot_bytes) (void)qcom_usb_shot_commit(shot_bytes);
    if (accepted == SXNU_CONTROL_VERB_REBOOT && reboot_accepted) {
        qcom_usb_shot_cancel();
        __atomic_store_n(&control_reboot_seq, frame->seq, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_session, frame->session, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_generation, generation, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_taken, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_armed, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_requested, 1u, __ATOMIC_RELEASE);
    }
}
static void control_service(const uint8_t *bytes, size_t count, uint32_t generation,
                            const struct qcom_usb_debug_status *status)
{
    size_t i;
    if (!__atomic_load_n(&control_enabled, __ATOMIC_ACQUIRE)) return;
    if (generation != usb_control_context.state.generation) {
        usb_control_context.state.generation = generation;
        control_rotate_session_owned();
    }
    for (i = 0; i < count; i++) {
        char line[SXNU_CONTROL_FRAME_BYTES];
        size_t line_bytes = 0;
        int complete = sxnu_control_parser_feed(&usb_control_context.parser, bytes[i], line,
                                                 sizeof(line), &line_bytes);
        if (complete > 0) {
            struct sxnu_control_frame frame;
            if (sxnu_control_parse(line, line_bytes, &frame))
                control_handle_frame(&frame, status, generation);
            else
                (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        } else if (complete < 0) {
            (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        }
    }
}
int qcom_usb_debug_control_start(void)
{
    uint64_t flags;
    unsigned int expected = 0;
    int (*halt_expected)(unsigned int) = 0;
    int installed;
    if (!__atomic_compare_exchange_n(&control_started, &expected, 1u, 0,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return __atomic_load_n(&control_started, __ATOMIC_ACQUIRE) == 2u;
    if (!acquire(&flags)) {
        __atomic_store_n(&control_started, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) {
        release(flags);
        __atomic_store_n(&control_started, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    usb_control_context.seed = counter() ^
                               ((uint64_t)native.status.counter_frequency << 32) ^
                               UINT64_C(0x53584e554354524c);
    usb_control_context.state.generation = dwc3_rx_generation(native.core);
    control_rotate_session_owned();
    release(flags);
#if QUD_LOADER_RETURN_REBOOT
    (void)halt_expected;
    installed = 1;
#else
    installed = QUD_PSCI_SMC_RESET &&
                __atomic_compare_exchange_n(&PE_halt_restart, &halt_expected,
                  qcom_usb_control_halt_restart, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
#endif
    __atomic_store_n(&control_hook_owned, installed ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&control_enabled, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&control_started, 2u, __ATOMIC_RELEASE);
    return 1;
}
int qcom_usb_debug_control_take_reboot(void)
{
    unsigned int expected = 0;
    unsigned int claimed;
    if (!__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE)) return 0;
    if (!__atomic_compare_exchange_n(&control_reboot_taken, &expected, 1u, 0,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return 0;
    if (__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE)) return 1;
    /* A concurrent failure cleared the request after the initial load. Release
     * our now-empty claim so a later acknowledged REBOOT is not left busy. */
    claimed = 1u;
    (void)__atomic_compare_exchange_n(&control_reboot_taken, &claimed, 0u, 0,
                                      __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    return 0;
}
int qcom_usb_debug_control_arm_reboot(void)
{
    uint64_t flags;
    uint32_t generation;
    int armed = 0;
    if (!__atomic_load_n(&control_hook_owned, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&control_reboot_taken, __ATOMIC_ACQUIRE) || !acquire(&flags)) return 0;
    generation = __atomic_load_n(&control_reboot_generation, __ATOMIC_ACQUIRE);
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE && native.core_initialized &&
        dwc3_rx_generation(native.core) == generation) {
        __atomic_store_n(&control_reboot_armed, 1u, __ATOMIC_RELEASE);
        armed = 1;
    }
    release(flags);
    return armed;
}
void qcom_usb_debug_control_reboot_failed(int result)
{
    struct sxnu_control_frame frame;
    struct sxnu_control_writer writer;
    char reply[SXNU_CONTROL_REPLY_BYTES];
    unsigned int requested;
    requested = __atomic_exchange_n(&control_reboot_requested, 0u, __ATOMIC_ACQ_REL);
    __atomic_store_n(&control_reboot_taken, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&control_reboot_armed, 0u, __ATOMIC_RELEASE);
    if (!requested) return;
    (void)__atomic_add_fetch(&control_failures, 1u, __ATOMIC_RELAXED);
    frame.session = __atomic_load_n(&control_reboot_session, __ATOMIC_RELAXED);
    frame.seq = __atomic_load_n(&control_reboot_seq, __ATOMIC_RELAXED);
    frame.verb = SXNU_CONTROL_VERB_REBOOT;
    frame.crc = 0;
    sxnu_control_writer_init(&writer, reply, sizeof(reply));
    if (sxnu_control_reply_start(&writer, frame.session, frame.seq, frame.verb, "ERR") &&
        sxnu_control_writer_text(&writer, " state=reboot result=") &&
        sxnu_control_writer_signed(&writer, result)) {
        size_t bytes = sxnu_control_reply_finish(&writer);
        if (bytes) (void)control_reply_queue(reply, bytes);
    }
}
int qcom_usb_debug_wait_drained(unsigned int timeout_ms)
{
    uint64_t start, ticks;
    if (timeout_ms > 10000u) timeout_ms = 10000u;
    if (!timeout_ms || !native.status.counter_frequency) return 0;
    start = counter();
    ticks = native.status.counter_frequency * timeout_ms / 1000u;
    for (;;) {
        uint64_t flags;
        int pending;
        if (!acquire(&flags)) return 0;
        if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !poll_owned()) {
            release(flags);
            return 0;
        }
        buffer_status_owned();
        pending = native.status.buffer_pending != 0 || native.status.transport_pending != 0;
        release(flags);
        if (!pending) return 1;
        if (counter() - start >= ticks) return 0;
        delay_us(0, 1000);
    }
}
size_t qcom_usb_debug_write(const void *bytes, size_t count)
{
    uint64_t flags;
    size_t accepted = 0;
    if (!bytes || !count || native.status.phase == QCOM_USB_DEBUG_DISABLED ||
        native.status.phase == QCOM_USB_DEBUG_STOPPED) return 0;
    accepted = backlog_write(bytes, count);
    if (__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE)) return accepted;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !acquire(&flags)) return accepted;
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE) {
        if (usb_diag_enabled || !__atomic_load_n(&usb_irq_armed, __ATOMIC_ACQUIRE) ||
            dwc3_event_pending_bytes(native.core) == 0u) {
            (void)poll_owned();
        }
        /* Explicit diagnostic mode uses a 1ms flush window for a ready host so
         * the last character remains observable if a later kernel path
         * stops servicing USB. One bounded core operation may extend it.
         * No-host and normal mode remain nonblocking. */
        if (usb_diag_enabled && native.status.phase == QCOM_USB_DEBUG_ACTIVE && dwc3_ready(native.core)) {
            uint64_t start = counter();
            unsigned int attempts = 128u;
            while (attempts-- && (dwc3_queued(native.core) || backlog_pending_total()) &&
                   counter() - start < native.status.counter_frequency / 1000u) {
                if (!poll_owned()) break;
                delay_us(0, 10);
            }
        }
    }
    release(flags); return accepted;
}
/* ---- Pure Wave-4 line-buffered console USB poll helper (host-testable, FP_ARITH=0) ---- */
static inline int qcom_usb_putc_should_poll(char c, unsigned int diag_enabled, size_t pending_bytes)
{
    return (c == '\n' || diag_enabled != 0u || pending_bytes >= 256u) ? 1 : 0;
}
/* ---- End Wave-4 line-buffered console USB poll helper ---- */

void qcom_usb_debug_putc(char c)
{
    uint64_t flags;
    if (native.status.phase == QCOM_USB_DEBUG_DISABLED ||
        native.status.phase == QCOM_USB_DEBUG_STOPPED) return;
    (void)backlog_write(&c, 1);
    if (__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE)) return;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) return;
    if (!qcom_usb_putc_should_poll(c, usb_diag_enabled, backlog_pending_total())) return;
    if (!acquire(&flags)) return;
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE) {
        if (usb_diag_enabled || !__atomic_load_n(&usb_irq_armed, __ATOMIC_ACQUIRE) ||
            dwc3_event_pending_bytes(native.core) == 0u) {
            (void)poll_owned();
        }
        if (usb_diag_enabled && native.status.phase == QCOM_USB_DEBUG_ACTIVE && dwc3_ready(native.core)) {
            uint64_t start = counter();
            unsigned int attempts = 128u;
            while (attempts-- && (dwc3_queued(native.core) || backlog_pending_total()) &&
                   counter() - start < native.status.counter_frequency / 1000u) {
                if (!poll_owned()) break;
                delay_us(0, 10);
            }
        }
    }
    release(flags);
}

/* ---- High-speed Port 1 cross-CPU lock-free SPSC rings (512 KiB each) ---- */
#define QUD_DATA_RING_BYTES 524288u
#define QUD_DATA_RING_MASK  (QUD_DATA_RING_BYTES - 1u)

struct qud_spsc {
    uint8_t buf[QUD_DATA_RING_BYTES];
    uint32_t head; /* producer writes */
    uint32_t tail; /* consumer reads */
};

static struct qud_spsc usb_data_rx_spsc;
static struct qud_spsc usb_data_tx_spsc;
static uint8_t usb_data_stage[32768] __attribute__((aligned(64)));
static volatile uint32_t usb_data_rx_floor;
static volatile uint32_t usb_data_ready_flag;
static volatile uint32_t usb_data_gen_cached;
static volatile uint32_t usb_data_speed_mbps_cached;
static volatile uint32_t usb_data_mps_cached;
static volatile uint32_t usb_data_trb_max_cached;
static volatile uint32_t usb_data_ep_in_act_cached;
static volatile uint32_t usb_data_ep_out_act_cached;
static volatile uint32_t usb_data_zlp_pend_cached;
static volatile uint32_t usb_data_dwc_rx_pend_cached;
static volatile uint32_t usb_data_dwc_tx_pend_cached;
static volatile uint32_t usb_data_dwc_tx_free_cached;
static volatile uint32_t usb_data_tx_can_submit_flag;
static volatile uint32_t usb_data_tx_has_room_flag;
static volatile uint64_t usb_data_rx_bytes_cached;
static volatile uint64_t usb_data_tx_bytes_cached;
static volatile uint64_t usb_data_tx_chunks_cached;
static volatile uint64_t usb_data_tx_zlp_cached;
static volatile uint64_t usb_data_tx_err_cached;
static volatile uint64_t usb_data_rx_err_cached;
static volatile uint64_t usb_data_rx_ovf_cached;
static uint64_t usb_data_prev_rx_bytes;
static uint64_t usb_data_prev_tx_bytes;
static uint64_t usb_data_prev_tx_zlp;
static volatile uint64_t usb_data_burst_until;
static qcom_usb_data_callback usb_data_on_io_cb;
static qcom_usb_data_callback usb_data_wake_worker_cb;

static void qud_fast_copy(void *dst, const void *src, size_t n)
{
    uint8_t *d = dst;
    const uint8_t *s = src;
    while (n >= 8u) {
        uint64_t v;
        __builtin_memcpy(&v, s, sizeof(v));
        __builtin_memcpy(d, &v, sizeof(v));
        d += 8u; s += 8u; n -= 8u;
    }
    while (n--) *d++ = *s++;
}

static size_t spsc_used(const struct qud_spsc *r)
{
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    return (size_t)(h - t);
}

static size_t spsc_free(const struct qud_spsc *r)
{
    return QUD_DATA_RING_BYTES - spsc_used(r);
}

static size_t spsc_push(struct qud_spsc *r, const uint8_t *src, size_t count)
{
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_RELAXED);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    uint32_t avail = QUD_DATA_RING_BYTES - (h - t);
    uint32_t n = count < avail ? (uint32_t)count : avail;
    if (!n) return 0;
    uint32_t pos = h & QUD_DATA_RING_MASK;
    uint32_t first = QUD_DATA_RING_BYTES - pos;
    if (first > n) first = n;
    qud_fast_copy(r->buf + pos, src, first);
    if (n > first) qud_fast_copy(r->buf, src + first, n - first);
    __atomic_store_n(&r->head, h + n, __ATOMIC_RELEASE);
    return n;
}

static size_t spsc_pop(struct qud_spsc *r, uint8_t *dst, size_t count)
{
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t avail = h - t;
    uint32_t n = count < avail ? (uint32_t)count : avail;
    if (!n) return 0;
    uint32_t pos = t & QUD_DATA_RING_MASK;
    uint32_t first = QUD_DATA_RING_BYTES - pos;
    if (first > n) first = n;
    qud_fast_copy(dst, r->buf + pos, first);
    if (n > first) qud_fast_copy(dst + first, r->buf, n - first);
    __atomic_store_n(&r->tail, t + n, __ATOMIC_RELEASE);
    return n;
}

static void data_rx_apply_floor_consumer(void)
{
    uint32_t t = __atomic_load_n(&usb_data_rx_spsc.tail, __ATOMIC_RELAXED);
    uint32_t fl = __atomic_load_n(&usb_data_rx_floor, __ATOMIC_ACQUIRE);
    if ((int32_t)(fl - t) > 0) {
        __atomic_store_n(&usb_data_rx_spsc.tail, fl, __ATOMIC_RELEASE);
    }
}

static size_t data_rx_pending_effective(void)
{
    uint32_t h = __atomic_load_n(&usb_data_rx_spsc.head, __ATOMIC_ACQUIRE);
    uint32_t t = __atomic_load_n(&usb_data_rx_spsc.tail, __ATOMIC_ACQUIRE);
    uint32_t fl = __atomic_load_n(&usb_data_rx_floor, __ATOMIC_ACQUIRE);
    if ((int32_t)(fl - t) > 0 && (int32_t)(h - fl) >= 0) {
        t = fl;
    }
    return (size_t)(h - t);
}

void qcom_usb_data_set_callbacks(qcom_usb_data_callback on_io, qcom_usb_data_callback wake_worker)
{
    __atomic_store_n(&usb_data_on_io_cb, on_io, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_wake_worker_cb, wake_worker, __ATOMIC_RELEASE);
}

size_t qcom_usb_data_read(void *bytes, size_t count)
{
    if (!bytes || !count) return 0;
    data_rx_apply_floor_consumer();
    size_t got = spsc_pop(&usb_data_rx_spsc, (uint8_t *)bytes, count);
    if (got) {
        qcom_usb_data_callback wake = __atomic_load_n(&usb_data_wake_worker_cb, __ATOMIC_ACQUIRE);
        if (wake) wake();
    }
    return got;
}

size_t qcom_usb_data_write(const void *bytes, size_t count)
{
    if (!bytes || !count) return 0;
    size_t put = spsc_push(&usb_data_tx_spsc, (const uint8_t *)bytes, count);
    if (put) {
        qcom_usb_data_callback wake = __atomic_load_n(&usb_data_wake_worker_cb, __ATOMIC_ACQUIRE);
        if (wake) wake();
    }
    return put;
}

size_t qcom_usb_data_rx_pending(void) { return data_rx_pending_effective(); }
size_t qcom_usb_data_tx_free(void)    { return spsc_free(&usb_data_tx_spsc); }
int qcom_usb_data_ready(void)         { return (int)__atomic_load_n(&usb_data_ready_flag, __ATOMIC_ACQUIRE); }
uint32_t qcom_usb_data_generation(void) { return __atomic_load_n(&usb_data_gen_cached, __ATOMIC_ACQUIRE); }

void qcom_usb_data_flush_rx(void)
{
    uint32_t h = __atomic_load_n(&usb_data_rx_spsc.head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&usb_data_rx_spsc.tail, h, __ATOMIC_RELEASE);
}

void qcom_usb_data_get_stats(struct qcom_usb_data_stats *out)
{
    if (!out) return;
    bytes_zero(out, sizeof(*out));
    out->ready = __atomic_load_n(&usb_data_ready_flag, __ATOMIC_ACQUIRE);
    out->generation = __atomic_load_n(&usb_data_gen_cached, __ATOMIC_ACQUIRE);
    out->speed_mbps = __atomic_load_n(&usb_data_speed_mbps_cached, __ATOMIC_ACQUIRE);
    out->max_packet = __atomic_load_n(&usb_data_mps_cached, __ATOMIC_ACQUIRE);
    out->tx_trb_max = __atomic_load_n(&usb_data_trb_max_cached, __ATOMIC_ACQUIRE);
    out->ep_in_active = __atomic_load_n(&usb_data_ep_in_act_cached, __ATOMIC_ACQUIRE);
    out->ep_out_active = __atomic_load_n(&usb_data_ep_out_act_cached, __ATOMIC_ACQUIRE);
    out->zlp_pending = __atomic_load_n(&usb_data_zlp_pend_cached, __ATOMIC_ACQUIRE);
    out->irq_armed = __atomic_load_n(&usb_irq_armed, __ATOMIC_ACQUIRE);
    out->suspended = __atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE);
    out->rx_spsc_used = (uint32_t)data_rx_pending_effective();
    out->tx_spsc_used = (uint32_t)spsc_used(&usb_data_tx_spsc);
    out->tx_spsc_free = (uint32_t)spsc_free(&usb_data_tx_spsc);
    out->dwc_rx_pending = __atomic_load_n(&usb_data_dwc_rx_pend_cached, __ATOMIC_ACQUIRE);
    out->dwc_tx_pending = __atomic_load_n(&usb_data_dwc_tx_pend_cached, __ATOMIC_ACQUIRE);
    out->dwc_tx_free = __atomic_load_n(&usb_data_dwc_tx_free_cached, __ATOMIC_ACQUIRE);
    out->rx_bytes = __atomic_load_n(&usb_data_rx_bytes_cached, __ATOMIC_RELAXED);
    out->tx_bytes = __atomic_load_n(&usb_data_tx_bytes_cached, __ATOMIC_RELAXED);
    out->tx_chunks = __atomic_load_n(&usb_data_tx_chunks_cached, __ATOMIC_RELAXED);
    out->tx_zlp = __atomic_load_n(&usb_data_tx_zlp_cached, __ATOMIC_RELAXED);
    out->tx_errors = __atomic_load_n(&usb_data_tx_err_cached, __ATOMIC_RELAXED);
    out->rx_errors = __atomic_load_n(&usb_data_rx_err_cached, __ATOMIC_RELAXED);
    out->rx_overflow = __atomic_load_n(&usb_data_rx_ovf_cached, __ATOMIC_RELAXED);
}

/* Minimal early-boot Port 1 cache init: zero calls into dwc3_data_get_stats() during
 * STARTUP_SUB_KPRINTF so COM6 early-boot execution stays strictly isolated. */
static void data_reset_cached_owned(void)
{
    __atomic_store_n(&usb_data_ready_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_gen_cached, usb_resume_epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_speed_mbps_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_mps_cached, 512u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_trb_max_cached, 4096u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_ep_in_act_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_ep_out_act_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_zlp_pend_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_rx_pend_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_tx_pend_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_tx_free_cached, DWC3_DATA_TX_BYTES, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_tx_can_submit_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_tx_has_room_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_rx_floor, __atomic_load_n(&usb_data_rx_spsc.head, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
    usb_data_prev_rx_bytes = 0u;
    usb_data_prev_tx_bytes = 0u;
    usb_data_prev_tx_zlp = 0u;
}

static void data_sync_init_owned(void)
{
    struct dwc3_data_stats dst;
    if (!native.core_initialized) return;
    dwc3_data_get_stats(native.core, &dst);
    __atomic_store_n(&usb_data_ready_flag, dst.ready, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_gen_cached, dst.generation + usb_resume_epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_speed_mbps_cached, dwc3_link_speed_mbps(native.core), __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_mps_cached, dst.max_packet, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_trb_max_cached, dst.tx_trb_max, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_ep_in_act_cached, dst.ep_in_active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_ep_out_act_cached, dst.ep_out_active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_zlp_pend_cached, dst.zlp_pending, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_rx_pend_cached, dst.rx_pending, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_tx_pend_cached, dst.tx_pending, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_tx_free_cached, dst.tx_free, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_tx_can_submit_flag, dwc3_data_tx_can_submit(native.core) ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_tx_has_room_flag, dst.tx_free > 0u ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_rx_floor, __atomic_load_n(&usb_data_rx_spsc.head, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
    usb_data_prev_rx_bytes = dst.rx_bytes;
    usb_data_prev_tx_bytes = dst.tx_bytes;
    usb_data_prev_tx_zlp = dst.tx_zlp;
}

static void data_mark_down_owned(void)
{
    uint32_t dh = __atomic_load_n(&usb_data_tx_spsc.head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&usb_data_tx_spsc.tail, dh, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_rx_floor, __atomic_load_n(&usb_data_rx_spsc.head, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_ready_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_ep_in_act_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_ep_out_act_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_zlp_pend_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_rx_pend_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_tx_pend_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_tx_free_cached, DWC3_DATA_TX_BYTES, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_tx_can_submit_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_tx_has_room_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_burst_until, 0u, __ATOMIC_RELEASE);
}

/* Fast-path pre-poll Port 1 TX staging: strict 2-load no-op during early boot and whenever
 * COM7 is idle or has no pending TX SPSC data (preserves COM6 poll_owned_ex() call order),
 * while staging active 200 KiB+ COM7 TX before dwc3_poll() handles XFERCOMPLETE so no
 * spurious mid-stream ZLP fires. Skips staging if generation rolled over so post-poll
 * service_data_pipe_owned() flushes stale pre-reconnect bytes cleanly. */
static unsigned int data_stage_tx_prepoll_owned(void)
{
    unsigned int moved = 0u;
    if (!native.core_initialized || !dwc3_data_ready(native.core) ||
        spsc_used(&usb_data_tx_spsc) == 0u)
        return 0u;
    if (dwc3_data_rx_generation(native.core) + usb_resume_epoch !=
        __atomic_load_n(&usb_data_gen_cached, __ATOMIC_RELAXED))
        return 0u;
    for (unsigned int step = 0u; step < 4u; step++) {
        size_t tx_avail = spsc_used(&usb_data_tx_spsc);
        size_t dwc_room = dwc3_data_tx_free(native.core);
        size_t chunk = tx_avail < dwc_room ? tx_avail : dwc_room;
        if (chunk > sizeof(usb_data_stage)) chunk = sizeof(usb_data_stage);
        if (!chunk) break;
        size_t got = spsc_pop(&usb_data_tx_spsc, usb_data_stage, chunk);
        if (!got) break;
        (void)dwc3_data_write(native.core, usb_data_stage, got);
        moved = 1u;
    }
    return moved;
}

/* Service Port 1 SPSC <-> DWC3 inside acquire() on boot CPU. Returns 1 if data moved or progressed. */
static unsigned int service_data_pipe_owned(void)
{
    unsigned int moved = 0;
    struct dwc3_data_stats dst;
    uint32_t prev_gen, gen;
    int rdy;
    if (!native.core_initialized) return 0;
    dwc3_data_get_stats(native.core, &dst);
    rdy = dst.ready ? 1 : 0;
    gen = dst.generation + usb_resume_epoch;
    prev_gen = __atomic_load_n(&usb_data_gen_cached, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_data_ready_flag, rdy ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_gen_cached, gen, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_speed_mbps_cached, dwc3_link_speed_mbps(native.core), __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_mps_cached, dst.max_packet, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_trb_max_cached, dst.tx_trb_max, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_rx_bytes_cached, dst.rx_bytes, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_data_tx_bytes_cached, dst.tx_bytes, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_data_tx_chunks_cached, dst.tx_chunks, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_data_tx_zlp_cached, dst.tx_zlp, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_data_tx_err_cached, dst.tx_errors, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_data_rx_err_cached, dst.rx_errors, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_data_rx_ovf_cached, dst.rx_overflow, __ATOMIC_RELAXED);

    /* Fast DTR 1->0->1 / reset generation rollover: drop stale pre-reset RX (via lock-free floor)
     * and stale TX bytes BEFORE staging post-reconnect frames so hotd never reads mixed streams. */
    if (prev_gen != gen) {
        uint32_t rh = __atomic_load_n(&usb_data_rx_spsc.head, __ATOMIC_RELAXED);
        uint32_t th = __atomic_load_n(&usb_data_tx_spsc.head, __ATOMIC_ACQUIRE);
        __atomic_store_n(&usb_data_rx_floor, rh, __ATOMIC_RELEASE);
        if (__atomic_load_n(&usb_data_tx_spsc.tail, __ATOMIC_RELAXED) != th) {
            __atomic_store_n(&usb_data_tx_spsc.tail, th, __ATOMIC_RELEASE);
        }
        moved = 1u;
    }

    /* Count wire-level EP_DATA_IN / EP_DATA_OUT progress even after usb_data_tx_spsc has
     * drained completely into dwc3.data_tx (256 KiB): keeps burst cadence and wakeups live
     * across 200 KiB+ transfers without spinning once the transfer completes. */
    if (dst.tx_bytes != usb_data_prev_tx_bytes ||
        dst.rx_bytes != usb_data_prev_rx_bytes ||
        dst.tx_zlp != usb_data_prev_tx_zlp) {
        usb_data_prev_tx_bytes = dst.tx_bytes;
        usb_data_prev_rx_bytes = dst.rx_bytes;
        usb_data_prev_tx_zlp = dst.tx_zlp;
        moved = 1u;
    }

    /* Move RX: dwc3_data_read -> usb_data_rx_spsc (bounded <= 4 slices so NCM/MTP stay fair) */
    for (unsigned int step = 0u; step < 4u; step++) {
        size_t rx_avail = dwc3_data_rx_pending(native.core);
        size_t spsc_room = spsc_free(&usb_data_rx_spsc);
        size_t chunk = rx_avail < spsc_room ? rx_avail : spsc_room;
        if (chunk > sizeof(usb_data_stage)) chunk = sizeof(usb_data_stage);
        if (!chunk) break;
        size_t got = dwc3_data_read(native.core, usb_data_stage, chunk);
        if (!got) break;
        (void)spsc_push(&usb_data_rx_spsc, usb_data_stage, got);
        moved = 1u;
    }

    /* Move TX: usb_data_tx_spsc -> dwc3_data_write (or drop stale TX if host closed Port 1) */
    if (!rdy) {
        uint32_t h = __atomic_load_n(&usb_data_tx_spsc.head, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&usb_data_tx_spsc.tail, __ATOMIC_RELAXED) != h) {
            __atomic_store_n(&usb_data_tx_spsc.tail, h, __ATOMIC_RELEASE);
            moved = 1u;
        }
    } else {
        for (unsigned int step = 0u; step < 4u; step++) {
            size_t tx_avail = spsc_used(&usb_data_tx_spsc);
            size_t dwc_room = dwc3_data_tx_free(native.core);
            size_t chunk = tx_avail < dwc_room ? tx_avail : dwc_room;
            if (chunk > sizeof(usb_data_stage)) chunk = sizeof(usb_data_stage);
            if (!chunk) break;
            size_t got = spsc_pop(&usb_data_tx_spsc, usb_data_stage, chunk);
            if (!got) break;
            (void)dwc3_data_write(native.core, usb_data_stage, got);
            moved = 1u;
        }
    }

    dwc3_data_get_stats(native.core, &dst);
    __atomic_store_n(&usb_data_ep_in_act_cached, dst.ep_in_active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_ep_out_act_cached, dst.ep_out_active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_zlp_pend_cached, dst.zlp_pending, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_rx_pend_cached, dst.rx_pending, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_tx_pend_cached, dst.tx_pending, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_dwc_tx_free_cached, dst.tx_free, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_tx_can_submit_flag, dwc3_data_tx_can_submit(native.core) ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_data_tx_has_room_flag, dst.tx_free > 0u ? 1u : 0u, __ATOMIC_RELEASE);
    return moved;
}

/* ---- Wave 17/20 3rd IAD: CDC-NCM 1.0 cross-CPU lock-free Ethernet frame rings ---- */
#define QUD_NCM_RING_SLOTS         256u
#define QUD_NCM_RING_MASK          (QUD_NCM_RING_SLOTS - 1u)
#define QUD_NCM_FRAME_CAP          1536u
#define QUD_NCM_PRELINK_HOLD_SLOTS 32u
#define QUD_NCM_COMMIT_MAX_RETRIES 4u

struct qud_ncm_slot {
    uint32_t len;
    uint32_t pad;
    uint8_t  data[QUD_NCM_FRAME_CAP];
};

struct qud_ncm_ring {
    struct qud_ncm_slot slots[QUD_NCM_RING_SLOTS];
    uint32_t head;
    uint32_t tail;
};

static struct qud_ncm_ring usb_ncm_rx_ring;
static struct qud_ncm_ring usb_ncm_tx_ring;
static uint16_t usb_ncm_tx_seq;
static uint64_t usb_ncm_alt0_hold_since;
static uint32_t usb_ncm_tx_commit_retries;
static volatile uint32_t usb_ncm_enabled_flag;
static volatile uint32_t usb_ncm_configured_flag;
static volatile uint32_t usb_ncm_link_flag;
static volatile uint32_t usb_ncm_tx_ready_flag;
static volatile uint32_t usb_ncm_rx_nak_held;
static volatile uint32_t usb_ncm_alt_cached;
static volatile uint32_t usb_ncm_speed_cached;
static volatile uint32_t usb_ncm_ntb_max_cached;
static volatile uint32_t usb_ncm_filter_cached;
static volatile uint32_t usb_ncm_gen_cached;
static volatile uint32_t usb_ncm_txf_cached;
static volatile uint32_t usb_ncm_rsn_cached;
static volatile uint32_t usb_ncm_reqs_cached;
static volatile uint32_t usb_ncm_stalls_cached;
static volatile uint32_t usb_ncm_last_req_cached;
static volatile uint32_t usb_ncm_notif_st_cached;
static volatile uint32_t usb_ncm_ep11_act_cached;
static volatile uint32_t usb_ncm_refresh_pending;
static volatile uint64_t usb_ncm_notif_tx_cached;
static volatile uint64_t usb_ncm_rx_ntbs_cached;
static volatile uint64_t usb_ncm_rx_frames_cnt;
static volatile uint64_t usb_ncm_rx_bytes_cnt;
static volatile uint64_t usb_ncm_rx_drops_cnt;
static volatile uint64_t usb_ncm_rx_err_cached;
static volatile uint64_t usb_ncm_tx_ntbs_cached;
static volatile uint64_t usb_ncm_tx_frames_cnt;
static volatile uint64_t usb_ncm_tx_bytes_cnt;
static volatile uint64_t usb_ncm_tx_drops_cnt;
static volatile uint64_t usb_ncm_tx_prelink_rej_cnt;
static volatile uint64_t usb_ncm_tx_full_rej_cnt;
static volatile uint64_t usb_ncm_tx_prelink_flush_cnt;
static volatile uint64_t usb_ncm_tx_err_cached;
static qcom_usb_ncm_event_cb usb_ncm_on_event_cb;
static qcom_usb_ncm_event_cb usb_ncm_wake_worker_cb;

static uint32_t ncm_ring_used(const struct qud_ncm_ring *r)
{
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    return h - t;
}

static uint32_t ncm_ring_free(const struct qud_ncm_ring *r)
{
    return QUD_NCM_RING_SLOTS - ncm_ring_used(r);
}

static int ncm_ring_push(struct qud_ncm_ring *r, const uint8_t *frame, uint32_t len)
{
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_RELAXED);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    if ((h - t) >= QUD_NCM_RING_SLOTS || len < USB_NCM_ETH_MIN_FRAME || len > QUD_NCM_FRAME_CAP) {
        return 0;
    }
    struct qud_ncm_slot *slot = &r->slots[h & QUD_NCM_RING_MASK];
    qud_fast_copy(slot->data, frame, len);
    slot->len = len;
    __atomic_store_n(&r->head, h + 1u, __ATOMIC_RELEASE);
    return 1;
}

static size_t ncm_ring_pop(struct qud_ncm_ring *r, uint8_t *dst, size_t cap, uint32_t *prev_used_out)
{
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t used = h - t;
    if (prev_used_out) *prev_used_out = used;
    if (!used) return 0u;
    const struct qud_ncm_slot *slot = &r->slots[t & QUD_NCM_RING_MASK];
    size_t len = slot->len;
    if (len > cap) {
        __atomic_store_n(&r->tail, t + 1u, __ATOMIC_RELEASE);
        (void)__atomic_add_fetch(&usb_ncm_rx_drops_cnt, 1u, __ATOMIC_RELAXED);
        return 0u;
    }
    qud_fast_copy(dst, slot->data, len);
    __atomic_store_n(&r->tail, t + 1u, __ATOMIC_RELEASE);
    return len;
}

void qcom_usb_ncm_set_callbacks(qcom_usb_ncm_event_cb on_event, qcom_usb_ncm_event_cb wake_worker)
{
    __atomic_store_n(&usb_ncm_on_event_cb, on_event, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_wake_worker_cb, wake_worker, __ATOMIC_RELEASE);
}

int qcom_usb_ncm_tx_enqueue(const void *frame, size_t len)
{
    uint32_t link, cfg;
    if (!frame || len < USB_NCM_ETH_MIN_FRAME || len > USB_NCM_ETH_MAX_FRAME) {
        return 0;
    }
    link = __atomic_load_n(&usb_ncm_link_flag, __ATOMIC_ACQUIRE);
    cfg = __atomic_load_n(&usb_ncm_configured_flag, __ATOMIC_ACQUIRE);
    if (!link) {
        if (!cfg || ncm_ring_used(&usb_ncm_tx_ring) >= QUD_NCM_PRELINK_HOLD_SLOTS) {
            /* Caller (redwood_usb_ncm.h) accounts rejected returns in rwncm_if_tx_drop;
             * do not double-count in usb_ncm_tx_drops_cnt. */
            (void)__atomic_add_fetch(&usb_ncm_tx_prelink_rej_cnt, 1u, __ATOMIC_RELAXED);
            return 0;
        }
    }
    if (!ncm_ring_push(&usb_ncm_tx_ring, (const uint8_t *)frame, (uint32_t)len)) {
        (void)__atomic_add_fetch(&usb_ncm_tx_full_rej_cnt, 1u, __ATOMIC_RELAXED);
        return 0;
    }
    if (link) {
        /* Dekker fence paired with SEQ_CST store of usb_ncm_tx_ready_flag in service_ncm_pipe_owned():
         * wake worker only when EP13 is ready to submit, eliminating redundant busy-TX kicks. */
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (__atomic_load_n(&usb_ncm_tx_ready_flag, __ATOMIC_ACQUIRE) != 0u) {
            qcom_usb_ncm_event_cb wake = __atomic_load_n(&usb_ncm_wake_worker_cb, __ATOMIC_ACQUIRE);
            if (wake) wake();
        }
    }
    return 1;
}

size_t qcom_usb_ncm_rx_dequeue(void *frame_out, size_t cap)
{
    uint32_t prev_used = 0u;
    size_t got;
    if (!frame_out || cap < USB_NCM_ETH_MIN_FRAME) return 0u;
    got = ncm_ring_pop(&usb_ncm_rx_ring, (uint8_t *)frame_out, cap, &prev_used);
    if (got) {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if ((__atomic_load_n(&usb_ncm_rx_nak_held, __ATOMIC_ACQUIRE) != 0u &&
             ncm_ring_free(&usb_ncm_rx_ring) >= USB_NCM_MAX_DATAGRAMS) ||
            prev_used >= (QUD_NCM_RING_SLOTS / 2u)) {
            qcom_usb_ncm_event_cb wake = __atomic_load_n(&usb_ncm_wake_worker_cb, __ATOMIC_ACQUIRE);
            if (wake) wake();
        }
    }
    return got;
}

int qcom_usb_ncm_link_up(void)
{
    return (int)__atomic_load_n(&usb_ncm_link_flag, __ATOMIC_ACQUIRE);
}

uint32_t qcom_usb_ncm_speed_bps(void)
{
    return __atomic_load_n(&usb_ncm_speed_cached, __ATOMIC_ACQUIRE);
}

void qcom_usb_ncm_refresh_link(void)
{
    if (!__atomic_load_n(&usb_ncm_link_flag, __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&usb_ncm_refresh_pending, 1u, __ATOMIC_RELEASE);
    qcom_usb_ncm_event_cb wake = __atomic_load_n(&usb_ncm_wake_worker_cb, __ATOMIC_ACQUIRE);
    if (wake) wake();
}

void qcom_usb_ncm_get_stats(struct qcom_usb_ncm_stats *out)
{
    if (!out) return;
    bytes_zero(out, sizeof(*out));
    out->enabled = __atomic_load_n(&usb_ncm_enabled_flag, __ATOMIC_ACQUIRE);
    out->link_up = __atomic_load_n(&usb_ncm_link_flag, __ATOMIC_ACQUIRE);
    out->alt_setting = __atomic_load_n(&usb_ncm_alt_cached, __ATOMIC_ACQUIRE);
    out->speed_bps = __atomic_load_n(&usb_ncm_speed_cached, __ATOMIC_ACQUIRE);
    out->ntb_in_max = __atomic_load_n(&usb_ncm_ntb_max_cached, __ATOMIC_ACQUIRE);
    out->pkt_filter = __atomic_load_n(&usb_ncm_filter_cached, __ATOMIC_ACQUIRE);
    out->generation = __atomic_load_n(&usb_ncm_gen_cached, __ATOMIC_ACQUIRE);
    out->txfifo_depth_words = __atomic_load_n(&usb_ncm_txf_cached, __ATOMIC_ACQUIRE);
    out->disable_reason = __atomic_load_n(&usb_ncm_rsn_cached, __ATOMIC_ACQUIRE);
    out->setup_reqs = __atomic_load_n(&usb_ncm_reqs_cached, __ATOMIC_ACQUIRE);
    out->stalls = __atomic_load_n(&usb_ncm_stalls_cached, __ATOMIC_ACQUIRE);
    out->last_setup_req = __atomic_load_n(&usb_ncm_last_req_cached, __ATOMIC_ACQUIRE);
    out->notif_stage = __atomic_load_n(&usb_ncm_notif_st_cached, __ATOMIC_ACQUIRE);
    out->ep11_active = __atomic_load_n(&usb_ncm_ep11_act_cached, __ATOMIC_ACQUIRE);
    out->rx_ring_used = ncm_ring_used(&usb_ncm_rx_ring);
    out->tx_ring_used = ncm_ring_used(&usb_ncm_tx_ring);
    out->notif_tx = __atomic_load_n(&usb_ncm_notif_tx_cached, __ATOMIC_RELAXED);
    out->rx_ntbs = __atomic_load_n(&usb_ncm_rx_ntbs_cached, __ATOMIC_RELAXED);
    out->rx_frames = __atomic_load_n(&usb_ncm_rx_frames_cnt, __ATOMIC_RELAXED);
    out->rx_bytes = __atomic_load_n(&usb_ncm_rx_bytes_cnt, __ATOMIC_RELAXED);
    out->rx_drops = __atomic_load_n(&usb_ncm_rx_drops_cnt, __ATOMIC_RELAXED);
    out->rx_errors = __atomic_load_n(&usb_ncm_rx_err_cached, __ATOMIC_RELAXED);
    out->tx_ntbs = __atomic_load_n(&usb_ncm_tx_ntbs_cached, __ATOMIC_RELAXED);
    out->tx_frames = __atomic_load_n(&usb_ncm_tx_frames_cnt, __ATOMIC_RELAXED);
    out->tx_bytes = __atomic_load_n(&usb_ncm_tx_bytes_cnt, __ATOMIC_RELAXED);
    out->tx_drops = __atomic_load_n(&usb_ncm_tx_drops_cnt, __ATOMIC_RELAXED);
    out->tx_errors = __atomic_load_n(&usb_ncm_tx_err_cached, __ATOMIC_RELAXED);
}

struct qud_ncm_rx_ctx {
    uint32_t pushed;
    uint32_t dropped;
    uint64_t bytes;
};

static int qud_ncm_rx_cb(void *cookie, const uint8_t *frame, uint32_t len)
{
    struct qud_ncm_rx_ctx *ctx = (struct qud_ncm_rx_ctx *)cookie;
    if (ncm_ring_push(&usb_ncm_rx_ring, frame, len)) {
        ctx->pushed++;
        ctx->bytes += len;
        return 0;
    }
    ctx->dropped++;
    return -1;
}

static void ncm_sync_init_owned(void)
{
    struct dwc3_ncm_stats st;
    if (!native.core_initialized) return;
    dwc3_ncm_get_stats(native.core, &st);
    __atomic_store_n(&usb_ncm_enabled_flag, st.enabled, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_configured_flag, dwc3_ncm_configured(native.core) ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_link_flag, st.link_up, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_tx_ready_flag, dwc3_ncm_tx_can_submit(native.core) ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_rx_nak_held, 0u, __ATOMIC_RELEASE);
    usb_ncm_alt0_hold_since = 0u;
    usb_ncm_tx_commit_retries = 0u;
    __atomic_store_n(&usb_ncm_alt_cached, st.alt_setting, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_speed_cached, st.speed_bps, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_ntb_max_cached, st.ntb_in_max, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_filter_cached, st.pkt_filter, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_gen_cached, st.generation + usb_resume_epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_txf_cached, st.txfifo_depth_words, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_rsn_cached, st.disable_reason, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_reqs_cached, st.setup_reqs, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_stalls_cached, st.stalls, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_last_req_cached, st.last_setup_req, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_notif_st_cached, st.notif_stage, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_ep11_act_cached, st.ep11_active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_notif_tx_cached, st.notif_tx, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_ncm_rx_err_cached, st.rx_errors, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_ncm_tx_err_cached, st.tx_errors, __ATOMIC_RELAXED);
}

static void ncm_mark_down_owned(void)
{
    uint32_t h = __atomic_load_n(&usb_ncm_tx_ring.head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&usb_ncm_tx_ring.tail, h, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_configured_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_link_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_tx_ready_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_rx_nak_held, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_alt_cached, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_speed_cached, 0u, __ATOMIC_RELEASE);
    usb_ncm_alt0_hold_since = 0u;
    usb_ncm_tx_commit_retries = 0u;
}

static unsigned int service_ncm_pipe_owned(unsigned int *event_out)
{
    struct dwc3_ncm_stats st;
    unsigned int moved = 0u;
    uint32_t prev_link, prev_speed, cfg, can_tx;

    if (!native.core_initialized) return 0u;
    dwc3_ncm_get_stats(native.core, &st);
    cfg = dwc3_ncm_configured(native.core) ? 1u : 0u;

    prev_link = __atomic_load_n(&usb_ncm_link_flag, __ATOMIC_RELAXED);
    prev_speed = __atomic_load_n(&usb_ncm_speed_cached, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_ncm_enabled_flag, st.enabled, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_configured_flag, cfg, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_link_flag, st.link_up, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_alt_cached, st.alt_setting, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_speed_cached, st.speed_bps, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_ntb_max_cached, st.ntb_in_max, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_filter_cached, st.pkt_filter, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_gen_cached, st.generation + usb_resume_epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_txf_cached, st.txfifo_depth_words, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_rsn_cached, st.disable_reason, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_reqs_cached, st.setup_reqs, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_stalls_cached, st.stalls, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_last_req_cached, st.last_setup_req, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_notif_st_cached, st.notif_stage, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_ep11_act_cached, st.ep11_active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_ncm_notif_tx_cached, st.notif_tx, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_ncm_rx_ntbs_cached, st.rx_ntbs, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_ncm_tx_ntbs_cached, st.tx_ntbs, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_ncm_rx_err_cached, st.rx_errors, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_ncm_tx_err_cached, st.tx_errors, __ATOMIC_RELAXED);

    if (prev_link != st.link_up || prev_speed != st.speed_bps) {
        if (event_out) *event_out = 1u;
    }

    if (__atomic_exchange_n(&usb_ncm_refresh_pending, 0u, __ATOMIC_ACQ_REL) != 0u && st.link_up) {
        dwc3_ncm_refresh_link(native.core);
        moved = 1u;
    }

    if (!st.link_up) {
        uint32_t h = __atomic_load_n(&usb_ncm_tx_ring.head, __ATOMIC_ACQUIRE);
        uint32_t t = __atomic_load_n(&usb_ncm_tx_ring.tail, __ATOMIC_RELAXED);
        __atomic_store_n(&usb_ncm_tx_ready_flag, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&usb_ncm_rx_nak_held, 0u, __ATOMIC_RELEASE);
        usb_ncm_tx_commit_retries = 0u;
        if (h != t) {
            /* While still USB-configured (e.g. Win11 SelectSetting alt=0 -> alt=1), hold up to
             * 32 staged frames for 250 ms (lazy counter check, 0 timers/wakeups) so initial
             * ARP/DHCP bursts flush cleanly into the first NTB16 with tx_drop=0. */
            int should_flush = !cfg;
            if (!should_flush) {
                uint64_t now = counter();
                uint64_t freq = native.status.counter_frequency;
                if (usb_ncm_alt0_hold_since == 0u) {
                    usb_ncm_alt0_hold_since = now ? now : 1u;
                } else if (freq && (now - usb_ncm_alt0_hold_since) >= (freq / 4u)) {
                    should_flush = 1;
                }
            }
            if (should_flush) {
                __atomic_store_n(&usb_ncm_tx_ring.tail, h, __ATOMIC_RELEASE);
                (void)__atomic_add_fetch(&usb_ncm_tx_prelink_flush_cnt, (uint64_t)(h - t), __ATOMIC_RELAXED);
                usb_ncm_alt0_hold_since = 0u;
            }
        } else {
            usb_ncm_alt0_hold_since = 0u;
        }
        return 0u;
    }

    usb_ncm_alt0_hold_since = 0u;

    /* RX: unpack 16 KiB NTB16 directly from DWC3 DMA buffer into lock-free Ethernet ring. */
    if (dwc3_ncm_rx_ready(native.core)) {
        uint32_t free_slots = ncm_ring_free(&usb_ncm_rx_ring);
        qcom_usb_ncm_event_cb cb = __atomic_load_n(&usb_ncm_on_event_cb, __ATOMIC_ACQUIRE);
        /* Apply hardware USB NAK backpressure if RX ring has < 32 slots and consumer is registered. */
        if (!cb || free_slots >= USB_NCM_MAX_DATAGRAMS) {
            uint32_t ntb_len = 0u;
            const uint8_t *ntb = dwc3_ncm_rx_peek(native.core, &ntb_len);
            if (ntb && ntb_len > 0u) {
                if (cb) {
                    struct qud_ncm_rx_ctx rctx = { 0u, 0u, 0u };
                    struct usb_ncm_unpack_result ures;
                    int urc = usb_ncm_ntb16_unpack(ntb, ntb_len, qud_ncm_rx_cb, &rctx, &ures);
                    if (rctx.pushed > 0u) {
                        (void)__atomic_add_fetch(&usb_ncm_rx_frames_cnt, rctx.pushed, __ATOMIC_RELAXED);
                        (void)__atomic_add_fetch(&usb_ncm_rx_bytes_cnt, rctx.bytes, __ATOMIC_RELAXED);
                        if (event_out) *event_out = 1u;
                    }
                    if (urc != USB_NCM_OK || ures.datagrams_bad > 0u || rctx.dropped > 0u) {
                        uint64_t drops = (uint64_t)rctx.dropped +
                                         (uint64_t)ures.datagrams_bad +
                                         (urc != USB_NCM_OK ? 1u : 0u);
                        (void)__atomic_add_fetch(&usb_ncm_rx_drops_cnt, drops, __ATOMIC_RELAXED);
                    }
                }
                dwc3_ncm_rx_consume(native.core);
                __atomic_store_n(&usb_ncm_rx_nak_held, 0u, __ATOMIC_RELEASE);
                moved = 1u;
            }
        } else {
            /* Full symmetric Dekker pair (Store SEQ_CST -> Load) with qcom_usb_ncm_rx_dequeue():
             * if consumer freed >= 32 slots concurrently, immediately re-pump without missed wakeup. */
            __atomic_store_n(&usb_ncm_rx_nak_held, 1u, __ATOMIC_SEQ_CST);
            if (ncm_ring_free(&usb_ncm_rx_ring) >= USB_NCM_MAX_DATAGRAMS) {
                moved = 1u;
            }
            if (event_out) *event_out = 1u;
        }
    } else {
        __atomic_store_n(&usb_ncm_rx_nak_held, 0u, __ATOMIC_RELEASE);
    }

    /* TX: aggregate queued Ethernet frames directly into DWC3 16 KiB NTB16 DMA buffer (1 copy). */
    if (dwc3_ncm_tx_can_submit(native.core) && ncm_ring_used(&usb_ncm_tx_ring) > 0u) {
        uint32_t tx_cap = 0u;
        uint8_t *tx_buf = dwc3_ncm_tx_buffer(native.core, &tx_cap);
        if (tx_buf && tx_cap >= USB_NCM_NTB_MIN_SIZE) {
            struct usb_ncm_ntb16_builder b;
            if (usb_ncm_ntb16_begin(&b, tx_buf, tx_cap, usb_ncm_tx_seq) == USB_NCM_OK) {
                uint32_t t0 = __atomic_load_n(&usb_ncm_tx_ring.tail, __ATOMIC_RELAXED);
                uint32_t h = __atomic_load_n(&usb_ncm_tx_ring.head, __ATOMIC_ACQUIRE);
                uint32_t t = t0;
                uint64_t payload_bytes = 0u;
                uint32_t bad_frames = 0u;
                usb_ncm_ntb16_set_max_datagrams(&b, dwc3_ncm_ntb_in_max_dgrams(native.core));
                while (t != h) {
                    const struct qud_ncm_slot *slot = &usb_ncm_tx_ring.slots[t & QUD_NCM_RING_MASK];
                    int rc = usb_ncm_ntb16_add(&b, slot->data, slot->len);
                    if (rc == USB_NCM_OK) {
                        payload_bytes += slot->len;
                        t++;
                    } else if (rc == USB_NCM_ERR_NO_SPACE) {
                        break;
                    } else {
                        bad_frames++;
                        t++;
                    }
                }
                if (b.count > 0u) {
                    uint32_t ntb_len = usb_ncm_ntb16_finish(&b);
                    if (ntb_len > 0u && dwc3_ncm_tx_commit(native.core, ntb_len) == 0) {
                        __atomic_store_n(&usb_ncm_tx_ring.tail, t, __ATOMIC_RELEASE);
                        usb_ncm_tx_commit_retries = 0u;
                        usb_ncm_tx_seq++;
                        (void)__atomic_add_fetch(&usb_ncm_tx_frames_cnt, b.count, __ATOMIC_RELAXED);
                        (void)__atomic_add_fetch(&usb_ncm_tx_bytes_cnt, payload_bytes, __ATOMIC_RELAXED);
                        if (bad_frames > 0u) {
                            (void)__atomic_add_fetch(&usb_ncm_tx_drops_cnt, bad_frames, __ATOMIC_RELAXED);
                        }
                        moved = 1u;
                    } else if (++usb_ncm_tx_commit_retries >= QUD_NCM_COMMIT_MAX_RETRIES) {
                        /* Persistent HW failure after bounded retries: drop batch so ring never wedges. */
                        __atomic_store_n(&usb_ncm_tx_ring.tail, t, __ATOMIC_RELEASE);
                        usb_ncm_tx_commit_retries = 0u;
                        (void)__atomic_add_fetch(&usb_ncm_tx_drops_cnt, (uint64_t)b.count + bad_frames, __ATOMIC_RELAXED);
                    }
                    /* Otherwise keep tail at t0 so transient submit errors retry cleanly with 0 drops. */
                } else if (t != t0) {
                    __atomic_store_n(&usb_ncm_tx_ring.tail, t, __ATOMIC_RELEASE);
                    if (bad_frames > 0u) {
                        (void)__atomic_add_fetch(&usb_ncm_tx_drops_cnt, bad_frames, __ATOMIC_RELAXED);
                    }
                }
            }
        }
    }

    can_tx = dwc3_ncm_tx_can_submit(native.core) ? 1u : 0u;
    __atomic_store_n(&usb_ncm_tx_ready_flag, can_tx, __ATOMIC_SEQ_CST);
    if (can_tx && ncm_ring_used(&usb_ncm_tx_ring) > 0u && usb_ncm_tx_commit_retries == 0u) {
        moved = 1u;
    }

    return moved;
}

/* ---- Wave 18/20/25 4th function: USB Still Image / MTP 1.1 cross-CPU lock-free pipes ---- */
#define QUD_MTP_RING_BYTES         262144u
#define QUD_MTP_RING_MASK          (QUD_MTP_RING_BYTES - 1u)
#define QUD_MTP_EV_SLOTS           32u
#define QUD_MTP_EV_MASK            (QUD_MTP_EV_SLOTS - 1u)
#define QUD_MTP_COMMIT_MAX_RETRIES 4u

struct qud_mtp_spsc {
    uint8_t buf[QUD_MTP_RING_BYTES];
    uint32_t head;
    uint32_t tail;
};

struct qud_mtp_ev_slot {
    uint16_t len;
    uint8_t  data[USB_MTP_INTR_MAX_PACKET];
};

struct qud_mtp_ev_ring {
    struct qud_mtp_ev_slot slots[QUD_MTP_EV_SLOTS];
    uint32_t head;
    uint32_t tail;
};

static struct qud_mtp_spsc usb_mtp_rx_spsc;
static struct qud_mtp_spsc usb_mtp_tx_spsc;
static struct qud_mtp_ev_ring usb_mtp_ev_ring;
/* Lock-free generation/cancel RX floor published by boot CPU (sole head writer) and
 * consumed by /dev/redwood-mtp reader (sole tail writer): discards stale pre-reset
 * bytes while preserving post-reset OpenSession/GetDeviceInfo with 0 SPSC races. */
static volatile uint32_t usb_mtp_rx_floor;
static volatile uint32_t usb_mtp_enabled_flag;
static volatile uint32_t usb_mtp_active_flag;
static volatile uint32_t usb_mtp_mps_cached = 512u;
static volatile uint32_t usb_mtp_gen_cached;
static volatile uint32_t usb_mtp_cancel_seq_cached;
static volatile uint32_t usb_mtp_cancel_txid_cached;
static volatile uint32_t usb_mtp_txf_cached;
static volatile uint32_t usb_mtp_tx_idle_flag = 1u;
static volatile uint32_t usb_mtp_tx_ready_flag;
static volatile uint32_t usb_mtp_intr_ready_flag = 1u;
static volatile uint32_t usb_mtp_zlp_req;
static volatile uint32_t usb_mtp_tx_flush_req;
static uint32_t usb_mtp_tx_flush_ack;
static uint32_t usb_mtp_tx_commit_retries;
static volatile uint64_t usb_mtp_rx_bytes_cached;
static volatile uint64_t usb_mtp_tx_bytes_cached;
static volatile uint64_t usb_mtp_resets_cached;
static volatile uint64_t usb_mtp_drops_cached;
static qcom_usb_mtp_callback usb_mtp_on_io_cb;
static qcom_usb_mtp_callback usb_mtp_wake_worker_cb;

static size_t mtp_spsc_used(const struct qud_mtp_spsc *r)
{
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    return (size_t)(h - t);
}

static size_t mtp_spsc_free(const struct qud_mtp_spsc *r)
{
    return QUD_MTP_RING_BYTES - mtp_spsc_used(r);
}

static size_t mtp_spsc_push(struct qud_mtp_spsc *r, const uint8_t *src, size_t count)
{
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_RELAXED);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    uint32_t avail = QUD_MTP_RING_BYTES - (h - t);
    uint32_t n = count < avail ? (uint32_t)count : avail;
    if (!n) return 0u;
    uint32_t pos = h & QUD_MTP_RING_MASK;
    uint32_t first = QUD_MTP_RING_BYTES - pos;
    if (first > n) first = n;
    qud_fast_copy(r->buf + pos, src, first);
    if (n > first) qud_fast_copy(r->buf, src + first, n - first);
    __atomic_store_n(&r->head, h + n, __ATOMIC_RELEASE);
    return n;
}

static size_t mtp_spsc_peek(const struct qud_mtp_spsc *r, uint8_t *dst, size_t count, uint32_t *tail_out)
{
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t avail = h - t;
    uint32_t n = count < avail ? (uint32_t)count : avail;
    if (tail_out) *tail_out = t;
    if (!n) return 0u;
    uint32_t pos = t & QUD_MTP_RING_MASK;
    uint32_t first = QUD_MTP_RING_BYTES - pos;
    if (first > n) first = n;
    qud_fast_copy(dst, r->buf + pos, first);
    if (n > first) qud_fast_copy(dst + first, r->buf, n - first);
    return n;
}

static size_t mtp_spsc_pop(struct qud_mtp_spsc *r, uint8_t *dst, size_t count)
{
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t avail = h - t;
    uint32_t n = count < avail ? (uint32_t)count : avail;
    if (!n) return 0u;
    uint32_t pos = t & QUD_MTP_RING_MASK;
    uint32_t first = QUD_MTP_RING_BYTES - pos;
    if (first > n) first = n;
    qud_fast_copy(dst, r->buf + pos, first);
    if (n > first) qud_fast_copy(dst + first, r->buf, n - first);
    __atomic_store_n(&r->tail, t + n, __ATOMIC_RELEASE);
    return n;
}

static uint32_t mtp_ev_used(void)
{
    uint32_t h = __atomic_load_n(&usb_mtp_ev_ring.head, __ATOMIC_ACQUIRE);
    uint32_t t = __atomic_load_n(&usb_mtp_ev_ring.tail, __ATOMIC_ACQUIRE);
    return h - t;
}

static void pipe_rx_apply_floor(struct qud_mtp_spsc *r, volatile uint32_t *floor)
{
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);
    uint32_t fl = __atomic_load_n(floor, __ATOMIC_ACQUIRE);
    if ((int32_t)(fl - t) > 0) {
        __atomic_store_n(&r->tail, fl, __ATOMIC_RELEASE);
    }
}

static size_t pipe_rx_pending_effective(const struct qud_mtp_spsc *r, const volatile uint32_t *floor)
{
    uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);
    uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    uint32_t fl = __atomic_load_n(floor, __ATOMIC_ACQUIRE);
    if ((int32_t)(fl - t) > 0 && (int32_t)(h - fl) >= 0) {
        t = fl;
    }
    return (size_t)(h - t);
}

static void mtp_rx_apply_floor_consumer(void)
{
    pipe_rx_apply_floor(&usb_mtp_rx_spsc, &usb_mtp_rx_floor);
}

static size_t mtp_rx_pending_effective(void)
{
    return pipe_rx_pending_effective(&usb_mtp_rx_spsc, &usb_mtp_rx_floor);
}

static void mtp_sync_status_code_owned(void)
{
    if (!native.core_initialized) return;
    /* Report Device_Busy (0x2019) while /dev/redwood-mtp is not yet opened (cold boot
     * before launchd spawns redwood_mtpd), and OK (0x2001) once responder is attached. */
    uint16_t code = (__atomic_load_n(&usb_mtp_on_io_cb, __ATOMIC_ACQUIRE) != 0)
                        ? USB_MTP_DEV_STATUS_OK
                        : USB_MTP_DEV_STATUS_BUSY;
    dwc3_mtp_set_status_code(native.core, code);
}

void qcom_usb_mtp_set_callbacks(qcom_usb_mtp_callback on_io, qcom_usb_mtp_callback wake_worker)
{
    __atomic_store_n(&usb_mtp_on_io_cb, on_io, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_wake_worker_cb, wake_worker, __ATOMIC_RELEASE);
}

size_t qcom_usb_mtp_read(void *bytes, size_t count)
{
    size_t got;
    if (!bytes || !count) return 0u;
    mtp_rx_apply_floor_consumer();
    got = mtp_spsc_pop(&usb_mtp_rx_spsc, (uint8_t *)bytes, count);
    if (got) {
        qcom_usb_mtp_callback wake = __atomic_load_n(&usb_mtp_wake_worker_cb, __ATOMIC_ACQUIRE);
        if (wake) wake();
    }
    return got;
}

size_t qcom_usb_mtp_write(const void *bytes, size_t count)
{
    size_t put;
    if (!bytes || !count || !__atomic_load_n(&usb_mtp_active_flag, __ATOMIC_ACQUIRE)) return 0u;
    put = mtp_spsc_push(&usb_mtp_tx_spsc, (const uint8_t *)bytes, count);
    if (put) {
        __atomic_store_n(&usb_mtp_tx_idle_flag, 0u, __ATOMIC_RELEASE);
        qcom_usb_mtp_callback wake = __atomic_load_n(&usb_mtp_wake_worker_cb, __ATOMIC_ACQUIRE);
        if (wake) wake();
    }
    return put;
}

size_t qcom_usb_mtp_rx_pending(void) { return mtp_rx_pending_effective(); }
size_t qcom_usb_mtp_tx_free(void)    { return mtp_spsc_free(&usb_mtp_tx_spsc); }
size_t qcom_usb_mtp_tx_pending(void) { return mtp_spsc_used(&usb_mtp_tx_spsc); }

int qcom_usb_mtp_tx_idle(void)
{
    if (mtp_spsc_used(&usb_mtp_tx_spsc) != 0u) return 0;
    if (__atomic_load_n(&usb_mtp_zlp_req, __ATOMIC_ACQUIRE) != 0u) return 0;
    return __atomic_load_n(&usb_mtp_tx_idle_flag, __ATOMIC_ACQUIRE) != 0u ? 1 : 0;
}

int qcom_usb_mtp_enabled(void)       { return (int)__atomic_load_n(&usb_mtp_enabled_flag, __ATOMIC_ACQUIRE); }
int qcom_usb_mtp_active(void)        { return (int)__atomic_load_n(&usb_mtp_active_flag, __ATOMIC_ACQUIRE); }
uint32_t qcom_usb_mtp_max_packet(void)  { return __atomic_load_n(&usb_mtp_mps_cached, __ATOMIC_ACQUIRE); }
uint32_t qcom_usb_mtp_generation(void)  { return __atomic_load_n(&usb_mtp_gen_cached, __ATOMIC_ACQUIRE); }
uint32_t qcom_usb_mtp_cancel_seq(void)  { return __atomic_load_n(&usb_mtp_cancel_seq_cached, __ATOMIC_ACQUIRE); }
uint32_t qcom_usb_mtp_cancel_txid(void) { return __atomic_load_n(&usb_mtp_cancel_txid_cached, __ATOMIC_ACQUIRE); }

void qcom_usb_mtp_flush(void)
{
    uint32_t h = __atomic_load_n(&usb_mtp_rx_spsc.head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&usb_mtp_rx_spsc.tail, h, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_zlp_req, 0u, __ATOMIC_RELEASE);
    (void)__atomic_add_fetch(&usb_mtp_tx_flush_req, 1u, __ATOMIC_RELEASE);
    qcom_usb_mtp_callback wake = __atomic_load_n(&usb_mtp_wake_worker_cb, __ATOMIC_ACQUIRE);
    if (wake) wake();
}

void qcom_usb_mtp_request_zlp(void)
{
    if (!__atomic_load_n(&usb_mtp_active_flag, __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&usb_mtp_tx_idle_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_zlp_req, 1u, __ATOMIC_RELEASE);
    qcom_usb_mtp_callback wake = __atomic_load_n(&usb_mtp_wake_worker_cb, __ATOMIC_ACQUIRE);
    if (wake) wake();
}

int qcom_usb_mtp_send_event(const void *bytes, size_t len)
{
    uint32_t h, t;
    if (!bytes || len == 0u || len > USB_MTP_INTR_MAX_PACKET ||
        !__atomic_load_n(&usb_mtp_active_flag, __ATOMIC_ACQUIRE))
        return 0;
    h = __atomic_load_n(&usb_mtp_ev_ring.head, __ATOMIC_RELAXED);
    t = __atomic_load_n(&usb_mtp_ev_ring.tail, __ATOMIC_ACQUIRE);
    if ((h - t) >= QUD_MTP_EV_SLOTS) return 0;
    qud_fast_copy(usb_mtp_ev_ring.slots[h & QUD_MTP_EV_MASK].data, bytes, len);
    usb_mtp_ev_ring.slots[h & QUD_MTP_EV_MASK].len = (uint16_t)len;
    __atomic_store_n(&usb_mtp_ev_ring.head, h + 1u, __ATOMIC_RELEASE);
    qcom_usb_mtp_callback wake = __atomic_load_n(&usb_mtp_wake_worker_cb, __ATOMIC_ACQUIRE);
    if (wake) wake();
    return 1;
}

void qcom_usb_mtp_get_stats(struct qcom_usb_mtp_stats *out)
{
    if (!out) return;
    bytes_zero(out, sizeof(*out));
    out->enabled = __atomic_load_n(&usb_mtp_enabled_flag, __ATOMIC_ACQUIRE);
    out->active = __atomic_load_n(&usb_mtp_active_flag, __ATOMIC_ACQUIRE);
    out->max_packet = __atomic_load_n(&usb_mtp_mps_cached, __ATOMIC_ACQUIRE);
    out->generation = __atomic_load_n(&usb_mtp_gen_cached, __ATOMIC_ACQUIRE);
    out->cancel_seq = __atomic_load_n(&usb_mtp_cancel_seq_cached, __ATOMIC_ACQUIRE);
    out->cancel_txid = __atomic_load_n(&usb_mtp_cancel_txid_cached, __ATOMIC_ACQUIRE);
    out->txfifo_depth_words = __atomic_load_n(&usb_mtp_txf_cached, __ATOMIC_ACQUIRE);
    out->rx_ring_used = (uint32_t)mtp_rx_pending_effective();
    out->tx_ring_used = (uint32_t)mtp_spsc_used(&usb_mtp_tx_spsc);
    out->rx_bytes = __atomic_load_n(&usb_mtp_rx_bytes_cached, __ATOMIC_RELAXED);
    out->tx_bytes = __atomic_load_n(&usb_mtp_tx_bytes_cached, __ATOMIC_RELAXED);
    out->resets = __atomic_load_n(&usb_mtp_resets_cached, __ATOMIC_RELAXED);
    out->drops = __atomic_load_n(&usb_mtp_drops_cached, __ATOMIC_RELAXED);
}

static void mtp_sync_init_owned(void)
{
    struct dwc3_mtp_stats st;
    if (!native.core_initialized) return;
    dwc3_mtp_get_stats(native.core, &st);
    __atomic_store_n(&usb_mtp_enabled_flag, st.enabled, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_active_flag, st.active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_mps_cached, st.max_packet ? st.max_packet : 512u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_gen_cached, st.generation + usb_resume_epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_cancel_seq_cached, st.cancel_seq, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_cancel_txid_cached, st.cancel_txid, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_txf_cached, st.txfifo_depth_words, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_tx_idle_flag, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_tx_ready_flag, dwc3_mtp_tx_can_submit(native.core) ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_intr_ready_flag, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_rx_floor, __atomic_load_n(&usb_mtp_rx_spsc.head, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
    mtp_sync_status_code_owned();
    usb_mtp_tx_commit_retries = 0u;
}

static void mtp_mark_down_owned(void)
{
    uint32_t h = __atomic_load_n(&usb_mtp_tx_spsc.head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&usb_mtp_tx_spsc.tail, h, __ATOMIC_RELEASE);
    h = __atomic_load_n(&usb_mtp_ev_ring.head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&usb_mtp_ev_ring.tail, h, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_rx_floor, __atomic_load_n(&usb_mtp_rx_spsc.head, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_zlp_req, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_active_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_tx_idle_flag, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_tx_ready_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_intr_ready_flag, 1u, __ATOMIC_RELEASE);
    usb_mtp_tx_commit_retries = 0u;
}

static unsigned int service_mtp_pipe_owned(unsigned int *event_out)
{
    struct dwc3_mtp_stats st;
    unsigned int moved = 0u;
    uint32_t prev_active, prev_gen, prev_cancel, prev_idle, flush_req, now_idle, cur_gen;

    if (!native.core_initialized) return 0u;
    mtp_sync_status_code_owned();
    dwc3_mtp_get_stats(native.core, &st);
    cur_gen = st.generation + usb_resume_epoch;

    prev_active = __atomic_load_n(&usb_mtp_active_flag, __ATOMIC_RELAXED);
    prev_gen = __atomic_load_n(&usb_mtp_gen_cached, __ATOMIC_RELAXED);
    prev_cancel = __atomic_load_n(&usb_mtp_cancel_seq_cached, __ATOMIC_RELAXED);
    prev_idle = __atomic_load_n(&usb_mtp_tx_idle_flag, __ATOMIC_RELAXED);

    __atomic_store_n(&usb_mtp_enabled_flag, st.enabled, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_active_flag, st.active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_mps_cached, st.max_packet ? st.max_packet : 512u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_gen_cached, cur_gen, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_cancel_seq_cached, st.cancel_seq, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_cancel_txid_cached, st.cancel_txid, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_txf_cached, st.txfifo_depth_words, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mtp_rx_bytes_cached, st.rx_bytes, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_mtp_tx_bytes_cached, st.tx_bytes, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_mtp_resets_cached, st.resets, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_mtp_drops_cached, st.drops, __ATOMIC_RELAXED);

    if (prev_active != st.active || prev_gen != cur_gen || prev_cancel != st.cancel_seq) {
        if (event_out) *event_out = 1u;
    }

    flush_req = __atomic_load_n(&usb_mtp_tx_flush_req, __ATOMIC_ACQUIRE);
    if (flush_req != usb_mtp_tx_flush_ack || !st.active ||
        prev_gen != cur_gen || prev_cancel != st.cancel_seq) {
        uint32_t h = __atomic_load_n(&usb_mtp_tx_spsc.head, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&usb_mtp_tx_spsc.tail, __ATOMIC_RELAXED) != h) {
            __atomic_store_n(&usb_mtp_tx_spsc.tail, h, __ATOMIC_RELEASE);
        }
        /* Also drop stale pre-reset RX bytes (via lock-free floor) & stale interrupt events
         * BEFORE pushing any post-reset packet, so Win11's fresh OpenSession is 100% preserved. */
        if (flush_req != usb_mtp_tx_flush_ack || prev_gen != cur_gen || prev_cancel != st.cancel_seq) {
            if (prev_gen != cur_gen || prev_cancel != st.cancel_seq) {
                uint32_t rh = __atomic_load_n(&usb_mtp_rx_spsc.head, __ATOMIC_RELAXED);
                __atomic_store_n(&usb_mtp_rx_floor, rh, __ATOMIC_RELEASE);
            }
            uint32_t eh = __atomic_load_n(&usb_mtp_ev_ring.head, __ATOMIC_ACQUIRE);
            if (__atomic_load_n(&usb_mtp_ev_ring.tail, __ATOMIC_RELAXED) != eh) {
                __atomic_store_n(&usb_mtp_ev_ring.tail, eh, __ATOMIC_RELEASE);
            }
        }
        __atomic_store_n(&usb_mtp_zlp_req, 0u, __ATOMIC_RELEASE);
        usb_mtp_tx_flush_ack = flush_req;
        usb_mtp_tx_commit_retries = 0u;
    }

    if (!st.active) {
        uint32_t eh = __atomic_load_n(&usb_mtp_ev_ring.head, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&usb_mtp_ev_ring.tail, __ATOMIC_RELAXED) != eh) {
            __atomic_store_n(&usb_mtp_ev_ring.tail, eh, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&usb_mtp_tx_idle_flag, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&usb_mtp_tx_ready_flag, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&usb_mtp_intr_ready_flag, 1u, __ATOMIC_RELEASE);
        usb_mtp_tx_commit_retries = 0u;
        return 0u;
    }

    /* RX: move directly from 32 KiB DWC3 DMA buffer into lock-free SPSC (HW NAK if full). */
    if (dwc3_mtp_rx_ready(native.core)) {
        uint32_t rx_len = 0u;
        const uint8_t *rx_buf = dwc3_mtp_rx_peek(native.core, &rx_len);
        if (rx_buf && rx_len > 0u) {
            if (mtp_spsc_free(&usb_mtp_rx_spsc) >= rx_len) {
                (void)mtp_spsc_push(&usb_mtp_rx_spsc, rx_buf, rx_len);
                dwc3_mtp_rx_consume(native.core);
                moved = 1u;
                if (event_out) *event_out = 1u;
            } else {
                if (event_out) *event_out = 1u;
            }
        }
    }

    /* TX: peek directly from lock-free SPSC into 32 KiB DWC3 Bulk IN DMA buffer and advance
     * tail ONLY after dwc3_mtp_tx_commit() succeeds (bounded retry prevents silent stream corruption). */
    if (dwc3_mtp_tx_can_submit(native.core)) {
        size_t avail = mtp_spsc_used(&usb_mtp_tx_spsc);
        if (avail > 0u) {
            uint32_t cap = 0u;
            uint8_t *tx_buf = dwc3_mtp_tx_buffer(native.core, &cap);
            if (tx_buf && cap > 0u) {
                uint32_t t0 = 0u;
                size_t want = avail < cap ? avail : cap;
                size_t got = mtp_spsc_peek(&usb_mtp_tx_spsc, tx_buf, want, &t0);
                if (got > 0u) {
                    if (dwc3_mtp_tx_commit(native.core, (uint32_t)got) == 0) {
                        __atomic_store_n(&usb_mtp_tx_spsc.tail, t0 + (uint32_t)got, __ATOMIC_RELEASE);
                        usb_mtp_tx_commit_retries = 0u;
                        moved = 1u;
                        if (event_out) *event_out = 1u;
                    } else if (++usb_mtp_tx_commit_retries >= QUD_MTP_COMMIT_MAX_RETRIES) {
                        /* Persistent HW failure after bounded retries: drop chunk so ring never wedges. */
                        __atomic_store_n(&usb_mtp_tx_spsc.tail, t0 + (uint32_t)got, __ATOMIC_RELEASE);
                        usb_mtp_tx_commit_retries = 0u;
                    }
                }
            }
        } else if (__atomic_load_n(&usb_mtp_zlp_req, __ATOMIC_ACQUIRE) != 0u) {
            if (dwc3_mtp_tx_queue_zlp(native.core) == 0) {
                __atomic_store_n(&usb_mtp_zlp_req, 0u, __ATOMIC_RELEASE);
                usb_mtp_tx_commit_retries = 0u;
                moved = 1u;
            } else if (++usb_mtp_tx_commit_retries >= QUD_MTP_COMMIT_MAX_RETRIES) {
                __atomic_store_n(&usb_mtp_zlp_req, 0u, __ATOMIC_RELEASE);
                usb_mtp_tx_commit_retries = 0u;
            }
        }
    }

    /* Interrupt IN events (28B): forward from lock-free event ring when endpoint is free. */
    if (mtp_ev_used() > 0u) {
        uint32_t et = __atomic_load_n(&usb_mtp_ev_ring.tail, __ATOMIC_RELAXED);
        const struct qud_mtp_ev_slot *es = &usb_mtp_ev_ring.slots[et & QUD_MTP_EV_MASK];
        int ev_rc = dwc3_mtp_intr_send(native.core, es->data, es->len);
        if (ev_rc == 0) {
            __atomic_store_n(&usb_mtp_ev_ring.tail, et + 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&usb_mtp_intr_ready_flag, 1u, __ATOMIC_RELEASE);
            moved = 1u;
        } else if (ev_rc == -2) {
            /* EP17 busy waiting for host IN token: park on INTID 165 IRQ instead of spinning. */
            __atomic_store_n(&usb_mtp_intr_ready_flag, 0u, __ATOMIC_RELEASE);
        } else {
            __atomic_store_n(&usb_mtp_ev_ring.tail, et + 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&usb_mtp_intr_ready_flag, 1u, __ATOMIC_RELEASE);
        }
    } else {
        __atomic_store_n(&usb_mtp_intr_ready_flag, 1u, __ATOMIC_RELEASE);
    }

    now_idle = (mtp_spsc_used(&usb_mtp_tx_spsc) == 0u &&
                __atomic_load_n(&usb_mtp_zlp_req, __ATOMIC_ACQUIRE) == 0u &&
                dwc3_mtp_tx_idle(native.core)) ? 1u : 0u;
    __atomic_store_n(&usb_mtp_tx_idle_flag, now_idle, __ATOMIC_RELEASE);
    {
        uint32_t can_tx = dwc3_mtp_tx_can_submit(native.core) ? 1u : 0u;
        __atomic_store_n(&usb_mtp_tx_ready_flag, can_tx, __ATOMIC_SEQ_CST);
        if (can_tx && usb_mtp_tx_commit_retries == 0u &&
            (mtp_spsc_used(&usb_mtp_tx_spsc) > 0u ||
             __atomic_load_n(&usb_mtp_zlp_req, __ATOMIC_ACQUIRE) != 0u)) {
            moved = 1u;
        }
    }
    if (!prev_idle && now_idle && event_out) {
        *event_out = 1u;
    }
    return moved;
}

/* ---- Wave-5 Apple USB Device Mode (0x05AC:0x12A8) USBMux cross-CPU lock-free pipes ---- */
static struct qud_mtp_spsc usb_mux_rx_spsc;
static struct qud_mtp_spsc usb_mux_tx_spsc;
static volatile uint32_t usb_mux_rx_floor;
static volatile uint32_t usb_mux_enabled_flag;
static volatile uint32_t usb_mux_active_flag;
static volatile uint32_t usb_mux_mps_cached = 512u;
static volatile uint32_t usb_mux_gen_cached;
static volatile uint32_t usb_mux_tx_idle_flag = 1u;
static volatile uint32_t usb_mux_tx_ready_flag;
static volatile uint32_t usb_mux_zlp_req;
static volatile uint32_t usb_mux_tx_flush_req;
static uint32_t usb_mux_tx_flush_ack;
static uint32_t usb_mux_tx_commit_retries;
static volatile uint64_t usb_mux_rx_bytes_cached;
static volatile uint64_t usb_mux_tx_bytes_cached;
static volatile uint64_t usb_mux_resets_cached;
static volatile uint64_t usb_mux_drops_cached;
static qcom_usb_mux_callback usb_mux_on_io_cb;
static qcom_usb_mux_callback usb_mux_wake_worker_cb;

void qcom_usb_mux_set_callbacks(qcom_usb_mux_callback on_io, qcom_usb_mux_callback wake_worker)
{
    __atomic_store_n(&usb_mux_on_io_cb, on_io, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_wake_worker_cb, wake_worker, __ATOMIC_RELEASE);
}

size_t qcom_usb_mux_read(void *bytes, size_t count)
{
    size_t got;
    if (!bytes || !count) return 0u;
    pipe_rx_apply_floor(&usb_mux_rx_spsc, &usb_mux_rx_floor);
    got = mtp_spsc_pop(&usb_mux_rx_spsc, (uint8_t *)bytes, count);
    if (got) {
        qcom_usb_mux_callback wake = __atomic_load_n(&usb_mux_wake_worker_cb, __ATOMIC_ACQUIRE);
        if (wake) wake();
    }
    return got;
}

size_t qcom_usb_mux_write(const void *bytes, size_t count)
{
    size_t put;
    if (!bytes || !count || !__atomic_load_n(&usb_mux_active_flag, __ATOMIC_ACQUIRE)) return 0u;
    put = mtp_spsc_push(&usb_mux_tx_spsc, (const uint8_t *)bytes, count);
    if (put) {
        __atomic_store_n(&usb_mux_tx_idle_flag, 0u, __ATOMIC_RELEASE);
        qcom_usb_mux_callback wake = __atomic_load_n(&usb_mux_wake_worker_cb, __ATOMIC_ACQUIRE);
        if (wake) wake();
    }
    return put;
}

size_t qcom_usb_mux_rx_pending(void) { return pipe_rx_pending_effective(&usb_mux_rx_spsc, &usb_mux_rx_floor); }
size_t qcom_usb_mux_tx_free(void)    { return mtp_spsc_free(&usb_mux_tx_spsc); }
size_t qcom_usb_mux_tx_pending(void) { return mtp_spsc_used(&usb_mux_tx_spsc); }

int qcom_usb_mux_tx_idle(void)
{
    if (mtp_spsc_used(&usb_mux_tx_spsc) != 0u) return 0;
    if (__atomic_load_n(&usb_mux_zlp_req, __ATOMIC_ACQUIRE) != 0u) return 0;
    return __atomic_load_n(&usb_mux_tx_idle_flag, __ATOMIC_ACQUIRE) != 0u ? 1 : 0;
}

int qcom_usb_mux_enabled(void)      { return (int)__atomic_load_n(&usb_mux_enabled_flag, __ATOMIC_ACQUIRE); }
int qcom_usb_mux_active(void)       { return (int)__atomic_load_n(&usb_mux_active_flag, __ATOMIC_ACQUIRE); }
uint32_t qcom_usb_mux_max_packet(void) { return __atomic_load_n(&usb_mux_mps_cached, __ATOMIC_ACQUIRE); }
uint32_t qcom_usb_mux_generation(void) { return __atomic_load_n(&usb_mux_gen_cached, __ATOMIC_ACQUIRE); }

void qcom_usb_mux_flush(void)
{
    uint32_t h = __atomic_load_n(&usb_mux_rx_spsc.head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&usb_mux_rx_spsc.tail, h, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_rx_floor, h, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_zlp_req, 0u, __ATOMIC_RELEASE);
    (void)__atomic_add_fetch(&usb_mux_tx_flush_req, 1u, __ATOMIC_RELEASE);
    qcom_usb_mux_callback wake = __atomic_load_n(&usb_mux_wake_worker_cb, __ATOMIC_ACQUIRE);
    if (wake) wake();
}

void qcom_usb_mux_request_zlp(void)
{
    if (!__atomic_load_n(&usb_mux_active_flag, __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&usb_mux_tx_idle_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_zlp_req, 1u, __ATOMIC_RELEASE);
    qcom_usb_mux_callback wake = __atomic_load_n(&usb_mux_wake_worker_cb, __ATOMIC_ACQUIRE);
    if (wake) wake();
}

void qcom_usb_mux_get_stats(struct qcom_usb_mux_stats *out)
{
    if (!out) return;
    bytes_zero(out, sizeof(*out));
    out->mode = __atomic_load_n(&usb_current_mode, __ATOMIC_ACQUIRE);
    out->apple_mode = native.core_initialized ? (uint32_t)dwc3_apple_mode(native.core) :
                      (out->mode == QCOM_USB_MODE_APPLE ? 1u : 0u);
    out->enabled = __atomic_load_n(&usb_mux_enabled_flag, __ATOMIC_ACQUIRE);
    out->active = __atomic_load_n(&usb_mux_active_flag, __ATOMIC_ACQUIRE);
    out->max_packet = __atomic_load_n(&usb_mux_mps_cached, __ATOMIC_ACQUIRE);
    out->generation = __atomic_load_n(&usb_mux_gen_cached, __ATOMIC_ACQUIRE);
    out->rx_ring_used = (uint32_t)pipe_rx_pending_effective(&usb_mux_rx_spsc, &usb_mux_rx_floor);
    out->tx_ring_used = (uint32_t)mtp_spsc_used(&usb_mux_tx_spsc);
    out->rx_bytes = __atomic_load_n(&usb_mux_rx_bytes_cached, __ATOMIC_RELAXED);
    out->tx_bytes = __atomic_load_n(&usb_mux_tx_bytes_cached, __ATOMIC_RELAXED);
    out->resets = __atomic_load_n(&usb_mux_resets_cached, __ATOMIC_RELAXED);
    out->drops = __atomic_load_n(&usb_mux_drops_cached, __ATOMIC_RELAXED);
}

static void mux_sync_init_owned(void)
{
    struct dwc3_mux_stats st;
    if (!native.core_initialized) return;
    dwc3_mux_get_stats(native.core, &st);
    __atomic_store_n(&usb_mux_enabled_flag, st.enabled, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_active_flag, st.active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_mps_cached, st.max_packet ? st.max_packet : 512u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_gen_cached, st.generation + usb_resume_epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_tx_idle_flag, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_tx_ready_flag, dwc3_mux_tx_can_submit(native.core) ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_rx_floor, __atomic_load_n(&usb_mux_rx_spsc.head, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
    usb_mux_tx_commit_retries = 0u;
}

static void mux_mark_down_owned(void)
{
    uint32_t h = __atomic_load_n(&usb_mux_tx_spsc.head, __ATOMIC_ACQUIRE);
    __atomic_store_n(&usb_mux_tx_spsc.tail, h, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_rx_floor, __atomic_load_n(&usb_mux_rx_spsc.head, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_zlp_req, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_active_flag, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_tx_idle_flag, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_tx_ready_flag, 0u, __ATOMIC_RELEASE);
    usb_mux_tx_commit_retries = 0u;
}

static unsigned int service_mux_pipe_owned(unsigned int *event_out)
{
    struct dwc3_mux_stats st;
    unsigned int moved = 0u;
    uint32_t prev_active, prev_gen, prev_idle, flush_req, now_idle, cur_gen;

    if (!native.core_initialized) return 0u;
    dwc3_mux_get_stats(native.core, &st);
    cur_gen = st.generation + usb_resume_epoch;

    prev_active = __atomic_load_n(&usb_mux_active_flag, __ATOMIC_RELAXED);
    prev_gen = __atomic_load_n(&usb_mux_gen_cached, __ATOMIC_RELAXED);
    prev_idle = __atomic_load_n(&usb_mux_tx_idle_flag, __ATOMIC_RELAXED);

    __atomic_store_n(&usb_mux_enabled_flag, st.enabled, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_active_flag, st.active, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_mps_cached, st.max_packet ? st.max_packet : 512u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_gen_cached, cur_gen, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mux_rx_bytes_cached, st.rx_bytes, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_mux_tx_bytes_cached, st.tx_bytes, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_mux_resets_cached, st.resets, __ATOMIC_RELAXED);
    __atomic_store_n(&usb_mux_drops_cached, st.drops, __ATOMIC_RELAXED);

    if (prev_active != st.active || prev_gen != cur_gen) {
        if (event_out) *event_out = 1u;
    }

    flush_req = __atomic_load_n(&usb_mux_tx_flush_req, __ATOMIC_ACQUIRE);
    if (flush_req != usb_mux_tx_flush_ack || !st.active || prev_gen != cur_gen) {
        uint32_t h = __atomic_load_n(&usb_mux_tx_spsc.head, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&usb_mux_tx_spsc.tail, __ATOMIC_RELAXED) != h) {
            __atomic_store_n(&usb_mux_tx_spsc.tail, h, __ATOMIC_RELEASE);
        }
        if (flush_req != usb_mux_tx_flush_ack || prev_gen != cur_gen) {
            uint32_t rh = __atomic_load_n(&usb_mux_rx_spsc.head, __ATOMIC_RELAXED);
            __atomic_store_n(&usb_mux_rx_floor, rh, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&usb_mux_zlp_req, 0u, __ATOMIC_RELEASE);
        usb_mux_tx_flush_ack = flush_req;
        usb_mux_tx_commit_retries = 0u;
    }

    if (!st.active) {
        __atomic_store_n(&usb_mux_tx_idle_flag, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&usb_mux_tx_ready_flag, 0u, __ATOMIC_RELEASE);
        usb_mux_tx_commit_retries = 0u;
        return 0u;
    }

    if (dwc3_mux_rx_ready(native.core)) {
        uint32_t rx_len = 0u;
        const uint8_t *rx_buf = dwc3_mux_rx_peek(native.core, &rx_len);
        if (rx_buf && rx_len > 0u) {
            if (mtp_spsc_free(&usb_mux_rx_spsc) >= rx_len) {
                (void)mtp_spsc_push(&usb_mux_rx_spsc, rx_buf, rx_len);
                dwc3_mux_rx_consume(native.core);
                moved = 1u;
            }
            if (event_out) *event_out = 1u;
        }
    }

    if (dwc3_mux_tx_can_submit(native.core)) {
        size_t avail = mtp_spsc_used(&usb_mux_tx_spsc);
        if (avail > 0u) {
            uint32_t cap = 0u;
            uint8_t *tx_buf = dwc3_mux_tx_buffer(native.core, &cap);
            if (tx_buf && cap > 0u) {
                uint32_t t0 = 0u;
                size_t want = avail < cap ? avail : cap;
                size_t got = mtp_spsc_peek(&usb_mux_tx_spsc, tx_buf, want, &t0);
                if (got > 0u) {
                    if (dwc3_mux_tx_commit(native.core, (uint32_t)got) == 0) {
                        __atomic_store_n(&usb_mux_tx_spsc.tail, t0 + (uint32_t)got, __ATOMIC_RELEASE);
                        usb_mux_tx_commit_retries = 0u;
                        moved = 1u;
                        if (event_out) *event_out = 1u;
                    } else if (++usb_mux_tx_commit_retries >= QUD_MTP_COMMIT_MAX_RETRIES) {
                        __atomic_store_n(&usb_mux_tx_spsc.tail, t0 + (uint32_t)got, __ATOMIC_RELEASE);
                        usb_mux_tx_commit_retries = 0u;
                    }
                }
            }
        } else if (__atomic_load_n(&usb_mux_zlp_req, __ATOMIC_ACQUIRE) != 0u) {
            if (dwc3_mux_tx_queue_zlp(native.core) == 0) {
                __atomic_store_n(&usb_mux_zlp_req, 0u, __ATOMIC_RELEASE);
                usb_mux_tx_commit_retries = 0u;
                moved = 1u;
            } else if (++usb_mux_tx_commit_retries >= QUD_MTP_COMMIT_MAX_RETRIES) {
                __atomic_store_n(&usb_mux_zlp_req, 0u, __ATOMIC_RELEASE);
                usb_mux_tx_commit_retries = 0u;
            }
        }
    }

    now_idle = (mtp_spsc_used(&usb_mux_tx_spsc) == 0u &&
                __atomic_load_n(&usb_mux_zlp_req, __ATOMIC_ACQUIRE) == 0u &&
                dwc3_mux_tx_idle(native.core)) ? 1u : 0u;
    __atomic_store_n(&usb_mux_tx_idle_flag, now_idle, __ATOMIC_RELEASE);
    {
        uint32_t can_tx = dwc3_mux_tx_can_submit(native.core) ? 1u : 0u;
        __atomic_store_n(&usb_mux_tx_ready_flag, can_tx, __ATOMIC_SEQ_CST);
        if (can_tx && usb_mux_tx_commit_retries == 0u &&
            (mtp_spsc_used(&usb_mux_tx_spsc) > 0u ||
             __atomic_load_n(&usb_mux_zlp_req, __ATOMIC_ACQUIRE) != 0u)) {
            moved = 1u;
        }
    }
    if (!prev_idle && now_idle && event_out) {
        *event_out = 1u;
    }
    return moved;
}

void qcom_usb_debug_poll(void)
{
    uint64_t flags;
    uint8_t control_bytes[SXNU_CONTROL_WORK_BYTES];
    struct qcom_usb_debug_status control_status = {0};
    uint32_t generation = 0;
    size_t control_bytes_count = 0;
    int observed = 0;
    unsigned int saw_control = 0;
    unsigned int saw_data = 0;
    unsigned int saw_ncm = 0;
    unsigned int saw_ncm_event = 0;
    unsigned int saw_mtp = 0;
    unsigned int saw_mtp_event = 0;
    unsigned int saw_mux = 0;
    unsigned int saw_mux_event = 0;
    if (__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE)) return;
    for (unsigned int iter = 0; iter < 32u; iter++) {
        unsigned int log_moved = 0;
        unsigned int data_moved = 0;
        unsigned int ncm_moved = 0;
        unsigned int ncm_ev = 0;
        unsigned int mtp_moved = 0;
        unsigned int mtp_ev = 0;
        unsigned int mux_moved = 0;
        unsigned int mux_ev = 0;
        observed = 0;
        control_bytes_count = 0;
        if (native.status.phase != QCOM_USB_DEBUG_ACTIVE ||
            __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE) ||
            !acquire(&flags)) break;
        if (__atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE)) { release(flags); break; }
        mtp_sync_status_code_owned();
        /* Fast-path pre-poll Port 1 TX staging (strict no-op during early boot / idle COM7;
         * stages active 200 KiB+ TX before dwc3_poll() handles XFERCOMPLETE to avoid mid-stream ZLP). */
        data_moved = data_stage_tx_prepoll_owned();
        (void)poll_owned_ex(&log_moved);
        data_moved |= service_data_pipe_owned();
        ncm_moved = service_ncm_pipe_owned(&ncm_ev);
        mtp_moved = service_mtp_pipe_owned(&mtp_ev);
        mux_moved = service_mux_pipe_owned(&mux_ev);
        if (ncm_ev) saw_ncm_event = 1u;
        if (mtp_ev) saw_mtp_event = 1u;
        if (mux_ev) saw_mux_event = 1u;
        if (data_moved || ncm_moved || mtp_moved || mux_moved) {
            unsigned int log_moved2 = 0u;
            if (data_moved) saw_data = 1u;
            if (ncm_moved) saw_ncm = 1u;
            if (mtp_moved) saw_mtp = 1u;
            if (mux_moved) saw_mux = 1u;
            (void)poll_owned_ex(&log_moved2);
            log_moved |= log_moved2;
            data_moved |= service_data_pipe_owned();
            ncm_moved |= service_ncm_pipe_owned(&ncm_ev);
            mtp_moved |= service_mtp_pipe_owned(&mtp_ev);
            mux_moved |= service_mux_pipe_owned(&mux_ev);
            if (ncm_ev) saw_ncm_event = 1u;
            if (mtp_ev) saw_mtp_event = 1u;
            if (mux_ev) saw_mux_event = 1u;
            if (data_moved) saw_data = 1u;
            if (ncm_moved) saw_ncm = 1u;
            if (mtp_moved) saw_mtp = 1u;
            if (mux_moved) saw_mux = 1u;
        }
        if (__atomic_load_n(&control_enabled, __ATOMIC_ACQUIRE) &&
            native.status.phase == QCOM_USB_DEBUG_ACTIVE) {
            buffer_status_owned();
            bytes_copy(&control_status, &native.status, sizeof(control_status));
            generation = dwc3_rx_generation(native.core);
            control_bytes_count = dwc3_read(native.core, control_bytes,
                                            sizeof(control_bytes));
            observed = 1;
        }
        release(flags);
        if (observed && control_bytes_count > 0u) {
            saw_control = 1u;
            control_service(control_bytes, control_bytes_count, generation, &control_status);
        } else if (!data_moved && !ncm_moved && !mtp_moved && !mux_moved) {
            /* Under 8-CPU burst logging, allow up to 8 bounded rounds of per-CPU -> main -> DWC3
             * log draining while re-enabling local IRQ/FIQ between rounds and checking NCM/MTP/MUX. */
            if (!log_moved || iter >= 7u) {
                break;
            }
        }
    }
    if ((saw_control || saw_data || saw_ncm || saw_mtp || saw_mux) &&
        !__atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE) && acquire(&flags)) {
        if (native.status.phase == QCOM_USB_DEBUG_ACTIVE &&
            !__atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE)) {
            unsigned int ncm_ev = 0;
            unsigned int mtp_ev = 0;
            unsigned int mux_ev = 0;
            unsigned int dm, nm, mm, xm;
            dm = data_stage_tx_prepoll_owned();
            (void)poll_owned();
            dm |= service_data_pipe_owned();
            nm = service_ncm_pipe_owned(&ncm_ev);
            mm = service_mtp_pipe_owned(&mtp_ev);
            xm = service_mux_pipe_owned(&mux_ev);
            if (ncm_ev) saw_ncm_event = 1u;
            if (mtp_ev) saw_mtp_event = 1u;
            if (mux_ev) saw_mux_event = 1u;
            if (dm || nm || mm || xm) {
                if (dm) saw_data = 1u;
                if (nm) saw_ncm = 1u;
                if (mm) saw_mtp = 1u;
                if (xm) saw_mux = 1u;
                (void)poll_owned();
            }
        }
        release(flags);
    }
    if (saw_data || saw_ncm || saw_mtp || saw_mux) {
        uint64_t freq = native.status.counter_frequency;
        if (freq)
            __atomic_store_n(&usb_data_burst_until, counter() + freq / 20u, __ATOMIC_RELEASE);
    }
    if (saw_data) {
        qcom_usb_data_callback cb = __atomic_load_n(&usb_data_on_io_cb, __ATOMIC_ACQUIRE);
        if (cb) cb();
    }
    if (saw_ncm_event) {
        qcom_usb_ncm_event_cb ncb = __atomic_load_n(&usb_ncm_on_event_cb, __ATOMIC_ACQUIRE);
        if (ncb) ncb();
    }
    if (saw_mtp_event) {
        qcom_usb_mtp_callback mcb = __atomic_load_n(&usb_mtp_on_io_cb, __ATOMIC_ACQUIRE);
        if (mcb) mcb();
    }
    if (saw_mux_event) {
        qcom_usb_mux_callback xcb = __atomic_load_n(&usb_mux_on_io_cb, __ATOMIC_ACQUIRE);
        if (xcb) xcb();
    }
    struct qcom_usb_screenshot_info shot_info;
    __atomic_store_n(&control_activity,
        (saw_control || qcom_usb_shot_info(&shot_info)) ? 1u : 0u, __ATOMIC_RELEASE);
}

int qcom_usb_debug_poll_active(void)
{
    if (__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE))
        return 0;
    uint64_t until = __atomic_load_n(&usb_data_burst_until, __ATOMIC_ACQUIRE);
    if (until && counter() < until) return 2;
    if (__atomic_load_n(&usb_data_ready_flag, __ATOMIC_ACQUIRE) &&
        (__atomic_load_n(&usb_data_tx_can_submit_flag, __ATOMIC_ACQUIRE) != 0u ||
         (spsc_used(&usb_data_tx_spsc) > 0u &&
          __atomic_load_n(&usb_data_tx_has_room_flag, __ATOMIC_ACQUIRE) != 0u))) return 2;
    if (__atomic_load_n(&usb_ncm_link_flag, __ATOMIC_ACQUIRE) &&
        ((__atomic_load_n(&usb_ncm_tx_ready_flag, __ATOMIC_ACQUIRE) != 0u &&
          ncm_ring_used(&usb_ncm_tx_ring) > 0u) ||
         __atomic_load_n(&usb_ncm_refresh_pending, __ATOMIC_ACQUIRE) != 0u)) return 2;
    if (__atomic_load_n(&usb_mtp_active_flag, __ATOMIC_ACQUIRE) &&
        ((__atomic_load_n(&usb_mtp_tx_ready_flag, __ATOMIC_ACQUIRE) != 0u &&
          (mtp_spsc_used(&usb_mtp_tx_spsc) > 0u ||
           __atomic_load_n(&usb_mtp_zlp_req, __ATOMIC_ACQUIRE) != 0u)) ||
         (__atomic_load_n(&usb_mtp_intr_ready_flag, __ATOMIC_ACQUIRE) != 0u &&
          mtp_ev_used() > 0u))) return 2;
    if (__atomic_load_n(&usb_mux_active_flag, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&usb_mux_tx_ready_flag, __ATOMIC_ACQUIRE) != 0u &&
        (mtp_spsc_used(&usb_mux_tx_spsc) > 0u ||
         __atomic_load_n(&usb_mux_zlp_req, __ATOMIC_ACQUIRE) != 0u)) return 2;
    return __atomic_load_n(&control_activity, __ATOMIC_ACQUIRE) != 0u ? 1 : 0;
}
void qcom_usb_debug_panic_prepare(void)
{
    /* An early panic can stall in platform/debugger handling before the final
     * spin hook. Diagnose PREPARING before entering those paths. */
    if (usb_diag_enabled && (native.status.phase == QCOM_USB_DEBUG_PREPARING ||
        (native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED && usb_diag_checkpoint)))
        diag_reset(100u + 2u * usb_diag_checkpoint);
}
void qcom_usb_debug_panic_drain(void)
{
    static const char end[] = "\nQCOM PANIC END\n";
    uint64_t flags, now;
    unsigned int iterations = 200000u, marker_queued = 0, announced = 0;
    char announcement[192];
    size_t announcement_bytes;
    if (usb_diag_enabled && (native.status.phase == QCOM_USB_DEBUG_PREPARING ||
        (native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED && usb_diag_checkpoint)))
        diag_reset(100u + 2u * usb_diag_checkpoint);
    /* panic_spin_forever can precede CPU-data initialization. Inactive USB
     * must not call cpu_number(), touch MMIO or acquire a guard in that case. */
    if (__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE)) return;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !acquire(&flags)) return;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE)) goto out;
    __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
    if (native.core_initialized) dwc3_irq_set_mask(native.core, 1);
    if (native.core_initialized && dwc3_apple_mode(native.core)) goto out;
    {
        char *p = append_text(announcement, "\nQCOM USB PANIC pending_at_start=");
        p = append_decimal(p, backlog_pending_total() + dwc3_queued(native.core));
        p = append_text(p, " dropped_at_start=");
        p = append_decimal(p, soc_usb_buffer_dropped(&usb_log_buffer) + dwc3_dropped(native.core));
        p = append_text(p, " buffer_capacity=");
        p = append_decimal(p, sizeof(usb_log_bytes));
        *p++ = '\n';
        announcement_bytes = (size_t)(p - announcement);
    }
    now = counter();
    native.deadline = now + native.status.counter_frequency * 2u;
    if (native.deadline < now) goto out;
    native.deadline_expired = 0; native.deadline_active = 1;
    while (iterations-- && !deadline_expired()) {
        if (!announced && DWC3_TX_BYTES - dwc3_queued(native.core) >= announcement_bytes)
            announced = dwc3_queue(native.core, announcement, announcement_bytes) == announcement_bytes;
        /* End marker follows all queued bytes, and appears only after there
         * is room for the entire marker. Never partially queue it. */
        if (announced && !marker_queued && dwc3_queued(native.core) == 0 &&
            backlog_pending_total() == 0) {
            char text[160];
            size_t bytes = loss_record(text, 1);
            (void)dwc3_queue(native.core, text, bytes);
            marker_queued = dwc3_queue(native.core, end, sizeof(end) - 1) == sizeof(end) - 1;
        }
        if (!poll_owned()) break;
        if (marker_queued && dwc3_queued(native.core) == 0 &&
            backlog_pending_total() == 0) break;
        delay_us(0, 10);
    }
    native.deadline_active = 0;
    if (native.deadline_expired) {
        native.status.error = QCOM_USB_DEBUG_DEADLINE_EXPIRED;
        if (native.status.io_failed) native.status.phase = QCOM_USB_DEBUG_IO_FAILED;
    }
out:
    buffer_status_owned();
    release(flags);
    if (usb_diag_enabled) diag_reset(10);
}
static int spin_acquire_usb_busy(uint64_t *saved_daif);

int qcom_usb_debug_stop(void)
{
    uint64_t flags;
    int ret = 0;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE && native.status.phase != QCOM_USB_DEBUG_IO_FAILED &&
        !native.lease.active && !native.dma_lease.active && !native.bypass_lease.active &&
        !native.status.vbus_owned && !native.status.phy_owned) return 0;
    if (native.status.stop_failed) return -1;
    if (!spin_acquire_usb_busy(&flags)) return -1;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE && native.status.phase != QCOM_USB_DEBUG_IO_FAILED &&
        !native.lease.active && !native.dma_lease.active && !native.bypass_lease.active &&
        !native.status.vbus_owned && !native.status.phy_owned)
        goto out;
    native.deadline_active = 0;
    __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
    if (native.core_initialized) dwc3_irq_set_mask(native.core, 1);
    {
        qcom_usb_irq_quiesce_cb qcb = __atomic_load_n(&usb_irq_quiesce_cb, __ATOMIC_ACQUIRE);
        if (qcb) qcb(1);
    }
    if ((native.core_initialized && dwc3_stop(native.core)) ||
        (!native.core_initialized && !halt_inherited())) {
        native.status.stop_failed = 1;
        fail(QCOM_USB_DEBUG_HALT_TIMEOUT, 0); ret = -1; goto out;
    }
    if (!restore_vbus() || !restore_identity() || !restore_bypass() || !restore_lease() || !restore_phy()) {
        fail(QCOM_USB_DEBUG_RESTORE_FAILED, 0); ret = -1; goto out;
    }
    data_mark_down_owned();
    ncm_mark_down_owned();
    mtp_mark_down_owned();
    mux_mark_down_owned();
    native.status.phase = QCOM_USB_DEBUG_STOPPED; ret = 1;
out:
    release(flags); return ret;
}
void qcom_usb_debug_get_status(struct qcom_usb_debug_status *status)
{
    uint64_t flags;
    if (!status || !acquire(&flags)) return;
    buffer_status_owned();
    bytes_copy(status, &native.status, sizeof(*status)); release(flags);
}

int qcom_usb_debug_is_suspended(void)
{
    return __atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) != 0u;
}

static int spin_acquire_usb_busy(uint64_t *saved_daif)
{
    unsigned int spins;
    for (spins = 0; spins < 50000u; spins++) {
        __asm__ volatile("mrs %0, daif\nmsr daifset, #3" : "=r"(*saved_daif) :: "memory");
        if (!__atomic_exchange_n(&usb_busy, 1u, __ATOMIC_ACQUIRE))
            return 1;
        __asm__ volatile("msr daif, %0" :: "r"(*saved_daif) : "memory");
        __asm__ volatile("yield" ::: "memory");
    }
    return 0;
}

static void build_active_identity(uint32_t mode, struct dwc3_identity *out, uint32_t *flags_out)
{
    if (mode == QCOM_USB_MODE_APPLE) {
        out->vid = 0x05ACu;
        out->pid = 0x12A8u;
        out->manufacturer = "Apple Inc.";
        out->product = "iPhone";
        out->serial = usb_apple_serial;
        *flags_out = DWC3_INIT_FLAG_APPLE_MODE |
                     (__atomic_load_n(&usb_apple_ncm_enable, __ATOMIC_ACQUIRE) ?
                      DWC3_INIT_FLAG_APPLE_NCM : 0u);
    } else {
        out->vid = QUD_USB_VID;
        out->pid = QUD_USB_PID;
        out->manufacturer = "UniXNU";
        out->product = QUD_USB_PRODUCT;
        out->serial = QUD_USB_SERIAL;
        *flags_out = __atomic_load_n(&usb_ncm_fallback_locked, __ATOMIC_ACQUIRE) ?
                     (DWC3_INIT_FLAG_NO_NCM | DWC3_INIT_FLAG_NO_MTP) : 0u;
    }
}

static void wake_all_workers_unlocked(void)
{
    qcom_usb_data_callback w1 = __atomic_load_n(&usb_data_wake_worker_cb, __ATOMIC_ACQUIRE);
    qcom_usb_ncm_event_cb  w2 = __atomic_load_n(&usb_ncm_wake_worker_cb, __ATOMIC_ACQUIRE);
    qcom_usb_mtp_callback  w3 = __atomic_load_n(&usb_mtp_wake_worker_cb, __ATOMIC_ACQUIRE);
    qcom_usb_mux_callback  w4 = __atomic_load_n(&usb_mux_wake_worker_cb, __ATOMIC_ACQUIRE);
    if (w1) w1();
    if (w2 && w2 != w1) w2();
    if (w3 && w3 != w1 && w3 != w2) w3();
    if (w4 && w4 != w1 && w4 != w2 && w4 != w3) w4();
}

static void notify_all_pipe_cbs_unlocked(void)
{
    qcom_usb_data_callback dcb = __atomic_load_n(&usb_data_on_io_cb, __ATOMIC_ACQUIRE);
    qcom_usb_ncm_event_cb  ncb = __atomic_load_n(&usb_ncm_on_event_cb, __ATOMIC_ACQUIRE);
    qcom_usb_mtp_callback  mcb = __atomic_load_n(&usb_mtp_on_io_cb, __ATOMIC_ACQUIRE);
    qcom_usb_mux_callback  xcb = __atomic_load_n(&usb_mux_on_io_cb, __ATOMIC_ACQUIRE);
    if (dcb) dcb();
    if (ncb) ncb();
    if (mcb) mcb();
    if (xcb) xcb();
}

int qcom_usb_debug_suspend_for_host(void)
{
    uint64_t flags;
    unsigned int expected = 0u;

    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !native.core_initialized ||
        native.status.stop_failed || __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE))
        return 0;
    if (!__atomic_compare_exchange_n(&usb_host_suspended, &expected, 1u, 0,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return 1; /* already suspended for host */
    if (!spin_acquire_usb_busy(&flags)) {
        __atomic_store_n(&usb_host_suspended, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    /* Silence DWC3 Event Buffer 0 + GIC SPI 165 before handing controller to xHCI Host. */
    __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
    dwc3_irq_set_mask(native.core, 1);
    {
        qcom_usb_irq_quiesce_cb qcb = __atomic_load_n(&usb_irq_quiesce_cb, __ATOMIC_ACQUIRE);
        if (qcb) qcb(1);
    }
    /* Stop DWC3 device core cleanly while RETAINING SMMU SID 0x40 bypass lease. */
    if (dwc3_stop(native.core) || !halt_inherited()) {
        /* Roll back INTMASK + GIC SPI 165 and wake poll workers so COM6/COM7 stay live. */
        dwc3_irq_set_mask(native.core, 0);
        __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&usb_host_suspended, 0u, __ATOMIC_RELEASE);
        release(flags);
        {
            qcom_usb_irq_quiesce_cb qcb = __atomic_load_n(&usb_irq_quiesce_cb, __ATOMIC_ACQUIRE);
            if (qcb) qcb(0);
        }
        wake_all_workers_unlocked();
        return 0;
    }
    /* Flush COM7/NCM/MTP/MUX device-side TX staging cleanly so Host takeover leaks zero stale state. */
    data_mark_down_owned();
    ncm_mark_down_owned();
    mtp_mark_down_owned();
    mux_mark_down_owned();
    release(flags);
    notify_all_pipe_cbs_unlocked();
    return 1;
}

int qcom_usb_debug_resume_device(void)
{
    struct dwc3_identity identity;
    struct dwc3_platform platform;
    uint64_t flags;
    uint64_t dma_device;
    uint32_t cur_mode, init_flags;
    int ret;

    if (!__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE))
        return native.status.phase == QCOM_USB_DEBUG_ACTIVE ? 1 : 0;
    if (!spin_acquire_usb_busy(&flags))
        return 0;
    native.status.io_failed = 0;
    native.deadline_active = 0;
    dma_device = (native.status.dma_mode == QCOM_USB_DEBUG_DMA_PRIVATE_TRANSLATED) ?
                 native.status.dma_iova : native.status.dma_pa;
    bytes_zero(&platform, sizeof(platform));
    platform.read32 = core_read;
    platform.write32 = core_write;
    platform.delay_us = delay_us;
    platform.dma_sync = dma_sync;
    platform.barrier = barrier;
    platform.trace = core_trace;
    cur_mode = __atomic_load_n(&usb_current_mode, __ATOMIC_ACQUIRE);
    build_active_identity(cur_mode, &identity, &init_flags);
    ret = dwc3_init_flags(usb_context, sizeof(usb_context), &platform, &identity,
                          usb_dma, dma_device, sizeof(usb_dma), init_flags);
    if (ret || native.status.io_failed) {
        release(flags);
        return 0;
    }
    ret = dwc3_start(native.core);
    if (ret || native.status.io_failed) {
        (void)dwc3_stop(native.core);
        release(flags);
        return 0;
    }
    /* Advance monotonic resume epoch so COM7/NCM/MTP/MUX generations never collide across
     * HOST -> DEVICE hot-reinit (guarantees userspace daemons observe ECONNRESET & resync). */
    usb_resume_epoch += 0x10000u;
    data_sync_init_owned();
    ncm_sync_init_owned();
    mtp_sync_init_owned();
    mux_sync_init_owned();
    /* Bounded 250 ms re-enumeration burst window so the poll worker drains USB reset/setup
     * and re-arms INTID 165 cleanly without any permanent idle wakeups. */
    if (native.status.counter_frequency) {
        __atomic_store_n(&usb_data_burst_until,
                         counter() + native.status.counter_frequency / 4u, __ATOMIC_RELEASE);
    }
    native.status.phase = QCOM_USB_DEBUG_ACTIVE;
    __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_host_suspended, 0u, __ATOMIC_RELEASE);
    release(flags);
    {
        qcom_usb_irq_quiesce_cb qcb = __atomic_load_n(&usb_irq_quiesce_cb, __ATOMIC_ACQUIRE);
        if (qcb) qcb(0);
    }
    wake_all_workers_unlocked();
    notify_all_pipe_cbs_unlocked();
    return 1;
}

uint32_t qcom_usb_get_mode(void)
{
    return __atomic_load_n(&usb_current_mode, __ATOMIC_ACQUIRE);
}

uint32_t qcom_usb_get_apple_ncm(void)
{
    return __atomic_load_n(&usb_apple_ncm_enable, __ATOMIC_ACQUIRE);
}

void qcom_usb_set_apple_ncm(uint32_t enable)
{
    __atomic_store_n(&usb_apple_ncm_enable, enable ? 1u : 0u, __ATOMIC_RELEASE);
}

int qcom_usb_set_apple_serial(const char *serial)
{
    uint64_t flags;
    size_t len = 0u;
    if (!serial) return -1;
    while (len < 44u && serial[len] != '\0') {
        unsigned char c = (unsigned char)serial[len];
        if (c < 32u || c > 126u) return -1;
        len++;
    }
    if (len == 0u || serial[len] != '\0') return -1;
    if (!spin_acquire_usb_busy(&flags)) return -2;
    bytes_copy(usb_apple_serial, serial, len);
    usb_apple_serial[len] = '\0';
    release(flags);
    return 0;
}

int qcom_usb_mode_switch_begin(void)
{
    uint64_t flags;
    unsigned int expected = 0u;

    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !native.core_initialized ||
        native.status.stop_failed || __atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE)) {
        return 0;
    }
    if (!__atomic_compare_exchange_n(&usb_mode_switching, &expected, 1u, 0,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return 0;
    }
    if (!spin_acquire_usb_busy(&flags)) {
        __atomic_store_n(&usb_mode_switching, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE ||
        __atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE)) {
        release(flags);
        __atomic_store_n(&usb_mode_switching, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
    dwc3_irq_set_mask(native.core, 1);
    {
        qcom_usb_irq_quiesce_cb qcb = __atomic_load_n(&usb_irq_quiesce_cb, __ATOMIC_ACQUIRE);
        if (qcb) qcb(1);
    }
    if (dwc3_stop(native.core)) {
        dwc3_irq_set_mask(native.core, 0);
        __atomic_store_n(&usb_mode_switching, 0u, __ATOMIC_RELEASE);
        release(flags);
        {
            qcom_usb_irq_quiesce_cb qcb = __atomic_load_n(&usb_irq_quiesce_cb, __ATOMIC_ACQUIRE);
            if (qcb) qcb(0);
        }
        wake_all_workers_unlocked();
        return 0;
    }
    data_mark_down_owned();
    ncm_mark_down_owned();
    mtp_mark_down_owned();
    mux_mark_down_owned();
    release(flags);
    notify_all_pipe_cbs_unlocked();
    return 1;
}

int qcom_usb_mode_switch_finish(uint32_t mode)
{
    struct dwc3_identity identity;
    struct dwc3_platform platform;
    uint64_t flags;
    uint64_t dma_device;
    uint32_t init_flags, target_mode;
    int ret;

    if (mode > QCOM_USB_MODE_APPLE ||
        !__atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE)) {
        return 0;
    }
    if (!spin_acquire_usb_busy(&flags)) {
        return 0;
    }
    target_mode = mode;
    native.status.io_failed = 0;
    native.deadline_active = 0;
    dma_device = (native.status.dma_mode == QCOM_USB_DEBUG_DMA_PRIVATE_TRANSLATED) ?
                 native.status.dma_iova : native.status.dma_pa;
    bytes_zero(&platform, sizeof(platform));
    platform.read32 = core_read;
    platform.write32 = core_write;
    platform.delay_us = delay_us;
    platform.dma_sync = dma_sync;
    platform.barrier = barrier;
    platform.trace = core_trace;

    build_active_identity(target_mode, &identity, &init_flags);
    ret = dwc3_init_flags(usb_context, sizeof(usb_context), &platform, &identity,
                          usb_dma, dma_device, sizeof(usb_dma), init_flags);
    if (!ret && !native.status.io_failed) {
        ret = dwc3_start(native.core);
    }
    if ((ret || native.status.io_failed) && target_mode == QCOM_USB_MODE_APPLE) {
        /* Fail-closed rollback to Mode 0 DEBUG if Apple initialization failed. */
        (void)dwc3_stop(native.core);
        native.status.io_failed = 0;
        target_mode = QCOM_USB_MODE_DEBUG;
        build_active_identity(target_mode, &identity, &init_flags);
        ret = dwc3_init_flags(usb_context, sizeof(usb_context), &platform, &identity,
                              usb_dma, dma_device, sizeof(usb_dma), init_flags);
        if (!ret && !native.status.io_failed) {
            ret = dwc3_start(native.core);
        }
    }
    if (ret || native.status.io_failed) {
        (void)dwc3_stop(native.core);
        native.status.phase = QCOM_USB_DEBUG_IO_FAILED;
        __atomic_store_n(&usb_mode_switching, 0u, __ATOMIC_RELEASE);
        release(flags);
        return 0;
    }
    usb_resume_epoch += 0x10000u;
    __atomic_store_n(&usb_current_mode, target_mode, __ATOMIC_RELEASE);
    data_sync_init_owned();
    ncm_sync_init_owned();
    mtp_sync_init_owned();
    mux_sync_init_owned();
    if (native.status.counter_frequency) {
        __atomic_store_n(&usb_data_burst_until,
                         counter() + native.status.counter_frequency / 4u, __ATOMIC_RELEASE);
    }
    native.status.phase = QCOM_USB_DEBUG_ACTIVE;
    __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&usb_mode_switching, 0u, __ATOMIC_RELEASE);
    release(flags);
    {
        qcom_usb_irq_quiesce_cb qcb = __atomic_load_n(&usb_irq_quiesce_cb, __ATOMIC_ACQUIRE);
        if (qcb) qcb(0);
    }
    wake_all_workers_unlocked();
    notify_all_pipe_cbs_unlocked();
    return (target_mode == mode) ? 1 : -1;
}

void qcom_usb_debug_set_irq_quiesce_cb(qcom_usb_irq_quiesce_cb cb)
{
    __atomic_store_n(&usb_irq_quiesce_cb, cb, __ATOMIC_RELEASE);
}

int qcom_usb_debug_irq_top_half(void)
{
    volatile uint32_t *gevntsiz;
    uint32_t cur;
    if (__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE) ||
        native.status.phase != QCOM_USB_DEBUG_ACTIVE || !native.usb_va)
        return 0;
    __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
    gevntsiz = (volatile uint32_t *)(uintptr_t)(native.usb_va + USB_GEVNTSIZ0);
    barrier(0);
    cur = *gevntsiz;
    *gevntsiz = USB_EVENT_BYTES | USB_GEVNTSIZ_INTMASK;
    /* Posted-write readback: flush SNOC/AXI write buffer before GICv3 EOI so
     * level-sensitive INTID 165 de-asserts cleanly without spurious re-trigger. */
    (void)*gevntsiz;
    barrier(0);
    return (cur & USB_GEVNTSIZ_INTMASK) == 0u ? 1 : 0;
}

int qcom_usb_debug_irq_arm(void)
{
    uint64_t flags;
    int armed = 0;
    if (__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE) ||
        native.status.phase != QCOM_USB_DEBUG_ACTIVE)
        return 0;
    if (!acquire(&flags)) return 0;
    if (!__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE) &&
        native.status.phase == QCOM_USB_DEBUG_ACTIVE && native.core_initialized) {
        int pending_evt = dwc3_event_pending_bytes(native.core) != 0u;
        int pending_rx = dwc3_rx_pending(native.core) != 0u ||
                         (dwc3_data_rx_pending(native.core) != 0u &&
                          spsc_free(&usb_data_rx_spsc) != 0u);
        int pending_log_tx = dwc3_ready(native.core) &&
                             backlog_pending_total() != 0u;
        int pending_data_tx = dwc3_data_ready(native.core) &&
                              (dwc3_data_tx_can_submit(native.core) ||
                               (spsc_used(&usb_data_tx_spsc) != 0u &&
                                dwc3_data_tx_free(native.core) != 0u));
        int pending_ncm_rx = dwc3_ncm_rx_ready(native.core) &&
                             ncm_ring_free(&usb_ncm_rx_ring) >= USB_NCM_MAX_DATAGRAMS;
        int pending_ncm_tx = dwc3_ncm_tx_can_submit(native.core) &&
                             usb_ncm_tx_commit_retries == 0u &&
                             ncm_ring_used(&usb_ncm_tx_ring) != 0u;
        int pending_ncm_ref = __atomic_load_n(&usb_ncm_refresh_pending, __ATOMIC_ACQUIRE) != 0u;
        uint32_t mtp_rx_len = 0u;
        int pending_mtp_rx = dwc3_mtp_rx_peek(native.core, &mtp_rx_len) != 0 &&
                             mtp_rx_len > 0u &&
                             mtp_spsc_free(&usb_mtp_rx_spsc) >= mtp_rx_len;
        int pending_mtp_tx = dwc3_mtp_tx_can_submit(native.core) &&
                             usb_mtp_tx_commit_retries == 0u &&
                             (mtp_spsc_used(&usb_mtp_tx_spsc) > 0u ||
                              __atomic_load_n(&usb_mtp_zlp_req, __ATOMIC_ACQUIRE) != 0u);
        int pending_mtp_ev = dwc3_mtp_active(native.core) &&
                             __atomic_load_n(&usb_mtp_intr_ready_flag, __ATOMIC_ACQUIRE) != 0u &&
                             mtp_ev_used() != 0u;
        uint32_t mux_rx_len = 0u;
        int pending_mux_rx = dwc3_mux_rx_peek(native.core, &mux_rx_len) != 0 &&
                             mux_rx_len > 0u &&
                             mtp_spsc_free(&usb_mux_rx_spsc) >= mux_rx_len;
        int pending_mux_tx = dwc3_mux_tx_can_submit(native.core) &&
                             usb_mux_tx_commit_retries == 0u &&
                             (mtp_spsc_used(&usb_mux_tx_spsc) > 0u ||
                              __atomic_load_n(&usb_mux_zlp_req, __ATOMIC_ACQUIRE) != 0u);
        if (!pending_evt && !pending_rx && !pending_log_tx && !pending_data_tx &&
            !pending_ncm_rx && !pending_ncm_tx && !pending_ncm_ref &&
            !pending_mtp_rx && !pending_mtp_tx && !pending_mtp_ev &&
            !pending_mux_rx && !pending_mux_tx) {
            __atomic_store_n(&usb_irq_armed, 1u, __ATOMIC_RELEASE);
            dwc3_irq_set_mask(native.core, 0);
            armed = 1;
        } else {
            __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
            dwc3_irq_set_mask(native.core, 1);
        }
    }
    release(flags);
    return armed;
}

void qcom_usb_debug_irq_disarm(void)
{
    uint64_t flags;
    __atomic_store_n(&usb_irq_armed, 0u, __ATOMIC_RELEASE);
    if (__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE) ||
        !native.core_initialized)
        return;
    if (!acquire(&flags)) return;
    if (!__atomic_load_n(&usb_host_suspended, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&usb_mode_switching, __ATOMIC_ACQUIRE) &&
        native.core_initialized)
        dwc3_irq_set_mask(native.core, 1);
    release(flags);
}
