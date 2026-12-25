/* SPDX-License-Identifier: MPL-2.0 */
#import <CoreFoundation/CoreFoundation.h>
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <mach/mach.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

#include "battery_health_core.h"

extern kern_return_t bootstrap_look_up(mach_port_t bp, const char *service_name, mach_port_t *sp);

#define RW_BH_DISABLE_FLAG "/var/jb/.battery_health_disabled"

typedef uint32_t (*fn_io_get_matching_t)(uint32_t, CFDictionaryRef);
typedef CFDictionaryRef (*fn_io_service_matching_t)(const char *);
typedef int (*fn_io_reg_create_props_t)(uint32_t, CFMutableDictionaryRef *, CFAllocatorRef, uint32_t);
typedef int (*fn_io_obj_release_t)(uint32_t);
typedef CFTypeRef (*fn_iops_copy_info_t)(void);
typedef CFArrayRef (*fn_iops_copy_list_t)(CFTypeRef);
typedef CFDictionaryRef (*fn_iops_get_desc_t)(CFTypeRef, CFTypeRef);

static pthread_mutex_t g_bh_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_obc_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_bh_hooked_res = 0;
static volatile int g_bh_hooked_bhui = 0;
static volatile int g_bh_hooked_ios27 = 0;
static volatile int g_bh_hooked_usage_ui = 0;
static volatile int g_bh_hooked_charging_ui = 0;
static volatile int g_bh_hooked_obc = 0;
static volatile int g_bh_hooked_powerlog = 0;
static volatile int g_bh_in_register = 0;
static volatile int g_bh_async_pending = 0;
static IMP g_orig_bhui_get_info = NULL;
static IMP g_orig_bui_query_backend = NULL;
static IMP g_orig_bui_run_query = NULL;
static IMP g_orig_backend_query_backend = NULL;
static IMP g_orig_csp_refresh_ps = NULL;
static IMP g_orig_csp_ps_changed = NULL;

/* Local persisted Optimized Battery Charging / Charge Limit state (zero XPC). */
#define RW_OBC_PREFS_DOMAIN CFSTR("com.hakios.battery.smartcharging")
#define RW_MCL_USER_OVERRIDE_KEY CFSTR("mclUserOverride")
static bool g_obc_loaded = false;
static NSUInteger g_obc_state = 1;       /* 0 = disabled, 1 = enabled, 3 = temp-disabled */
static uint8_t g_mcl_limit = 100;        /* 80..100 */
static NSUInteger g_mcl_state = 0;       /* 0 = disabled, 1 = enabled, 3 = temp-disabled */
static NSUInteger g_cec_state = 0;       /* 0 = disabled */
static void rw_bh_ensure_powerui_hooks(Class obcCls);

static void
rw_bh_log(const char *fmt, ...)
{
    char buf[384];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    os_log(OS_LOG_DEFAULT, "hakios-bh: %{public}s", buf);
    int fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
    if (fd >= 0) {
        char line[420];
        int m = snprintf(line, sizeof(line), "hakios-bh: %s\n", buf);
        if (m > 0) (void)write(fd, line, (size_t)m);
        close(fd);
    }
}

static bool
rw_bh_read_sysctl_int(const char *name, int *out)
{
    int v = 0;
    size_t sz = sizeof(v);
    if (name == NULL || out == NULL) {
        return false;
    }
    if (sysctlbyname(name, &v, &sz, NULL, 0) != 0 || sz != sizeof(v)) {
        return false;
    }
    *out = v;
    return true;
}

static void
rw_bh_read_cf_int(CFDictionaryRef d, CFStringRef key, int64_t *out, bool *found)
{
    if (d == NULL || key == NULL) {
        return;
    }
    CFTypeRef v = CFDictionaryGetValue(d, key);
    if (v != NULL && CFGetTypeID(v) == CFNumberGetTypeID()) {
        int64_t tmp = 0;
        if (CFNumberGetValue((CFNumberRef)v, kCFNumberSInt64Type, &tmp)) {
            if (out != NULL) {
                *out = tmp;
            }
            if (found != NULL) {
                *found = true;
            }
        }
    }
}

static void
rw_bh_read_cf_bool(CFDictionaryRef d, CFStringRef key, bool *out)
{
    if (d == NULL || key == NULL || out == NULL) {
        return;
    }
    CFTypeRef v = CFDictionaryGetValue(d, key);
    if (v != NULL && CFGetTypeID(v) == CFBooleanGetTypeID()) {
        *out = CFBooleanGetValue((CFBooleanRef)v) ? true : false;
    }
}

static void
rw_bh_read_live_metrics(rw_bh_metrics_t *m)
{
    static volatile int resolved = 0;
    static fn_io_get_matching_t fn_get_svc = NULL;
    static fn_io_service_matching_t fn_matching = NULL;
    static fn_io_reg_create_props_t fn_props = NULL;
    static fn_io_obj_release_t fn_release = NULL;
    static fn_iops_copy_info_t fn_iops_info = NULL;
    static fn_iops_copy_list_t fn_iops_list = NULL;
    static fn_iops_get_desc_t fn_iops_desc = NULL;
    bool got_design = false;
    bool got_soc = false;

    memset(m, 0, sizeof(*m));

    if (!__atomic_load_n(&resolved, __ATOMIC_ACQUIRE)) {
        pthread_mutex_lock(&g_bh_lock);
        if (!__atomic_load_n(&resolved, __ATOMIC_RELAXED)) {
            void *h = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_LAZY | RTLD_LOCAL);
            if (h != NULL) {
                fn_get_svc = (fn_io_get_matching_t)dlsym(h, "IOServiceGetMatchingService");
                fn_matching = (fn_io_service_matching_t)dlsym(h, "IOServiceMatching");
                fn_props = (fn_io_reg_create_props_t)dlsym(h, "IORegistryEntryCreateCFProperties");
                fn_release = (fn_io_obj_release_t)dlsym(h, "IOObjectRelease");
                fn_iops_info = (fn_iops_copy_info_t)dlsym(h, "IOPSCopyPowerSourcesInfo");
                fn_iops_list = (fn_iops_copy_list_t)dlsym(h, "IOPSCopyPowerSourcesList");
                fn_iops_desc = (fn_iops_get_desc_t)dlsym(h, "IOPSGetPowerSourceDescription");
            }
            __atomic_store_n(&resolved, 1, __ATOMIC_RELEASE);
        }
        pthread_mutex_unlock(&g_bh_lock);
    }

    if (fn_get_svc != NULL && fn_matching != NULL && fn_props != NULL && fn_release != NULL) {
        CFDictionaryRef match = fn_matching("IOPMPowerSource");
        if (match != NULL) {
            uint32_t svc = fn_get_svc(0u, match);
            if (svc != 0u) {
                CFMutableDictionaryRef props = NULL;
                if (fn_props(svc, &props, kCFAllocatorDefault, 0u) == 0 && props != NULL) {
                    int64_t val = 0;
                    bool got = false;
                    rw_bh_read_cf_int(props, CFSTR("CurrentCapacity"), &val, &got);
                    if (got) {
                        m->current_capacity_pct = (int32_t)val;
                        got_soc = true;
                    }
                    got = false;
                    rw_bh_read_cf_int(props, CFSTR("AppleRawCurrentCapacity"), &val, &got);
                    if (got) m->raw_current_mah = (int32_t)val;
                    got = false;
                    rw_bh_read_cf_int(props, CFSTR("NominalChargeCapacity"), &val, &got);
                    if (got && val > 0) m->full_mah = (int32_t)val;
                    if (m->full_mah <= 0) {
                        got = false;
                        rw_bh_read_cf_int(props, CFSTR("AppleRawMaxCapacity"), &val, &got);
                        if (got && val > 0) m->full_mah = (int32_t)val;
                    }
                    got = false;
                    rw_bh_read_cf_int(props, CFSTR("DesignCapacity"), &val, &got);
                    if (got && val > 0) {
                        m->design_mah = (int32_t)val;
                        got_design = true;
                    }
                    got = false;
                    rw_bh_read_cf_int(props, CFSTR("CycleCount"), &val, &got);
                    if (got && val >= 0) m->cycle_count = (uint32_t)val;
                    got = false;
                    rw_bh_read_cf_int(props, CFSTR("Temperature"), &val, &got);
                    if (got) m->temp_hundredths_c = (int32_t)val;
                    got = false;
                    rw_bh_read_cf_int(props, CFSTR("Voltage"), &val, &got);
                    if (got) m->batt_mv = (int32_t)val;
                    got = false;
                    rw_bh_read_cf_int(props, CFSTR("InstantAmperage"), &val, &got);
                    if (!got) rw_bh_read_cf_int(props, CFSTR("Amperage"), &val, &got);
                    if (got) m->instant_ma = (int32_t)val;

                    rw_bh_read_cf_bool(props, CFSTR("ExternalConnected"), &m->external_connected);
                    rw_bh_read_cf_bool(props, CFSTR("IsCharging"), &m->is_charging);
                    rw_bh_read_cf_bool(props, CFSTR("FullyCharged"), &m->fully_charged);
                    CFRelease(props);
                }
                (void)fn_release(svc);
            }
        }
    }

    if (!got_soc && fn_iops_info != NULL && fn_iops_list != NULL && fn_iops_desc != NULL) {
        CFTypeRef info = fn_iops_info();
        if (info != NULL) {
            CFArrayRef list = fn_iops_list(info);
            if (list != NULL) {
                if (CFArrayGetCount(list) > 0) {
                    CFDictionaryRef d = fn_iops_desc(info, CFArrayGetValueAtIndex(list, 0));
                    if (d != NULL) {
                        int64_t val = 0;
                        bool got = false;
                        rw_bh_read_cf_int(d, CFSTR("Current Capacity"), &val, &got);
                        if (got) {
                            m->current_capacity_pct = (int32_t)val;
                            got_soc = true;
                        }
                        rw_bh_read_cf_bool(d, CFSTR("Is Charging"), &m->is_charging);
                        CFTypeRef pss = CFDictionaryGetValue(d, CFSTR("Power Source State"));
                        if (pss != NULL && CFGetTypeID(pss) == CFStringGetTypeID() &&
                            CFEqual((CFStringRef)pss, CFSTR("AC Power"))) {
                            m->external_connected = true;
                        }
                    }
                }
                CFRelease(list);
            }
            CFRelease(info);
        }
    }

    /* Fall back to live kernel battery sysctls (drivers/board/battery.c) when IOKit omits fields */
    int sv = 0;
    if (m->full_mah <= 0 && rw_bh_read_sysctl_int("kern.hakios.battery_full_uah", &sv) && sv > 0) {
        m->full_mah = (int32_t)((sv + 500) / 1000);
    }
    if (!got_design && rw_bh_read_sysctl_int("kern.hakios.battery_design_uah", &sv) && sv > 0) {
        m->design_mah = (int32_t)((sv + 500) / 1000);
        got_design = true;
    }
    if (m->cycle_count == 0u && rw_bh_read_sysctl_int("kern.hakios.battery_cycles", &sv) && sv > 0) {
        m->cycle_count = (uint32_t)sv;
    }
    if (!got_soc && rw_bh_read_sysctl_int("kern.hakios.battery_soc", &sv) && sv >= 0 && sv <= 100) {
        m->current_capacity_pct = (int32_t)sv;
    }
    if (m->batt_mv <= 0 && rw_bh_read_sysctl_int("kern.hakios.battery_voltage_mv", &sv) && sv > 0) {
        m->batt_mv = (int32_t)sv;
    }
    if (m->instant_ma == 0 && rw_bh_read_sysctl_int("kern.hakios.battery_current_ma", &sv) && sv != 0) {
        m->instant_ma = (int32_t)sv;
    }
    if (m->temp_hundredths_c == 0 && rw_bh_read_sysctl_int("kern.hakios.battery_temperature_c", &sv) &&
        sv >= -40 && sv <= 100) {
        m->temp_hundredths_c = (int32_t)(sv * 100);
    }
    if (!m->external_connected && rw_bh_read_sysctl_int("kern.hakios.battery_charger_present", &sv) && sv > 0) {
        m->external_connected = true;
    }
    if (!m->is_charging && rw_bh_read_sysctl_int("kern.hakios.battery_charging", &sv) && sv > 0) {
        m->is_charging = true;
    }
    if (!got_design) {
        m->design_mah = (int32_t)RW_BH_DEFAULT_DESIGN_MAH;
    }
}

static void
rw_bh_load_summary(rw_bh_summary_t *out)
{
    rw_bh_metrics_t m;
    rw_bh_read_live_metrics(&m);
    rw_bh_build_summary(&m, out);
}

/* ---- BatteryUIResourceClass (+) data provider hooks (iOS 26 compatibility; safe no-op on 24B119) ---- */

static int
rw_bh_res_max_capacity(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) {
        *err = nil;
    }
    rw_bh_summary_t s;
    rw_bh_load_summary(&s);
    return (int)s.max_capacity_pct;
}

static int
rw_bh_res_svc_state(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    rw_bh_summary_t s;
    rw_bh_load_summary(&s);
    /* BatteryUsageUI 24B119 verified: 0 = Normal ("NORMAL_STATE"), 1..6/11 = Service ("BATTERY_SERVICE") */
    return s.is_service_recommended ? 1 : 0;
}

static int
rw_bh_res_svc_flags(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return 0;
}

static int
rw_bh_res_genuine_status(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    /* BatteryUsageUI 24B119 verified: 1 = Genuine (2 = Unverified, -1 = Unavailable) */
    return 1;
}

static int
rw_bh_res_mgmt_state(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    /* BatteryUsageUI: 2 = Normal peak performance (non-zero clears spinner) */
    return 2;
}

static BOOL
rw_bh_res_is_unverified(id self, SEL _cmd, int st, int sv)
{
    (void)self;
    (void)_cmd;
    (void)st;
    (void)sv;
    return NO;
}

static BOOL
rw_bh_res_data_unavailable(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return NO;
}

static void
rw_bh_bhui_get_info(id self, SEL _cmd)
{
    if (g_orig_bhui_get_info != NULL) {
        ((void (*)(id, SEL))g_orig_bhui_get_info)(self, _cmd);
    }
    if (access(RW_BH_DISABLE_FLAG, F_OK) == 0) {
        return;
    }
    rw_bh_summary_t s;
    rw_bh_load_summary(&s);
    SEL s_set_cyc = sel_registerName("setBatteryCycleCount:");
    if ([self respondsToSelector:s_set_cyc]) {
        NSNumber *cyc = [NSNumber numberWithUnsignedInt:s.cycle_count];
        ((void (*)(id, SEL, id))objc_msgSend)(self, s_set_cyc, cyc);
    }
}

/* ---- iOS 27 (24B119) BatteryHealthUIInformation & BatteryHealthUIPackInformation hooks ---- */

static NSInteger
rw_bh_info_max_capacity(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    rw_bh_summary_t s;
    rw_bh_load_summary(&s);
    return (NSInteger)s.max_capacity_pct;
}

static NSInteger
rw_bh_info_cycle_count(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    rw_bh_summary_t s;
    rw_bh_load_summary(&s);
    return (NSInteger)s.cycle_count;
}

static NSInteger
rw_bh_info_health_determination(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    rw_bh_summary_t s;
    rw_bh_load_summary(&s);
    /* BatteryUsageUI 24B119 verified (0x43cf0, 0x453bc): 0 = Normal, 1 = Service, 2 = Unverified, -1 = Unavailable */
    return s.is_service_recommended ? 1 : 0;
}

static int
rw_bh_info_svc_state(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    rw_bh_summary_t s;
    rw_bh_load_summary(&s);
    return s.is_service_recommended ? 1 : 0;
}

static uint64_t
rw_bh_info_zero_u64(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return 0ULL;
}

static NSInteger
rw_bh_info_one_nsint(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return 1;
}

static NSInteger
rw_bh_info_mgmt_state_nsint(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return 2;
}

static int
rw_bh_info_mgmt_state_sync(id self, SEL _cmd, BOOL sync)
{
    (void)self;
    (void)_cmd;
    (void)sync;
    return 2;
}

static int
rw_bh_info_genuine_one(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return 1;
}

static int
rw_bh_pack_genuine_for_idx(id self, SEL _cmd, NSInteger idx)
{
    (void)self;
    (void)_cmd;
    (void)idx;
    return 1;
}

static BOOL
rw_bh_info_no(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return NO;
}

static BOOL
rw_bh_info_yes(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return YES;
}

static BOOL
rw_bh_info_known_svc(id self, SEL _cmd, int st)
{
    (void)self;
    (void)_cmd;
    (void)st;
    return YES;
}

static bool
rw_bh_powerlog_absent(void)
{
    mach_port_t port = MACH_PORT_NULL;
    /* 24B119 verified in com.apple.powerlogHelperd.plist & PowerLog.framework (0x1baa8e4b6) */
    kern_return_t kr = bootstrap_look_up(bootstrap_port, "com.apple.powerlogHelperd.XPCService.xpc", &port);
    if (port != MACH_PORT_NULL) {
        mach_port_deallocate(mach_task_self(), port);
    }
    return kr != KERN_SUCCESS || port == MACH_PORT_NULL;
}

static NSDictionary *
rw_bh_make_battery_fallback_response(void)
{
    rw_bh_metrics_t m;
    rw_bh_read_live_metrics(&m);
    int level = (m.current_capacity_pct >= 0 && m.current_capacity_pct <= 100) ? m.current_capacity_pct : 100;
    double now_ts = (double)time(NULL);
    NSNumber *nVer = @1.0;
    NSNumber *nTs = @(now_ts);
    NSNumber *nLvl = @(level);
    NSArray *emptyArr = @[];
    NSDictionary *pt = @{
        @"PLBatteryUITimestampKey": nTs,
        @"PLBatteryUIBatteryLevelsKey": nLvl,
    };
    NSDictionary *g24Inner = @{
        @"PLBatteryUIBatteryLevelsKey": @[pt],
        @"PLBatteryUIQueryTime": nTs,
        @"PLBatteryUIGraphScreenOnUsageTimeKey": @0,
        @"PLBatteryUIGraphScreenOffUsageTimeKey": @0,
    };
    NSDictionary *g24 = @{
        @"PLBatteryUIAppArrayKey": emptyArr,
        @"PLBatteryUIGraphKey": g24Inner,
    };
    NSDictionary *gdays = @{
        @"PLBatteryUIAppArrayKey": emptyArr,
        @"PLBatteryUIGraphKey": @{},
    };
    NSDictionary *lastChg = @{
        @"PLBatteryUITimestampKey": nTs,
        @"PLBatteryUIBatteryLevelsKey": nLvl,
    };
    return @{
        @"PLBatteryUIXPCVersionKey": nVer,
        @"endOfDay": nTs,
        @"Graph": @{},
        @"Breakdown": @{},
        @"PLBatteryUIQueryTime": nTs,
        @"PLBatteryUIAppArrayKey": emptyArr,
        @"PLBatteryUISuggestionArrayKey": emptyArr,
        @"PLBatteryUILastChargeKey": lastChg,
        @"PLBatteryUIGraph24hrs": g24,
        @"PLBatteryUIGraphDays": gdays,
    };
}

static void
rw_bui_run_query(id self, SEL _cmd)
{
    if (rw_bh_powerlog_absent()) {
        static volatile int logged = 0;
        NSDictionary *resp = rw_bh_make_battery_fallback_response();
        if (resp != nil && [self respondsToSelector:sel_registerName("setQueryResult:")]) {
            ((void (*)(id, SEL, id))objc_msgSend)(self, sel_registerName("setQueryResult:"), resp);
        }
        if (__sync_bool_compare_and_swap(&logged, 0, 1)) {
            rw_bh_log("battery graph fast fallback (powerlogHelperd absent)");
        }
        return;
    }
    if (g_orig_bui_run_query != NULL) {
        ((void (*)(id, SEL))g_orig_bui_run_query)(self, _cmd);
    }
}

static void
rw_bui_query_backend(id self, SEL _cmd, id query, void (^completion)(id))
{
    if (rw_bh_powerlog_absent()) {
        static volatile int logged = 0;
        if (__sync_bool_compare_and_swap(&logged, 0, 1)) {
            rw_bh_log("queryBackend fast fallback (powerlogHelperd absent)");
        }
        if (completion != nil) {
            void (^copied)(id) = [completion copy];
            dispatch_async(dispatch_get_main_queue(), ^{
                @autoreleasepool {
                    copied(rw_bh_make_battery_fallback_response());
                }
            });
        }
        return;
    }
    if (g_orig_bui_query_backend != NULL) {
        ((void (*)(id, SEL, id, void (^)(id)))g_orig_bui_query_backend)(self, _cmd, query, completion);
    }
}

static void
rw_bui_backend_query_backend(id self, SEL _cmd, id query, void (^completion)(id))
{
    if (rw_bh_powerlog_absent()) {
        if (completion != nil) {
            void (^copied)(id) = [completion copy];
            dispatch_async(dispatch_get_main_queue(), ^{
                @autoreleasepool {
                    copied(rw_bh_make_battery_fallback_response());
                }
            });
        }
        return;
    }
    if (g_orig_backend_query_backend != NULL) {
        ((void (*)(id, SEL, id, void (^)(id)))g_orig_backend_query_backend)(self, _cmd, query, completion);
    }
}

static id
rw_csp_charging_icon_dict(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    rw_bh_metrics_t m;
    rw_bh_read_live_metrics(&m);
    /*
     * 24B119 verified in -[ChargingStateProvider getChargingState] (0x3c0dc) and
     * -[ChargingStateProvider refreshPowerSource] (0x3ba3c):
     *   - Actively charging (is_charging == true): "Charging"
     *   - External connected and full (fully_charged or soc >= 100, not actively charging): "Charging Completed"
     *   - Plugged-not-charging (external_connected && !is_charging && !fully_charged && soc < 100)
     *     or unplugged: "Disconnected" so Settings does not falsely claim "Charging" when not charging.
     */
    NSString *status = @"Disconnected";
    if (m.is_charging) {
        status = @"Charging";
    } else if (m.external_connected && (m.fully_charged || m.current_capacity_pct >= 100)) {
        status = @"Charging Completed";
    }
    int pct = (m.current_capacity_pct >= 0 && m.current_capacity_pct <= 100) ? m.current_capacity_pct : 0;
    return @{
        @"chargeStatus": status,
        @"uisoc": @(pct),
    };
}

static void
rw_csp_refresh_power_source(id self, SEL _cmd)
{
    if (g_orig_csp_refresh_ps != NULL) {
        ((void (*)(id, SEL))g_orig_csp_refresh_ps)(self, _cmd);
    }
    rw_bh_metrics_t m;
    rw_bh_read_live_metrics(&m);
    /*
     * Match -[ChargingStateProvider getChargingState] (0x3c0dc): when chargeStatus is "Disconnected"
     * (including plugged-not-charging at soc < 100), isExternallyConnected must be NO or getChargingState
     * still returns 1 ("Charging").
     */
    BOOL ext = (m.is_charging || (m.external_connected && (m.fully_charged || m.current_capacity_pct >= 100)))
                   ? YES : NO;
    if ([self respondsToSelector:sel_registerName("setIsExternallyConnected:")]) {
        ((void (*)(id, SEL, BOOL))objc_msgSend)(self, sel_registerName("setIsExternallyConnected:"), ext);
    }
    if (m.current_capacity_pct > 0 && [self respondsToSelector:sel_registerName("setUisocLevel:")]) {
        ((void (*)(id, SEL, int))objc_msgSend)(self, sel_registerName("setUisocLevel:"), (int)m.current_capacity_pct);
    }
}

static void
rw_csp_power_source_changed(id self, SEL _cmd)
{
    if (g_orig_csp_ps_changed != NULL) {
        ((void (*)(id, SEL))g_orig_csp_ps_changed)(self, _cmd);
    }
    if ([self respondsToSelector:sel_registerName("refreshChargingState")]) {
        ((void (*)(id, SEL))objc_msgSend)(self, sel_registerName("refreshChargingState"));
    }
    if ([self respondsToSelector:sel_registerName("computeStates")]) {
        ((void (*)(id, SEL))objc_msgSend)(self, sel_registerName("computeStates"));
    }
}

/* ---- 24B119 PowerUISmartChargeClient local-persistence hooks (zero XPC / zero 10 s semaphore stalls) ---- */

static void
rw_obc_save_int_locked(CFStringRef key, int64_t val)
{
    CFNumberRef num = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt64Type, &val);
    if (num != NULL) {
        CFPreferencesSetAppValue(key, num, RW_OBC_PREFS_DOMAIN);
        CFRelease(num);
        (void)CFPreferencesAppSynchronize(RW_OBC_PREFS_DOMAIN);
    }
}

static uint8_t
rw_bh_read_bootarg_charge_limit(void)
{
    char bootargs[1025];
    size_t sz = sizeof(bootargs) - 1u;
    if (sysctlbyname("kern.bootargs", bootargs, &sz, NULL, 0) != 0) {
        return 0u;
    }
    if (sz >= sizeof(bootargs)) {
        sz = sizeof(bootargs) - 1u;
    }
    bootargs[sz] = '\0';
    return rw_bh_parse_charge_limit(bootargs);
}

static void
rw_obc_load_locked(void)
{
    if (g_obc_loaded) {
        return;
    }
    g_obc_loaded = true;
    Boolean obc_ok = false;
    CFIndex v = CFPreferencesGetAppIntegerValue(CFSTR("obcState"), RW_OBC_PREFS_DOMAIN, &obc_ok);
    if (obc_ok && (v == 0 || v == 1 || v == 3)) {
        g_obc_state = (NSUInteger)v;
    } else {
        obc_ok = false;
    }
    Boolean ok = false;
    v = CFPreferencesGetAppIntegerValue(CFSTR("mclLimit"), RW_OBC_PREFS_DOMAIN, &ok);
    if (ok && v >= (CFIndex)RW_BH_CHARGE_LIMIT_MIN && v <= (CFIndex)RW_BH_CHARGE_LIMIT_MAX) {
        g_mcl_limit = (uint8_t)v;
    }
    ok = false;
    v = CFPreferencesGetAppIntegerValue(CFSTR("mclState"), RW_OBC_PREFS_DOMAIN, &ok);
    if (ok && (v == 0 || v == 1 || v == 3)) {
        g_mcl_state = (NSUInteger)v;
    } else {
        g_mcl_state = (g_mcl_limit < 100u) ? 1u : 0u;
    }
    ok = false;
    v = CFPreferencesGetAppIntegerValue(CFSTR("cecState"), RW_OBC_PREFS_DOMAIN, &ok);
    if (ok && (v == 0 || v == 1 || v == 3)) {
        g_cec_state = (NSUInteger)v;
    }

    /*
     * Seed MCL state from kern.bootargs `charge_limit=N` (e.g. synced read-only from
     * ColorOS chg_up_limit) unless the user explicitly changed Charge Limit in this RAM session.
     */
    Boolean user_ok = false;
    CFIndex user_override = CFPreferencesGetAppIntegerValue(RW_MCL_USER_OVERRIDE_KEY, RW_OBC_PREFS_DOMAIN, &user_ok);
    if (!(user_ok && user_override != 0)) {
        uint8_t boot_limit = rw_bh_read_bootarg_charge_limit();
        if (boot_limit >= RW_BH_CHARGE_LIMIT_MIN && boot_limit <= RW_BH_CHARGE_LIMIT_MAX) {
            g_mcl_limit = boot_limit;
            g_mcl_state = (boot_limit < 100u) ? 1u : 0u;
            if (g_mcl_state == 1u && !obc_ok) {
                g_obc_state = 0;
                rw_obc_save_int_locked(CFSTR("obcState"), 0);
            }
            rw_obc_save_int_locked(CFSTR("mclLimit"), (int64_t)g_mcl_limit);
            rw_obc_save_int_locked(CFSTR("mclState"), (int64_t)g_mcl_state);
            rw_bh_log("seeded MCL from kern.bootargs charge_limit=%u%% (mclState=%lu obcState=%lu)",
                      (unsigned)g_mcl_limit, (unsigned long)g_mcl_state, (unsigned long)g_obc_state);
        }
    }
}

static void
rw_obc_seed_from_bootargs(void)
{
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    pthread_mutex_unlock(&g_obc_lock);
}

static NSUInteger
rw_obc_get_state(void)
{
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    NSUInteger st = g_obc_state;
    pthread_mutex_unlock(&g_obc_lock);
    return st;
}

static void
rw_obc_set_state(NSUInteger st)
{
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    g_obc_state = st;
    rw_obc_save_int_locked(CFSTR("obcState"), (int64_t)st);
    pthread_mutex_unlock(&g_obc_lock);
}

static uint8_t
rw_mcl_get_limit(void)
{
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    uint8_t lim = g_mcl_limit;
    pthread_mutex_unlock(&g_obc_lock);
    return lim;
}

static NSUInteger
rw_mcl_get_state(void)
{
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    NSUInteger st = g_mcl_state;
    pthread_mutex_unlock(&g_obc_lock);
    return st;
}

static void
rw_mcl_set_limit(uint8_t lim)
{
    if (lim < RW_BH_CHARGE_LIMIT_MIN) lim = RW_BH_CHARGE_LIMIT_MIN;
    if (lim > RW_BH_CHARGE_LIMIT_MAX) lim = RW_BH_CHARGE_LIMIT_MAX;
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    g_mcl_limit = lim;
    g_mcl_state = (lim < 100u) ? 1u : 0u;
    if (g_mcl_state == 1u) {
        g_obc_state = 0;
        rw_obc_save_int_locked(CFSTR("obcState"), 0);
    }
    rw_obc_save_int_locked(CFSTR("mclLimit"), (int64_t)lim);
    rw_obc_save_int_locked(CFSTR("mclState"), (int64_t)g_mcl_state);
    rw_obc_save_int_locked(RW_MCL_USER_OVERRIDE_KEY, 1);
    pthread_mutex_unlock(&g_obc_lock);
}

static void
rw_mcl_set_state(NSUInteger st)
{
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    g_mcl_state = st;
    if (st == 0) {
        g_mcl_limit = 100;
        rw_obc_save_int_locked(CFSTR("mclLimit"), 100);
    }
    rw_obc_save_int_locked(CFSTR("mclState"), (int64_t)st);
    rw_obc_save_int_locked(RW_MCL_USER_OVERRIDE_KEY, 1);
    pthread_mutex_unlock(&g_obc_lock);
}

static NSUInteger
rw_cec_get_state(void)
{
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    NSUInteger st = g_cec_state;
    pthread_mutex_unlock(&g_obc_lock);
    return st;
}

static void
rw_cec_set_state(NSUInteger st)
{
    pthread_mutex_lock(&g_obc_lock);
    rw_obc_load_locked();
    g_cec_state = st;
    rw_obc_save_int_locked(CFSTR("cecState"), (int64_t)st);
    pthread_mutex_unlock(&g_obc_lock);
}

/* Skip NSXPCConnection creation to com.apple.powerui.smartChargeManager; preserve clientName ivar. */
static id __attribute__((ns_returns_retained))
rw_obc_init_with_client_name(__attribute__((ns_consumed)) id self, SEL _cmd, id clientName)
{
    (void)_cmd;
    if (self == nil) {
        return nil;
    }
    rw_bh_ensure_powerui_hooks(object_getClass(self));
    if (clientName != nil && [self respondsToSelector:sel_registerName("setClientName:")]) {
        ((void (*)(id, SEL, id))objc_msgSend)(self, sel_registerName("setClientName:"), clientName);
    }
    return self;
}

static id __attribute__((ns_returns_retained))
rw_obc_init_with_client_name_ep(__attribute__((ns_consumed)) id self, SEL _cmd, id clientName, id ep)
{
    (void)ep;
    return rw_obc_init_with_client_name(self, _cmd, clientName);
}

static void
rw_obc_supported_yes_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) {
        handler(YES, nil);
    }
}

static void
rw_obc_supported_no_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) {
        handler(NO, nil);
    }
}

static NSUInteger
rw_obc_is_enabled(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return rw_obc_get_state();
}

static void
rw_obc_is_enabled_handler(id self, SEL _cmd, void (^handler)(NSUInteger, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) {
        handler(rw_obc_get_state(), nil);
    }
}

static BOOL
rw_obc_set_state_err(id self, SEL _cmd, NSUInteger state, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    rw_obc_set_state(state);
    return YES;
}

static BOOL
rw_obc_enable(id self, SEL _cmd, NSError **err)
{
    return rw_obc_set_state_err(self, _cmd, 1, err);
}

static void
rw_obc_enable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_obc_set_state(1);
    if (handler != nil) handler(YES, nil);
}

static BOOL
rw_obc_disable(id self, SEL _cmd, NSError **err)
{
    return rw_obc_set_state_err(self, _cmd, 0, err);
}

static void
rw_obc_disable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_obc_set_state(0);
    if (handler != nil) handler(YES, nil);
}

static BOOL
rw_obc_temp_disable(id self, SEL _cmd, NSError **err)
{
    return rw_obc_set_state_err(self, _cmd, 3, err);
}

static void
rw_obc_temp_disable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_obc_set_state(3);
    if (handler != nil) handler(YES, nil);
}

static NSUInteger
rw_mcl_is_enabled(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return rw_mcl_get_state();
}

static void
rw_mcl_is_enabled_handler(id self, SEL _cmd, void (^handler)(NSUInteger, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) handler(rw_mcl_get_state(), nil);
}

static uint8_t
rw_mcl_get_limit_err(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return rw_mcl_get_limit();
}

static void
rw_mcl_get_limit_handler(id self, SEL _cmd, void (^handler)(uint8_t, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) handler(rw_mcl_get_limit(), nil);
}

static BOOL
rw_mcl_set_limit_err(id self, SEL _cmd, uint8_t lim, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    rw_mcl_set_limit(lim);
    return YES;
}

static void
rw_mcl_set_limit_handler(id self, SEL _cmd, uint8_t lim, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_mcl_set_limit(lim);
    if (handler != nil) handler(YES, nil);
}

static BOOL
rw_mcl_enable(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    rw_mcl_set_state(1);
    return YES;
}

static void
rw_mcl_enable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_mcl_set_state(1);
    if (handler != nil) handler(YES, nil);
}

static BOOL
rw_mcl_disable(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    rw_mcl_set_state(0);
    return YES;
}

static void
rw_mcl_disable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_mcl_set_state(0);
    if (handler != nil) handler(YES, nil);
}

static BOOL
rw_mcl_temp_disable(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    rw_mcl_set_state(3);
    return YES;
}

static void
rw_mcl_temp_disable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_mcl_set_state(3);
    if (handler != nil) handler(YES, nil);
}

static BOOL
rw_mcl_override_soc_err(id self, SEL _cmd, uint8_t target, NSError **err)
{
    (void)self;
    (void)_cmd;
    (void)target;
    if (err != NULL) *err = nil;
    return YES;
}

static void
rw_mcl_override_soc_handler(id self, SEL _cmd, uint8_t target, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    (void)target;
    if (handler != nil) handler(YES, nil);
}

static id
rw_mcl_available_limits(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return @[ @80, @85, @90, @95, @100 ];
}

static void
rw_mcl_available_limits_handler(id self, SEL _cmd, void (^handler)(NSArray *, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) handler(@[ @80, @85, @90, @95, @100 ], nil);
}

static NSUInteger
rw_mcl_current_limit(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return (NSUInteger)rw_mcl_get_limit();
}

static NSUInteger
rw_mcl_recommended_limit(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return 100;
}

static void
rw_mcl_recommended_limit_handler(id self, SEL _cmd, void (^handler)(NSUInteger, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) handler(100, nil);
}

static NSUInteger
rw_cec_is_enabled(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return rw_cec_get_state();
}

static void
rw_cec_is_enabled_handler(id self, SEL _cmd, void (^handler)(NSUInteger, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) handler(rw_cec_get_state(), nil);
}

static BOOL
rw_cec_set_state_err(id self, SEL _cmd, NSUInteger state, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    rw_cec_set_state(state);
    return YES;
}

static BOOL
rw_cec_enable(id self, SEL _cmd, NSError **err)
{
    return rw_cec_set_state_err(self, _cmd, 1, err);
}

static void
rw_cec_enable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_cec_set_state(1);
    if (handler != nil) handler(YES, nil);
}

static BOOL
rw_cec_disable(id self, SEL _cmd, NSError **err)
{
    return rw_cec_set_state_err(self, _cmd, 0, err);
}

static void
rw_cec_disable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_cec_set_state(0);
    if (handler != nil) handler(YES, nil);
}

static BOOL
rw_cec_temp_disable(id self, SEL _cmd, NSError **err)
{
    return rw_cec_set_state_err(self, _cmd, 3, err);
}

static void
rw_cec_temp_disable_handler(id self, SEL _cmd, void (^handler)(BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    rw_cec_set_state(3);
    if (handler != nil) handler(YES, nil);
}

static NSUInteger
rw_obc_zero_u64_err(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return 0;
}

static void
rw_obc_zero_u64_handler(id self, SEL _cmd, void (^handler)(NSUInteger, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) handler(0, nil);
}

static BOOL
rw_obc_no_err(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return NO;
}

static BOOL
rw_obc_yes_err(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return YES;
}

static BOOL
rw_obc_yes_state_err(id self, SEL _cmd, NSUInteger state, NSError **err)
{
    (void)self;
    (void)_cmd;
    (void)state;
    if (err != NULL) *err = nil;
    return YES;
}

static id
rw_obc_nil_err(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return nil;
}

static void
rw_obc_nil_handler(id self, SEL _cmd, void (^handler)(id, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) handler(nil, nil);
}

static id
rw_obc_empty_dict(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return @{};
}

static id
rw_obc_empty_dict_err(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return @{};
}

static id
rw_obc_zero_num_err(id self, SEL _cmd, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (err != NULL) *err = nil;
    return @0;
}

static BOOL
rw_obc_ui_state(id self, SEL _cmd, NSUInteger *stateOut, NSUInteger *limitOut, BOOL *overrideOut, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (stateOut != NULL) *stateOut = 0;
    if (limitOut != NULL) *limitOut = (NSUInteger)rw_mcl_get_limit();
    if (overrideOut != NULL) *overrideOut = NO;
    if (err != NULL) *err = nil;
    return YES;
}

static BOOL
rw_obc_engaged_limit(id self, SEL _cmd, BOOL *engagedOut, NSUInteger *limitOut, BOOL *overrideOut, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (engagedOut != NULL) *engagedOut = NO;
    if (limitOut != NULL) *limitOut = (NSUInteger)rw_mcl_get_limit();
    if (overrideOut != NULL) *overrideOut = NO;
    if (err != NULL) *err = nil;
    return YES;
}

static BOOL
rw_obc_engaged_mcl(id self, SEL _cmd, BOOL *engagedOut, BOOL *mclOut, BOOL *overrideOut, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (engagedOut != NULL) *engagedOut = NO;
    if (mclOut != NULL) *mclOut = (rw_mcl_get_state() == 1 && rw_mcl_get_limit() < 100) ? YES : NO;
    if (overrideOut != NULL) *overrideOut = NO;
    if (err != NULL) *err = nil;
    return YES;
}

static BOOL
rw_obc_engaged_desktop(id self, SEL _cmd, BOOL *engagedOut, BOOL *desktopOut, BOOL *overrideOut, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (engagedOut != NULL) *engagedOut = NO;
    if (desktopOut != NULL) *desktopOut = NO;
    if (overrideOut != NULL) *overrideOut = NO;
    if (err != NULL) *err = nil;
    return YES;
}

static BOOL
rw_obc_engaged_as_desktop(id self, SEL _cmd, BOOL *desktopOut, BOOL *overrideOut, NSError **err)
{
    (void)self;
    (void)_cmd;
    if (desktopOut != NULL) *desktopOut = NO;
    if (overrideOut != NULL) *overrideOut = NO;
    if (err != NULL) *err = nil;
    return YES;
}

static void
rw_obc_engaged_two_bool_handler(id self, SEL _cmd, void (^handler)(BOOL, BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) handler(NO, NO, nil);
}

/* 24B119 verified (-[PowerUISmartChargeManager isOBCEngagedOrChargeLimitedWithHandler:] 0x29f68928c):
 * handler(BOOL engaged, NSUInteger chargeLimit, BOOL chargingOverrideAllowed, NSError *error) */
static void
rw_obc_engaged_or_limited_handler(id self, SEL _cmd, void (^handler)(BOOL, NSUInteger, BOOL, NSError *))
{
    (void)self;
    (void)_cmd;
    if (handler != nil) {
        handler(NO, (NSUInteger)rw_mcl_get_limit(), NO, nil);
    }
}

/* ---- 24B119 PowerLog.framework anti-storm hooks (prevent PerfPowerServices posix_spawn retry storms) ---- */

static void
rw_pl_log_noop(id self, SEL _cmd, short cid, id key, id payload)
{
    (void)self;
    (void)_cmd;
    (void)cid;
    (void)key;
    (void)payload;
}

static void
rw_pl_log_later_noop(id self, SEL _cmd, short cid, id key, double interval)
{
    (void)self;
    (void)_cmd;
    (void)cid;
    (void)key;
    (void)interval;
}

static id
rw_pl_xpc_nil(id self, SEL _cmd, short cid, id key, id payload)
{
    (void)self;
    (void)_cmd;
    (void)cid;
    (void)key;
    (void)payload;
    return nil;
}

static void
rw_pl_xpc_send_noop(id self, SEL _cmd, id msg, short cid, id key, id payload)
{
    (void)self;
    (void)_cmd;
    (void)msg;
    (void)cid;
    (void)key;
    (void)payload;
}

static id
rw_pl_xpc_reply_nil(id self, SEL _cmd, id msg, short cid, id key, id payload)
{
    (void)self;
    (void)_cmd;
    (void)msg;
    (void)cid;
    (void)key;
    (void)payload;
    return nil;
}

static short
rw_pl_blocked_perm_zero(id self, SEL _cmd, short cid, id key, id type, unsigned long long timeout)
{
    (void)self;
    (void)_cmd;
    (void)cid;
    (void)key;
    (void)type;
    (void)timeout;
    return 0;
}

static void
rw_pl_perm_completion(id self, SEL _cmd, short cid, id key, id type, void (^completion)(short))
{
    (void)self;
    (void)_cmd;
    (void)cid;
    (void)key;
    (void)type;
    if (completion != nil) {
        completion(0);
    }
}

static void
rw_pl_void_noop(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
}

static void
rw_pl_hourly_drop_noop(id self, SEL _cmd, int drops, id proc)
{
    (void)self;
    (void)_cmd;
    (void)drops;
    (void)proc;
}

static id
rw_pps_create_xpc_nil(id self, SEL _cmd)
{
    (void)self;
    (void)_cmd;
    return nil;
}

static BOOL
rw_pps_perm_no(id self, SEL _cmd, id subsys, id cat)
{
    (void)self;
    (void)_cmd;
    (void)subsys;
    (void)cat;
    return NO;
}

static void
rw_pps_send_event_noop(id self, SEL _cmd, const void *ident, CFDictionaryRef payload)
{
    (void)self;
    (void)_cmd;
    (void)ident;
    (void)payload;
}

static BOOL
rw_pps_is_registered_no(id self, SEL _cmd, const char *subsys, const char *cat)
{
    (void)self;
    (void)_cmd;
    (void)subsys;
    (void)cat;
    return NO;
}

static bool
rw_bh_hook_inst_method(Class cls, const char *sel_name, IMP repl, IMP *orig_out)
{
    if (cls == Nil || sel_name == NULL || repl == NULL) {
        return false;
    }
    SEL s = sel_registerName(sel_name);
    Method m = class_getInstanceMethod(cls, s);
    if (m == NULL) {
        return false;
    }
    IMP cur = method_getImplementation(m);
    if (cur == repl) {
        return true;
    }
    if (orig_out != NULL && *orig_out == NULL) {
        *orig_out = cur;
    }
    (void)method_setImplementation(m, repl);
    return true;
}

static bool
rw_bh_hook_class_method(Class cls, const char *sel_name, IMP repl, IMP *orig_out)
{
    if (cls == Nil) {
        return false;
    }
    Class meta = object_getClass((id)cls);
    return rw_bh_hook_inst_method(meta, sel_name, repl, orig_out);
}

static void
rw_bh_install_powerui_hooks(Class obcCls, bool first_install)
{
    if (obcCls == Nil) {
        return;
    }
    pthread_mutex_lock(&g_bh_lock);
    int n = 0;
    /* 24B119 PowerUI.framework verified selectors & encodings */
    n += rw_bh_hook_inst_method(obcCls, "initWithClientName:", (IMP)rw_obc_init_with_client_name, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "initWithClientName:listenerEndpoint:", (IMP)rw_obc_init_with_client_name_ep, NULL) ? 1 : 0;
    /* OBC */
    n += rw_bh_hook_inst_method(obcCls, "isOBCSupported", (IMP)rw_bh_info_yes, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isOBCSupportedWithHandler:", (IMP)rw_obc_supported_yes_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isSmartChargingCurrentlyEnabled:", (IMP)rw_obc_is_enabled, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isSmartChargingCurrentlyEnabledWithHandler:", (IMP)rw_obc_is_enabled_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "setState:error:", (IMP)rw_obc_set_state_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableSmartCharging:", (IMP)rw_obc_enable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableSmartChargingWithHandler:", (IMP)rw_obc_enable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableSmartCharging:", (IMP)rw_obc_disable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableSmartChargingWithHandler:", (IMP)rw_obc_disable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyDisableSmartCharging:", (IMP)rw_obc_temp_disable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyDisableSmartChargingWithHandler:", (IMP)rw_obc_temp_disable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyEnableCharging:", (IMP)rw_obc_temp_disable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyEnableChargingWithHandler:", (IMP)rw_obc_temp_disable_handler, NULL) ? 1 : 0;
    /* Charge Limit (MCL) */
    n += rw_bh_hook_inst_method(obcCls, "isMCLSupported", (IMP)rw_bh_info_yes, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isMCLSupportedWithHandler:", (IMP)rw_obc_supported_yes_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isMCLCurrentlyEnabled:", (IMP)rw_mcl_is_enabled, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isMCLCurrentlyEnabledWithHandler:", (IMP)rw_mcl_is_enabled_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "getMCLLimitWithError:", (IMP)rw_mcl_get_limit_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "getMCLLimitWithHandler:", (IMP)rw_mcl_get_limit_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "setMCLLimit:error:", (IMP)rw_mcl_set_limit_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "setMCLLimit:withHandler:", (IMP)rw_mcl_set_limit_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableMCL:", (IMP)rw_mcl_enable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableMCLWithHandler:", (IMP)rw_mcl_enable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableMCL:", (IMP)rw_mcl_disable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableMCLWithHandler:", (IMP)rw_mcl_disable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyDisableMCL:", (IMP)rw_mcl_temp_disable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyDisableMCLWithHandler:", (IMP)rw_mcl_temp_disable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyOverrideMCLTargetSoC:error:", (IMP)rw_mcl_override_soc_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyOverrideMCLTargetSoC:withHandler:", (IMP)rw_mcl_override_soc_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "availableChargeLimitsWithError:", (IMP)rw_mcl_available_limits, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "availableChargeLimitsWithHandler:", (IMP)rw_mcl_available_limits_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "currentChargeLimit:", (IMP)rw_mcl_current_limit, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "currentRecommendedChargeLimitWithError:", (IMP)rw_mcl_recommended_limit, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "currentRecommendedChargeLimitWithHandler:", (IMP)rw_mcl_recommended_limit_handler, NULL) ? 1 : 0;
    /* Clean Energy Charging (CEC), DEoC, MCM */
    n += rw_bh_hook_inst_method(obcCls, "isCECSupported", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isCECSupportedWithHandler:", (IMP)rw_obc_supported_no_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isCECCurrentlyEnabled:", (IMP)rw_cec_is_enabled, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isCECCurrentlyEnabledWithHandler:", (IMP)rw_cec_is_enabled_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "setCECState:error:", (IMP)rw_cec_set_state_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableCEC:", (IMP)rw_cec_enable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableCECWithHandler:", (IMP)rw_cec_enable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableCEC:", (IMP)rw_cec_disable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableCECWithHandler:", (IMP)rw_cec_disable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyDisableCEC:", (IMP)rw_cec_temp_disable, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyDisableCECWithHandler:", (IMP)rw_cec_temp_disable_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isDEoCSupported", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isDEoCSupportedWithHandler:", (IMP)rw_obc_supported_no_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isDEoCCurrentlyEnabled:", (IMP)rw_obc_zero_u64_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isDEoCCurrentlyEnabledWithHandler:", (IMP)rw_obc_zero_u64_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "setDEoCState:error:", (IMP)rw_obc_yes_state_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableDEoC:", (IMP)rw_obc_yes_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableDEoCWithHandler:", (IMP)rw_obc_supported_yes_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableDEoC:", (IMP)rw_obc_yes_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableDEoCWithHandler:", (IMP)rw_obc_supported_yes_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "shouldMCMBeDisplayed:", (IMP)rw_obc_no_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "shouldMCMBeDisplayedWithHandler:", (IMP)rw_obc_supported_no_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isMCMCurrentlyEnabled:", (IMP)rw_obc_zero_u64_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isMCMCurrentlyEnabledWithHandler:", (IMP)rw_obc_zero_u64_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "setMCMState:error:", (IMP)rw_obc_yes_state_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableMCM:", (IMP)rw_obc_yes_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "enableMCMWithHandler:", (IMP)rw_obc_supported_yes_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableMCM:", (IMP)rw_obc_yes_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "disableMCMWithHandler:", (IMP)rw_obc_supported_yes_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyDisableMCM:", (IMP)rw_obc_yes_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "temporarilyDisableMCMWithHandler:", (IMP)rw_obc_supported_yes_handler, NULL) ? 1 : 0;
    /* UI state, engagement, deadlines, status */
    n += rw_bh_hook_inst_method(obcCls, "smartChargingUIState:chargeLimit:chargingOverrideAllowed:withError:", (IMP)rw_obc_ui_state, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isOBCEngaged:chargeLimit:chargingOverrideAllowed:withError:", (IMP)rw_obc_engaged_limit, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isOBCEngaged:isMaxChargeLimited:chargingOverrideAllowed:withError:", (IMP)rw_obc_engaged_mcl, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isOBCEngaged:asDesktopDevice:chargingOverrideAllowed:withError:", (IMP)rw_obc_engaged_desktop, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isOBCEngagedAsDesktopDevice:chargingOverrideAllowed:withError:", (IMP)rw_obc_engaged_as_desktop, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isOBCEngagedAsDesktopDeviceWithHandler:", (IMP)rw_obc_engaged_two_bool_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isOBCEngagedOrChargeLimitedWithHandler:", (IMP)rw_obc_engaged_or_limited_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "isOBCEngaged:", (IMP)rw_obc_no_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "legacy_client_isOBCEngagedWithHandler:", (IMP)rw_obc_supported_no_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "fullChargeDeadline:", (IMP)rw_obc_nil_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "fullChargeDeadlineWithHandler:", (IMP)rw_obc_nil_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "cecFullChargeDeadline:", (IMP)rw_obc_nil_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "cecFullChargeDeadlineWithHandler:", (IMP)rw_obc_nil_handler, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "status", (IMP)rw_obc_empty_dict, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "powerLogStatus", (IMP)rw_obc_empty_dict, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "getDEoCPredictions:", (IMP)rw_obc_empty_dict_err, NULL) ? 1 : 0;
    n += rw_bh_hook_inst_method(obcCls, "lastUsedLeewayWithError:", (IMP)rw_obc_zero_num_err, NULL) ? 1 : 0;
    pthread_mutex_unlock(&g_bh_lock);
    if (first_install) {
        rw_bh_log("hooked PowerUISmartChargeClient (%d methods, local OBC/MCL persistence, mclLimit=%u%%)",
                  n, (unsigned)rw_mcl_get_limit());
    }
}

/* Re-assert PowerUISmartChargeClient hooks if battery_fast.c (libhakios-tweaks.dylib) overwrote them
 * during NSBundle -load after our dyld add-image callback ran. */
static void
rw_bh_ensure_powerui_hooks(Class obcCls)
{
    if (obcCls == Nil) {
        return;
    }
    Method m = class_getInstanceMethod(obcCls, sel_registerName("isMCLSupported"));
    if (m != NULL && method_getImplementation(m) != (IMP)rw_bh_info_yes) {
        bool first = __sync_bool_compare_and_swap(&g_bh_hooked_obc, 0, 1);
        rw_bh_install_powerui_hooks(obcCls, first);
    }
}

static void
rw_bh_try_install_hooks(void)
{
    if (access(RW_BH_DISABLE_FLAG, F_OK) == 0) {
        return;
    }
    if (!__atomic_load_n(&g_bh_hooked_res, __ATOMIC_ACQUIRE)) {
        Class c = objc_getClass("BatteryUIResourceClass");
        if (c != Nil && __sync_bool_compare_and_swap(&g_bh_hooked_res, 0, 1)) {
            (void)rw_bh_hook_class_method(c, "getBatteryMaximumCapacityPercentWithError:",
                                          (IMP)rw_bh_res_max_capacity, NULL);
            (void)rw_bh_hook_class_method(c, "getBatteryHealthServiceState",
                                          (IMP)rw_bh_res_svc_state, NULL);
            (void)rw_bh_hook_class_method(c, "getBatteryHealthServiceFlags",
                                          (IMP)rw_bh_res_svc_flags, NULL);
            (void)rw_bh_hook_class_method(c, "genuineBatteryStatus",
                                          (IMP)rw_bh_res_genuine_status, NULL);
            (void)rw_bh_hook_class_method(c, "getManagementState",
                                          (IMP)rw_bh_res_mgmt_state, NULL);
            (void)rw_bh_hook_class_method(c, "isBatteryUnverifiedWithStatus:state:",
                                          (IMP)rw_bh_res_is_unverified, NULL);
            (void)rw_bh_hook_class_method(c, "batteryDataUnavailable",
                                          (IMP)rw_bh_res_data_unavailable, NULL);
        }
    }
    if (!__atomic_load_n(&g_bh_hooked_ios27, __ATOMIC_ACQUIRE)) {
        Class infoCls = objc_getClass("BatteryHealthUIInformation");
        Class packCls = objc_getClass("BatteryHealthUIPackInformation");
        if (infoCls != Nil && __sync_bool_compare_and_swap(&g_bh_hooked_ios27, 0, 1)) {
            int n = 0;
            n += rw_bh_hook_class_method(infoCls, "getMaximumCapacity", (IMP)rw_bh_info_max_capacity, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "getCycleCount", (IMP)rw_bh_info_cycle_count, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "getBatteryHealthServiceState", (IMP)rw_bh_info_svc_state, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "getBatteryHealthServiceFlags", (IMP)rw_bh_info_zero_u64, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "batteryDataUnavailable", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "isQMaxUnknown", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "systemBatteryHealth", (IMP)rw_bh_info_health_determination, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "genuineBatteryStatus", (IMP)rw_bh_info_genuine_one, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "isBatteryUnverified", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "isBatteryUnverifiedWithStatus:state:", (IMP)rw_bh_res_is_unverified, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "getManagementState", (IMP)rw_bh_info_mgmt_state_nsint, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "getManagementStateWithSync:", (IMP)rw_bh_info_mgmt_state_sync, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "shouldUseSwiftBatteryHealthController", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(infoCls, "isKnownServiceState:", (IMP)rw_bh_info_known_svc, NULL) ? 1 : 0;

            n += rw_bh_hook_inst_method(infoCls, "getMaximumCapacity", (IMP)rw_bh_info_max_capacity, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "getCycleCount", (IMP)rw_bh_info_cycle_count, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "getBatteryHealthServiceState", (IMP)rw_bh_info_svc_state, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "getBatteryHealthServiceFlags", (IMP)rw_bh_info_zero_u64, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "batteryDataUnavailable", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "isQMaxUnknown", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "systemBatteryHealth", (IMP)rw_bh_info_health_determination, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "overallGenuineStatus", (IMP)rw_bh_info_genuine_one, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "overallServiceState", (IMP)rw_bh_info_svc_state, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "overallServiceFlags", (IMP)rw_bh_info_zero_u64, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "informationReady", (IMP)rw_bh_info_yes, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(infoCls, "numberOfBatteryPacks", (IMP)rw_bh_info_one_nsint, NULL) ? 1 : 0;

            if (packCls != Nil) {
                n += rw_bh_hook_class_method(packCls, "genuineBatteryStatusForPackIndex:", (IMP)rw_bh_pack_genuine_for_idx, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(packCls, "capacity", (IMP)rw_bh_info_max_capacity, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(packCls, "cycleCount", (IMP)rw_bh_info_cycle_count, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(packCls, "serviceState", (IMP)rw_bh_info_svc_state, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(packCls, "serviceFlag", (IMP)rw_bh_info_zero_u64, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(packCls, "genuineStatus", (IMP)rw_bh_info_genuine_one, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(packCls, "isQMaxUnknown", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(packCls, "isRecalibrating", (IMP)rw_bh_info_no, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(packCls, "batteryHealthDetermination", (IMP)rw_bh_info_health_determination, NULL) ? 1 : 0;
            }
            rw_bh_summary_t s;
            rw_bh_load_summary(&s);
            rw_bh_log("hooked BatteryHealthUIInformation/Pack (%d methods): health=%u%% cycles=%u full=%umAh design=%umAh",
                      n, s.max_capacity_pct, s.cycle_count, s.effective_full_mah, s.effective_design_mah);
        }
    }
    if (!__atomic_load_n(&g_bh_hooked_bhui, __ATOMIC_ACQUIRE)) {
        Class c = objc_getClass("BatteryHealthUIController");
        if (c != Nil && __sync_bool_compare_and_swap(&g_bh_hooked_bhui, 0, 1)) {
            (void)rw_bh_hook_inst_method(c, "getBatteryInformation",
                                         (IMP)rw_bh_bhui_get_info, &g_orig_bhui_get_info);
        }
    }
    if (!__atomic_load_n(&g_bh_hooked_usage_ui, __ATOMIC_ACQUIRE)) {
        Class qmCls = objc_getClass("BatteryUsageQueryModule");
        Class bmCls = objc_getClass("PLBatteryUIBackendModel");
        if ((qmCls != Nil || bmCls != Nil) && __sync_bool_compare_and_swap(&g_bh_hooked_usage_ui, 0, 1)) {
            int n = 0;
            if (qmCls != Nil) {
                n += rw_bh_hook_inst_method(qmCls, "queryBackend:withCompletion:",
                                            (IMP)rw_bui_query_backend, &g_orig_bui_query_backend) ? 1 : 0;
            }
            if (bmCls != Nil) {
                n += rw_bh_hook_inst_method(bmCls, "runQuery",
                                            (IMP)rw_bui_run_query, &g_orig_bui_run_query) ? 1 : 0;
                n += rw_bh_hook_inst_method(bmCls, "queryBackend:withCompletion:",
                                            (IMP)rw_bui_backend_query_backend, &g_orig_backend_query_backend) ? 1 : 0;
            }
            rw_bh_log("hooked BatteryUsageUI query backend (%d methods)", n);
        }
    }
    if (!__atomic_load_n(&g_bh_hooked_charging_ui, __ATOMIC_ACQUIRE)) {
        Class cspCls = objc_getClass("ChargingStateProvider");
        if (cspCls != Nil && __sync_bool_compare_and_swap(&g_bh_hooked_charging_ui, 0, 1)) {
            int n = 0;
            n += rw_bh_hook_class_method(cspCls, "isChargingIconographySupported",
                                         (IMP)rw_bh_info_yes, NULL) ? 1 : 0;
            n += rw_bh_hook_class_method(cspCls, "chargingIconStateDictionary",
                                         (IMP)rw_csp_charging_icon_dict, NULL) ? 1 : 0;
            n += rw_bh_hook_inst_method(cspCls, "refreshPowerSource",
                                        (IMP)rw_csp_refresh_power_source, &g_orig_csp_refresh_ps) ? 1 : 0;
            n += rw_bh_hook_inst_method(cspCls, "powerSourceChanged",
                                        (IMP)rw_csp_power_source_changed, &g_orig_csp_ps_changed) ? 1 : 0;
            rw_bh_log("hooked ChargingStateProvider (%d methods)", n);
        }
    }
    {
        Class obcCls = objc_getClass("PowerUISmartChargeClient");
        if (obcCls != Nil) {
            if (__sync_bool_compare_and_swap(&g_bh_hooked_obc, 0, 1)) {
                rw_bh_install_powerui_hooks(obcCls, true);
            } else {
                rw_bh_ensure_powerui_hooks(obcCls);
            }
        }
    }
    if (!__atomic_load_n(&g_bh_hooked_powerlog, __ATOMIC_ACQUIRE) && rw_bh_powerlog_absent()) {
        Class plCls = objc_getClass("PLClientLogger");
        Class ppsRegCls = objc_getClass("PPSClientRegistrationHelper");
        Class ppsDonCls = objc_getClass("PPSClientDonation");
        if ((plCls != Nil || ppsRegCls != Nil || ppsDonCls != Nil) &&
            __sync_bool_compare_and_swap(&g_bh_hooked_powerlog, 0, 1)) {
            int n = 0;
            if (plCls != Nil) {
                n += rw_bh_hook_class_method(plCls, "isMessageOnDeviceDisabled", (IMP)rw_bh_info_yes, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "logForClientID:withKey:withPayload:", (IMP)rw_pl_log_noop, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "logWithCurrentDateForClientID:withKey:withPayload:", (IMP)rw_pl_log_noop, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "logLaterForClientID:withKey:withFilterInterval:", (IMP)rw_pl_log_later_noop, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "xpcConnectionWithClientID:withKey:withPayload:", (IMP)rw_pl_xpc_nil, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "xpcSendMessage:withClientID:withKey:withPayload:", (IMP)rw_pl_xpc_send_noop, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "xpcSendMessageWithReply:withClientID:withKey:withPayload:", (IMP)rw_pl_xpc_reply_nil, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "xpcSendMessageWithRateLimitingforClient:withKey:withPayload:", (IMP)rw_pl_log_noop, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "queryForClientID:withKey:withPayload:", (IMP)rw_pl_xpc_nil, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "blockedPermissionForClientID:withKey:withType:withTimeout:", (IMP)rw_pl_blocked_perm_zero, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "permissionForClientID:withKey:withType:completion:", (IMP)rw_pl_perm_completion, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "sendBatchToPPS", (IMP)rw_pl_void_noop, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "batchTasksCacheFlush", (IMP)rw_pl_void_noop, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(plCls, "sendHourlyDropSummaryWithTotalDrops:processName:", (IMP)rw_pl_hourly_drop_noop, NULL) ? 1 : 0;
            }
            if (ppsRegCls != Nil) {
                n += rw_bh_hook_inst_method(ppsRegCls, "createXPCConnection", (IMP)rw_pps_create_xpc_nil, NULL) ? 1 : 0;
                n += rw_bh_hook_inst_method(ppsRegCls, "permissionsForSubsystem:category:", (IMP)rw_pps_perm_no, NULL) ? 1 : 0;
            }
            if (ppsDonCls != Nil) {
                n += rw_bh_hook_class_method(ppsDonCls, "sendEventWithIdentifier:payload:", (IMP)rw_pps_send_event_noop, NULL) ? 1 : 0;
                n += rw_bh_hook_class_method(ppsDonCls, "isRegisteredSubsystem:category:", (IMP)rw_pps_is_registered_no, NULL) ? 1 : 0;
            }
            rw_bh_log("hooked PowerLog/PPS anti-storm (%d methods, powerlogHelperd absent)", n);
        }
    }
}

static void
rw_bh_on_image_added(const struct mach_header *hdr, intptr_t slide)
{
    (void)hdr;
    (void)slide;
    if (__atomic_load_n(&g_bh_in_register, __ATOMIC_ACQUIRE) != 0) {
        return;
    }
    if (__atomic_load_n(&g_bh_hooked_res, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&g_bh_hooked_bhui, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&g_bh_hooked_ios27, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&g_bh_hooked_usage_ui, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&g_bh_hooked_charging_ui, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&g_bh_hooked_obc, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&g_bh_hooked_powerlog, __ATOMIC_ACQUIRE)) {
        return;
    }
    rw_bh_try_install_hooks();
    if ((!__atomic_load_n(&g_bh_hooked_res, __ATOMIC_ACQUIRE) ||
         !__atomic_load_n(&g_bh_hooked_bhui, __ATOMIC_ACQUIRE) ||
         !__atomic_load_n(&g_bh_hooked_ios27, __ATOMIC_ACQUIRE) ||
         !__atomic_load_n(&g_bh_hooked_usage_ui, __ATOMIC_ACQUIRE) ||
         !__atomic_load_n(&g_bh_hooked_charging_ui, __ATOMIC_ACQUIRE) ||
         !__atomic_load_n(&g_bh_hooked_obc, __ATOMIC_ACQUIRE) ||
         !__atomic_load_n(&g_bh_hooked_powerlog, __ATOMIC_ACQUIRE)) &&
        __atomic_exchange_n(&g_bh_async_pending, 1, __ATOMIC_ACQ_REL) == 0) {
        dispatch_async(dispatch_get_main_queue(), ^{
            __atomic_store_n(&g_bh_async_pending, 0, __ATOMIC_RELEASE);
            rw_bh_try_install_hooks();
        });
    }
}

__attribute__((constructor))
static void
rw_battery_health_init(void)
{
    const char *prog = getprogname();
    if (prog == NULL || strcmp(prog, "Preferences") != 0) {
        return;
    }
    if (access(RW_BH_DISABLE_FLAG, F_OK) == 0) {
        return;
    }
    rw_obc_seed_from_bootargs();
    rw_bh_try_install_hooks();
    [[NSNotificationCenter defaultCenter] addObserverForName:NSBundleDidLoadNotification
                                                      object:nil
                                                       queue:nil
                                                  usingBlock:^(NSNotification *note) {
        (void)note;
        rw_bh_try_install_hooks();
    }];
    __atomic_store_n(&g_bh_in_register, 1, __ATOMIC_RELEASE);
    _dyld_register_func_for_add_image(rw_bh_on_image_added);
    __atomic_store_n(&g_bh_in_register, 0, __ATOMIC_RELEASE);
    rw_bh_try_install_hooks();
}
