/* SPDX-License-Identifier: MPL-2.0 */
#ifndef RW_BATTERY_HEALTH_CORE_H
#define RW_BATTERY_HEALTH_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * OnePlus 15 (CPH2747 / infiniti / SM8850) nominal dual-cell pack capacity
 * (verified from ColorOS /sys/class/power_supply/battery: charge_full_design = 7300000 uAh).
 * Used only as fallback when neither IOKit DesignCapacity nor kern.hakios.battery_design_uah is populated.
 */
#define RW_BH_DEFAULT_DESIGN_MAH  7300u
#define RW_BH_MIN_PCT             50u
#define RW_BH_MAX_PCT             100u
#define RW_BH_CHARGE_LIMIT_MIN    80u
#define RW_BH_CHARGE_LIMIT_MAX    100u

typedef struct {
    int32_t  current_capacity_pct;  /* 0..100 */
    int32_t  raw_current_mah;       /* AppleRawCurrentCapacity */
    int32_t  full_mah;              /* NominalChargeCapacity, AppleRawMaxCapacity, or battery_full_uah / 1000 */
    int32_t  design_mah;            /* DesignCapacity or battery_design_uah / 1000 (fallback 7300 mAh on OP15) */
    uint32_t cycle_count;           /* CycleCount or kern.hakios.battery_cycles */
    int32_t  temp_hundredths_c;     /* IOPMPowerSource Temperature (0.01 C) */
    int32_t  batt_mv;               /* Voltage (mV) */
    int32_t  instant_ma;            /* InstantAmperage / Amperage (mA) */
    bool     external_connected;
    bool     is_charging;
    bool     fully_charged;
    /* Read-only USB-PD / Adapter telemetry (pmic_writes MUST stay 0) */
    int32_t  pd_online;
    int32_t  pd_real_type;          /* 6=PD, 7=PD_DRP, 8=PD_PPS, 0x80..0x82=HVDCP */
    int32_t  pd_pps_active;
    int32_t  pd_epr_active;
    int32_t  pd_live_mv;
    int32_t  pd_live_ma;
    int64_t  pd_live_mw;
    int32_t  adapter_watts;
    int32_t  adapter_mv;
    int32_t  adapter_ma;
    uint32_t pmic_writes;
    char     adapter_desc[48];
} rw_bh_metrics_t;

typedef struct {
    uint32_t max_capacity_pct;
    uint32_t effective_design_mah;
    uint32_t effective_full_mah;
    uint32_t cycle_count;
    int32_t  temp_deci_c;           /* 0.1 C rounded */
    int32_t  live_deci_w;           /* 0.1 W */
    bool     is_service_recommended;
    bool     pmic_readonly_ok;
    char     protocol_label[32];
    char     summary_zh[96];        /* e.g. "正常 (100%)" */
    char     charge_status_zh[128]; /* e.g. "PD PPS 快充 · 27.5 W · 34.2°C" */
    char     cap_detail_zh[96];     /* e.g. "7300 / 7300 mAh" */
} rw_bh_summary_t;

static inline bool
rw_bh_parse_kv_i64(const char *src, const char *key, int64_t *out)
{
    if (src == NULL || key == NULL || out == NULL) {
        return false;
    }
    size_t klen = strlen(key);
    const char *p = src;
    while (*p != '\0') {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ',') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        const char *tok = p;
        while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n' && *p != ',') {
            p++;
        }
        size_t tlen = (size_t)(p - tok);
        if (tlen > klen + 1u && strncmp(tok, key, klen) == 0 && tok[klen] == '=') {
            const char *val = tok + klen + 1u;
            char *endp = NULL;
            long long v = strtoll(val, &endp, 10);
            if (endp != val) {
                *out = (int64_t)v;
                return true;
            }
            return false;
        }
    }
    return false;
}

static inline bool
rw_bh_parse_pd_stats(const char *stats_str, rw_bh_metrics_t *m)
{
    int64_t v = 0;
    if (stats_str == NULL || m == NULL) {
        return false;
    }
    bool found_any = false;
    if (rw_bh_parse_kv_i64(stats_str, "online", &v)) {
        m->pd_online = (int32_t)v;
        found_any = true;
    }
    if (rw_bh_parse_kv_i64(stats_str, "real_type", &v) ||
        rw_bh_parse_kv_i64(stats_str, "type", &v)) {
        m->pd_real_type = (int32_t)v;
        found_any = true;
    }
    if (rw_bh_parse_kv_i64(stats_str, "pps", &v) ||
        rw_bh_parse_kv_i64(stats_str, "pps_active", &v)) {
        m->pd_pps_active = (int32_t)(v != 0 ? 1 : 0);
        found_any = true;
    }
    if (rw_bh_parse_kv_i64(stats_str, "epr", &v) ||
        rw_bh_parse_kv_i64(stats_str, "epr_active", &v)) {
        m->pd_epr_active = (int32_t)(v != 0 ? 1 : 0);
        found_any = true;
    }
    if (rw_bh_parse_kv_i64(stats_str, "live_mv", &v) ||
        rw_bh_parse_kv_i64(stats_str, "vbus_mv", &v)) {
        m->pd_live_mv = (v >= 0 && v <= 60000) ? (int32_t)v : 0;
        found_any = true;
    }
    if (rw_bh_parse_kv_i64(stats_str, "live_ma", &v) ||
        rw_bh_parse_kv_i64(stats_str, "curr_ma", &v)) {
        m->pd_live_ma = (v >= 0 && v <= 30000) ? (int32_t)v : 0;
        found_any = true;
    }
    if (rw_bh_parse_kv_i64(stats_str, "live_mw", &v) ||
        rw_bh_parse_kv_i64(stats_str, "mw", &v)) {
        m->pd_live_mw = (v >= 0 && v <= 300000) ? v : 0;
        found_any = true;
    }
    if (rw_bh_parse_kv_i64(stats_str, "max_w", &v) && v >= 0 && v <= 300 && m->adapter_watts <= 0) {
        m->adapter_watts = (int32_t)v;
        found_any = true;
    }
    if (rw_bh_parse_kv_i64(stats_str, "pmic_wr", &v) ||
        rw_bh_parse_kv_i64(stats_str, "pmic_writes", &v)) {
        m->pmic_writes = (v > 0 && v <= UINT32_MAX) ? (uint32_t)v : 0u;
        found_any = true;
    }
    if (m->pd_live_mw <= 0 && m->pd_live_mv > 0 && m->pd_live_ma > 0) {
        m->pd_live_mw = ((int64_t)m->pd_live_mv * (int64_t)m->pd_live_ma) / 1000LL;
    }
    return found_any;
}

static inline uint32_t
rw_bh_compute_health_pct(int32_t full_mah, int32_t design_mah, uint32_t *out_full, uint32_t *out_design)
{
    uint32_t d = (design_mah >= 500 && design_mah <= 20000) ? (uint32_t)design_mah : RW_BH_DEFAULT_DESIGN_MAH;
    uint32_t f = (full_mah >= 250 && full_mah <= 25000) ? (uint32_t)full_mah : d;
    uint32_t pct = (uint32_t)((((uint64_t)f * 100ULL) + ((uint64_t)d / 2ULL)) / (uint64_t)d);
    if (pct > RW_BH_MAX_PCT) {
        pct = RW_BH_MAX_PCT;
    } else if (pct < RW_BH_MIN_PCT) {
        pct = RW_BH_MIN_PCT;
    }
    if (out_full != NULL) {
        *out_full = f;
    }
    if (out_design != NULL) {
        *out_design = d;
    }
    return pct;
}

static inline const char *
rw_bh_classify_protocol(const rw_bh_metrics_t *m)
{
    if (m == NULL || (!m->external_connected && m->pd_online <= 0)) {
        return "未充电";
    }
    if (m->pd_epr_active != 0) {
        return "PD 3.1 EPR 快充";
    }
    if (m->pd_pps_active != 0 || m->pd_real_type == 8) {
        return "PD PPS 快充";
    }
    if (m->pd_real_type == 6 || m->pd_real_type == 7) {
        return "USB-PD 快充";
    }
    if (m->pd_real_type >= 0x80 && m->pd_real_type <= 0x82) {
        return "QC/HVDCP 快充";
    }
    if (m->adapter_desc[0] != '\0') {
        if (strstr(m->adapter_desc, "PPS") != NULL) {
            return "PD PPS 快充";
        }
        if (strstr(m->adapter_desc, "PD") != NULL) {
            return "USB-PD 快充";
        }
        if (strstr(m->adapter_desc, "QC") != NULL || strstr(m->adapter_desc, "HVDCP") != NULL) {
            return "QC/HVDCP 快充";
        }
    }
    if (m->adapter_watts >= 15 || m->pd_live_mw >= 12000) {
        return "快充";
    }
    return "USB 充电";
}

static inline int32_t
rw_bh_temp_deci_c(int32_t hundredths_c)
{
    if (hundredths_c < -4000 || hundredths_c > 12000) {
        return 0;
    }
    if (hundredths_c >= 0) {
        return (hundredths_c + 5) / 10;
    }
    return (hundredths_c - 5) / 10;
}

static inline int32_t
rw_bh_compute_live_deci_w(const rw_bh_metrics_t *m)
{
    if (m == NULL) {
        return 0;
    }
    if (!m->external_connected && m->pd_online <= 0) {
        return 0;
    }
    if (m->pd_live_mw > 0) {
        return (int32_t)((m->pd_live_mw + 50LL) / 100LL);
    }
    if (m->adapter_mv > 0 && m->adapter_ma > 0) {
        int64_t mw = ((int64_t)m->adapter_mv * (int64_t)m->adapter_ma) / 1000LL;
        return (int32_t)((mw + 50LL) / 100LL);
    }
    if (m->batt_mv > 0 && m->instant_ma > 0) {
        int64_t mw = ((int64_t)m->batt_mv * (int64_t)m->instant_ma) / 1000LL;
        return (int32_t)((mw + 50LL) / 100LL);
    }
    if (m->adapter_watts > 0) {
        return m->adapter_watts * 10;
    }
    return 0;
}

static inline void
rw_bh_build_summary(const rw_bh_metrics_t *m, rw_bh_summary_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (m == NULL) {
        out->max_capacity_pct = 100u;
        out->effective_design_mah = RW_BH_DEFAULT_DESIGN_MAH;
        out->effective_full_mah = RW_BH_DEFAULT_DESIGN_MAH;
        out->pmic_readonly_ok = true;
        snprintf(out->summary_zh, sizeof(out->summary_zh), "正常 (100%%)");
        snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "未充电");
        snprintf(out->cap_detail_zh, sizeof(out->cap_detail_zh), "%u / %u mAh",
            RW_BH_DEFAULT_DESIGN_MAH, RW_BH_DEFAULT_DESIGN_MAH);
        return;
    }
    out->max_capacity_pct = rw_bh_compute_health_pct(
        m->full_mah, m->design_mah, &out->effective_full_mah, &out->effective_design_mah);
    out->cycle_count = (m->cycle_count <= 20000u) ? m->cycle_count : 0u;
    out->is_service_recommended = (out->max_capacity_pct < 80u);
    out->pmic_readonly_ok = (m->pmic_writes == 0u);
    out->temp_deci_c = rw_bh_temp_deci_c(m->temp_hundredths_c);
    out->live_deci_w = rw_bh_compute_live_deci_w(m);

    const char *proto = rw_bh_classify_protocol(m);
    snprintf(out->protocol_label, sizeof(out->protocol_label), "%s", proto);
    snprintf(out->summary_zh, sizeof(out->summary_zh), "%s (%u%%)",
        out->is_service_recommended ? "建议维修" : "正常", out->max_capacity_pct);
    snprintf(out->cap_detail_zh, sizeof(out->cap_detail_zh), "%u / %u mAh",
        out->effective_full_mah, out->effective_design_mah);

    int32_t t_abs = out->temp_deci_c < 0 ? -out->temp_deci_c : out->temp_deci_c;
    const char *t_sign = out->temp_deci_c < 0 ? "-" : "";
    bool has_temp = (m->temp_hundredths_c >= -4000 && m->temp_hundredths_c <= 12000 && m->temp_hundredths_c != 0);

    if (m->fully_charged && (m->external_connected || m->pd_online > 0)) {
        if (has_temp) {
            snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "已充满 · %s%d.%d°C",
                t_sign, t_abs / 10, t_abs % 10);
        } else {
            snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "已充满");
        }
    } else if (m->external_connected || m->pd_online > 0) {
        if (out->live_deci_w > 0 && has_temp) {
            snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "%s · %d.%d W · %s%d.%d°C",
                proto, out->live_deci_w / 10, out->live_deci_w % 10,
                t_sign, t_abs / 10, t_abs % 10);
        } else if (out->live_deci_w > 0) {
            snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "%s · %d.%d W",
                proto, out->live_deci_w / 10, out->live_deci_w % 10);
        } else if (has_temp) {
            snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "%s · %s%d.%d°C",
                proto, t_sign, t_abs / 10, t_abs % 10);
        } else {
            snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "%s", proto);
        }
    } else {
        if (has_temp) {
            snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "未充电 · %s%d.%d°C",
                t_sign, t_abs / 10, t_abs % 10);
        } else {
            snprintf(out->charge_status_zh, sizeof(out->charge_status_zh), "未充电");
        }
    }
}

static inline bool
rw_bh_should_strip_unknown_specifier_id(const char *id_str)
{
    if (id_str == NULL || id_str[0] == '\0') {
        return false;
    }
    return strstr(id_str, "UNKNOWN") != NULL ||
           strstr(id_str, "SERVICE_OPTION") != NULL ||
           strstr(id_str, "BATTERY_SERVICE_RECOMMENDED") != NULL ||
           strcmp(id_str, "PPC_BATTERY_HEALTH_UNKNOWN") == 0;
}

/*
 * Parse userland boot-arg `charge_limit=N` from kern.bootargs.
 * Returns a validated charge limit in [RW_BH_CHARGE_LIMIT_MIN..RW_BH_CHARGE_LIMIT_MAX] (80..100),
 * or 0 when absent, explicitly disabled (0), malformed, out of range, or overflowing.
 * If `charge_limit=` appears multiple times, the last token takes precedence.
 */
static inline uint8_t
rw_bh_parse_charge_limit(const char *bootargs)
{
    static const char prefix[] = "charge_limit=";
    const size_t plen = sizeof(prefix) - 1u;
    uint8_t result = 0u;

    if (bootargs == NULL) {
        return 0u;
    }
    const char *p = bootargs;
    while (*p != '\0') {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        const char *tok = p;
        while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
            p++;
        }
        size_t tlen = (size_t)(p - tok);
        if (tlen >= plen && strncmp(tok, prefix, plen) == 0) {
            const char *v = tok + plen;
            size_t vlen = tlen - plen;
            if (vlen == 0u) {
                result = 0u;
                continue;
            }
            uint32_t acc = 0u;
            bool ok = true;
            for (size_t i = 0u; i < vlen; i++) {
                unsigned char ch = (unsigned char)v[i];
                if (ch < '0' || ch > '9') {
                    ok = false;
                    break;
                }
                acc = acc * 10u + (uint32_t)(ch - '0');
                if (acc > RW_BH_CHARGE_LIMIT_MAX) {
                    ok = false;
                    break;
                }
            }
            if (ok && acc >= RW_BH_CHARGE_LIMIT_MIN && acc <= RW_BH_CHARGE_LIMIT_MAX) {
                result = (uint8_t)acc;
            } else {
                result = 0u;
            }
        }
    }
    return result;
}

#endif /* RW_BATTERY_HEALTH_CORE_H */
