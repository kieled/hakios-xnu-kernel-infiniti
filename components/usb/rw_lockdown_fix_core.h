#ifndef RW_LOCKDOWN_FIX_CORE_H
#define RW_LOCKDOWN_FIX_CORE_H

#if defined(__linux__) && !defined(_POSIX_C_SOURCE) && !defined(_GNU_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#define RW_LD_DISABLE_PATH "/private/var/hakios/disable_lockdown_fix"
#define RW_LD_MG_PASSTHROUGH_PATH "/private/var/hakios/lockdown_mg_passthrough"
#define RW_LD_DEVMODE_OFF_PATH "/private/var/hakios/.developer_mode_off"
#define RW_LD_KEEP_8015_UDID_PATH "/private/var/hakios/.usb_keep_8015_udid"
#define RW_LD_MAX_SWITCH_BYTES ((off_t)256)

#define RW_LD_CHIP_ID_VALUE ((int32_t)0x8030)
#define RW_LD_BOARD_ID_VALUE ((int32_t)0x04)
#define RW_LD_SEC_DOMAIN_VALUE ((int32_t)1)
#define RW_LD_UDID_PREFIX_DASH "00008030-"
#define RW_LD_UDID_PREFIX_PLAIN "00008030"

enum rw_ld_proc_role {
    RW_LD_ROLE_NONE = 0,
    RW_LD_ROLE_LOCKDOWND = 1,
    RW_LD_ROLE_REMOTEPAIRING = 2,
    RW_LD_ROLE_AMFID = 3,
    RW_LD_ROLE_STORAGE_PROXY = 4,
    RW_LD_ROLE_REMOTED = 5,
};

enum rw_ld_mg_action {
    RW_LD_MG_PASSTHROUGH = 0,
    RW_LD_MG_RETURN_NULL = 1,
    RW_LD_MG_CHIP_ID = 2,
    RW_LD_MG_BOARD_ID = 3,
    RW_LD_MG_SEC_DOMAIN = 4,
    RW_LD_MG_REWRITE_UDID = 5,
};

struct rw_ld_once_latch {
    uint32_t fired;
};

static inline enum rw_ld_proc_role rw_ld_classify_process(const char *progname) {
    if (progname == NULL || progname[0] == '\0') {
        return RW_LD_ROLE_NONE;
    }
    if (strcmp(progname, "lockdownd") == 0) {
        return RW_LD_ROLE_LOCKDOWND;
    }
    if (strcmp(progname, "remotepairingdeviced") == 0) {
        return RW_LD_ROLE_REMOTEPAIRING;
    }
    if (strcmp(progname, "amfid") == 0) {
        return RW_LD_ROLE_AMFID;
    }
    if (strcmp(progname, "mobile_storage_proxy") == 0) {
        return RW_LD_ROLE_STORAGE_PROXY;
    }
    if (strcmp(progname, "remoted") == 0) {
        return RW_LD_ROLE_REMOTED;
    }
    return RW_LD_ROLE_NONE;
}

static inline bool rw_ld_is_target_process(const char *progname) {
    return progname != NULL && strcmp(progname, "lockdownd") == 0;
}

static inline bool rw_ld_is_hex_digit(char c) {
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

/*
 * Decode dynamic 64-bit little-endian ECID from IODeviceTree:/chosen/unique-chip-id.
 * Returns true only for an 8-byte non-zero ECID.
 */
static inline bool rw_ld_decode_dt_ecid(const uint8_t *bytes, size_t len, uint64_t *out_ecid) {
    if (bytes == NULL || out_ecid == NULL || len != sizeof(uint64_t)) {
        return false;
    }
    uint64_t v = 0;
    for (size_t i = 0; i < sizeof(uint64_t); i++) {
        v |= ((uint64_t)bytes[i]) << (8u * i);
    }
    if (v == 0u) {
        return false;
    }
    *out_ecid = v;
    return true;
}

/*
 * Format OP15 iPhone12,1 (N104AP, ChipID 0x8030) USB iSerialNumber matching
 * canonical hyphenless UDID: "00008030" + 16 uppercase hex digits of unit.ecid.
 */
static inline bool rw_ld_format_usb_serial(uint64_t ecid, char *out_buf, size_t out_sz) {
    static const char hex[] = "0123456789ABCDEF";
    if (ecid == 0u || out_buf == NULL || out_sz < 25u) {
        return false;
    }
    memcpy(out_buf, RW_LD_UDID_PREFIX_PLAIN, 8u);
    for (int i = 0; i < 16; i++) {
        out_buf[8 + i] = hex[(ecid >> (60 - 4 * i)) & 0xFu];
    }
    out_buf[24] = '\0';
    return true;
}

/*
 * Canonicalize DT ChipID prefix in UDID / USB iSerialNumber from legacy
 * DT chip-id 0x8015 -> OnePlus 15 iPhone12,1 (N104AP) ChipID 0x8030 so
 * CoreDeviceService / iTunes / Finder cross-matches (ChipID, BoardId, ECID,
 * UDID, USB Serial) consistently for the unit's dynamic ECID.
 */
static inline bool rw_ld_rewrite_canonical_udid(const char *in_udid,
                                                bool keep_8015,
                                                char *out_buf,
                                                size_t out_sz) {
    if (keep_8015 || in_udid == NULL || out_buf == NULL || out_sz == 0) {
        return false;
    }
    size_t len = strlen(in_udid);
    if (len + 1u > out_sz) {
        return false;
    }
    if (len >= 10u && strncmp(in_udid, "00008015-", 9u) == 0) {
        for (size_t i = 9u; i < len; i++) {
            if (!rw_ld_is_hex_digit(in_udid[i])) {
                return false;
            }
        }
        memcpy(out_buf, RW_LD_UDID_PREFIX_DASH, 9u);
        memcpy(out_buf + 9u, in_udid + 9u, len - 8u);
        return true;
    }
    if (len >= 16u && len <= 44u && strncmp(in_udid, "00008015", 8u) == 0) {
        for (size_t i = 8u; i < len; i++) {
            if (!rw_ld_is_hex_digit(in_udid[i])) {
                return false;
            }
        }
        memcpy(out_buf, RW_LD_UDID_PREFIX_PLAIN, 8u);
        memcpy(out_buf + 8u, in_udid + 8u, len - 7u);
        return true;
    }
    return false;
}

/*
 * Intercept security.mac.amfi.developer_mode_{status,resolved} sysctlbyname().
 * lockdownd/remotepairingdeviced pass *oldlenp=8 (int64_t); 32-bit callers may pass 4.
 * Returns true if the name was handled (with *out_errno set to 0 or POSIX errno).
 */
static inline bool rw_ld_handle_devmode_sysctl(const char *name,
                                               void *oldp,
                                               size_t *oldlenp,
                                               const void *newp,
                                               size_t newlen,
                                               bool devmode_enabled,
                                               int *out_errno) {
    if (name == NULL) {
        return false;
    }
    int64_t val = 0;
    if (strcmp(name, "security.mac.amfi.developer_mode_status") == 0) {
        val = devmode_enabled ? 1 : 0;
    } else if (strcmp(name, "security.mac.amfi.developer_mode_resolved") == 0) {
        val = 1;
    } else {
        return false;
    }
    if (newp != NULL || newlen != 0u) {
        if (out_errno != NULL) {
            *out_errno = EPERM;
        }
        return true;
    }
    if (oldlenp == NULL) {
        if (out_errno != NULL) {
            *out_errno = EINVAL;
        }
        return true;
    }
    if (oldp == NULL) {
        *oldlenp = sizeof(int64_t);
        if (out_errno != NULL) {
            *out_errno = 0;
        }
        return true;
    }
    if (*oldlenp >= sizeof(int64_t)) {
        memcpy(oldp, &val, sizeof(val));
        *oldlenp = sizeof(int64_t);
        if (out_errno != NULL) {
            *out_errno = 0;
        }
        return true;
    }
    if (*oldlenp >= sizeof(int32_t)) {
        int32_t v32 = (int32_t)val;
        memcpy(oldp, &v32, sizeof(v32));
        *oldlenp = sizeof(int32_t);
        if (out_errno != NULL) {
            *out_errno = 0;
        }
        return true;
    }
    if (out_errno != NULL) {
        *out_errno = ENOMEM;
    }
    return true;
}

/*
 * Opt-out flags MUST be verified via open(O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC) + fstat()
 * to prevent symlink races, FIFOs, group/world-writable files, or non-root spoofing.
 */
static inline bool rw_ld_check_flag_file_uid(const char *path, uid_t required_uid) {
    if (path == NULL || path[0] == '\0') {
        return false;
    }

    int fd = open(path, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }

    struct stat st;
    int rc = fstat(fd, &st);
    close(fd);
    if (rc != 0) {
        return false;
    }
    if (!S_ISREG(st.st_mode)) {
        return false;
    }
    if (st.st_uid != required_uid) {
        return false;
    }
    if ((st.st_mode & (mode_t)0022) != 0) {
        return false;
    }
    if (st.st_size < 0 || st.st_size > RW_LD_MAX_SWITCH_BYTES) {
        return false;
    }
    return true;
}

static inline bool rw_ld_check_flag_file(const char *path) {
    return rw_ld_check_flag_file_uid(path, (uid_t)0);
}

static inline enum rw_ld_mg_action rw_ld_classify_mg_key(const char *key_utf8) {
    if (key_utf8 == NULL || key_utf8[0] == '\0') {
        return RW_LD_MG_PASSTHROUGH;
    }
    if (strcmp(key_utf8, "MobileDeviceMinimumVersion") == 0 ||
        strcmp(key_utf8, "kMGQMobileDeviceMinimumVersion") == 0) {
        return RW_LD_MG_RETURN_NULL;
    }
    if (strcmp(key_utf8, "ChipID") == 0 ||
        strcmp(key_utf8, "kMGQChipID") == 0) {
        return RW_LD_MG_CHIP_ID;
    }
    if (strcmp(key_utf8, "BoardId") == 0 ||
        strcmp(key_utf8, "kMGQBoardId") == 0) {
        return RW_LD_MG_BOARD_ID;
    }
    if (strcmp(key_utf8, "SecurityDomain") == 0 ||
        strcmp(key_utf8, "kMGQSecurityDomain") == 0) {
        return RW_LD_MG_SEC_DOMAIN;
    }
    if (strcmp(key_utf8, "UniqueDeviceID") == 0 ||
        strcmp(key_utf8, "kMGQUniqueDeviceID") == 0) {
        return RW_LD_MG_REWRITE_UDID;
    }
    /* UniqueDeviceIDData, UniqueChipID, ProductType, etc. passthrough untouched. */
    return RW_LD_MG_PASSTHROUGH;
}

static inline enum rw_ld_mg_action rw_ld_effective_mg_action_ex(const char *key_utf8,
                                                                bool global_disabled,
                                                                bool mg_passthrough,
                                                                bool keep_8015,
                                                                int32_t *out_s32) {
    if (out_s32 != NULL) {
        *out_s32 = 0;
    }
    if (global_disabled) {
        return RW_LD_MG_PASSTHROUGH;
    }

    enum rw_ld_mg_action raw = rw_ld_classify_mg_key(key_utf8);
    if (raw == RW_LD_MG_RETURN_NULL) {
        return RW_LD_MG_RETURN_NULL;
    }
    if (mg_passthrough) {
        return RW_LD_MG_PASSTHROUGH;
    }

    switch (raw) {
    case RW_LD_MG_CHIP_ID:
        if (out_s32 != NULL) {
            *out_s32 = RW_LD_CHIP_ID_VALUE;
        }
        return RW_LD_MG_CHIP_ID;
    case RW_LD_MG_BOARD_ID:
        if (out_s32 != NULL) {
            *out_s32 = RW_LD_BOARD_ID_VALUE;
        }
        return RW_LD_MG_BOARD_ID;
    case RW_LD_MG_SEC_DOMAIN:
        if (out_s32 != NULL) {
            *out_s32 = RW_LD_SEC_DOMAIN_VALUE;
        }
        return RW_LD_MG_SEC_DOMAIN;
    case RW_LD_MG_REWRITE_UDID:
        return keep_8015 ? RW_LD_MG_PASSTHROUGH : RW_LD_MG_REWRITE_UDID;
    case RW_LD_MG_RETURN_NULL:
    case RW_LD_MG_PASSTHROUGH:
    default:
        return RW_LD_MG_PASSTHROUGH;
    }
}

static inline enum rw_ld_mg_action rw_ld_effective_mg_action(const char *key_utf8,
                                                             bool global_disabled,
                                                             bool mg_passthrough,
                                                             int32_t *out_s32) {
    return rw_ld_effective_mg_action_ex(key_utf8, global_disabled, mg_passthrough, false, out_s32);
}

static inline void rw_ld_latch_init(struct rw_ld_once_latch *latch) {
    if (latch != NULL) {
        __atomic_store_n(&latch->fired, 0u, __ATOMIC_RELEASE);
    }
}

static inline bool rw_ld_latch_try_fire(struct rw_ld_once_latch *latch) {
    if (latch == NULL) {
        return false;
    }
    return __atomic_exchange_n(&latch->fired, 1u, __ATOMIC_ACQ_REL) == 0u;
}

static inline bool rw_ld_latch_has_fired(struct rw_ld_once_latch *latch) {
    if (latch == NULL) {
        return false;
    }
    return __atomic_load_n(&latch->fired, __ATOMIC_ACQUIRE) != 0u;
}

#endif /* RW_LOCKDOWN_FIX_CORE_H */
