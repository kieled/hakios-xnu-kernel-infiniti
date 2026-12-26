#import <CoreFoundation/CoreFoundation.h>
#import <Foundation/Foundation.h>
#include <IOKit/IOKitLib.h>

#include <dlfcn.h>
#include <errno.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mach/mach.h>
#include <netinet/in.h>
#include <notify.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <ptrauth.h>
#include <spawn.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <unistd.h>

#define RW_LD_LOOPBACK_SELFTEST_PATH "/private/var/hakios/lockdown_loopback_selftest"

#include "rw_lockdown_fix_core.h"

#define RW_CU_STORE_ROOT_DIR "/private/var/root/Library/Lockdown"
#define RW_CU_STORE_ROOT_PATH "/private/var/root/Library/Lockdown/cu_pairing_store.plist"
#define RW_CU_STORE_MOBILE_DIR "/private/var/mobile/Library/Preferences"
#define RW_CU_STORE_MOBILE_PATH "/private/var/mobile/Library/Preferences/com.redwood.cu_pairing_store.plist"
#define RW_DDI_STATE_DIR "/private/var/hakios/ddi_state"
#define RW_DDI_NONCE_PATH "/private/var/hakios/ddi_state/cryptex_nonce.bin"
#define RW_DDI_SIG_PATH "/private/var/hakios/ddi_state/mounted_sig.bin"
#define RW_DDI_MOUNT_MARKER "/System/Developer/.rw_ddi_mounted"
#define RW_DDI_FALLBACK_MARKER "/private/var/hakios/system_developer/.rw_ddi_mounted"
#define RW_DDI_MOUNTER_BIN "/var/jb/usr/bin/rw-ddi-mounter"
#define RW_LD_TIMEOUT_NS ((int64_t)(1200LL * 1000000LL))
#define RW_LD_ERR_NOT_FOUND ((NSInteger)-6727)
#define RW_LD_ERR_PARAM ((NSInteger)-6705)
#define RW_LD_ERR_INTERNAL ((NSInteger)-6700)

#ifndef DYLD_INTERPOSE
#define DYLD_INTERPOSE(_replacement, _replacee) \
    __attribute__((used)) static struct { \
        const void *replacement; \
        const void *replacee; \
    } _interpose_##_replacee __attribute__((section("__DATA,__interpose"))) = { \
        (const void *)(unsigned long)&_replacement, \
        (const void *)(unsigned long)&_replacee, \
    };
#endif

extern CFTypeRef MGCopyAnswer(CFStringRef key, CFDictionaryRef options);

@interface RWLockdownTimeoutState : NSObject {
@public
    struct rw_ld_once_latch latch;
}
@property (copy) id callback;
@end

@implementation RWLockdownTimeoutState
@end

static pthread_mutex_t g_cu_store_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_ct_swizzle_lock = PTHREAD_MUTEX_INITIALIZER;
static BOOL g_ct_swizzled = NO;
static int g_dyld_replaying = 0;

/* Saved original CUPairingManager IMPs (optional fallback if RW_LD_FORWARD_RAPPORTD=1). */
static void (*g_orig_cu_get_identity)(id, SEL, NSUInteger, void (^)(id, NSError *));
static void (*g_orig_cu_delete_identity)(id, SEL, NSUInteger, void (^)(NSError *));
static void (*g_orig_cu_get_peers)(id, SEL, NSUInteger, void (^)(NSArray *, NSError *));
static void (*g_orig_cu_save_peer)(id, SEL, id, NSUInteger, void (^)(NSError *));
static void (*g_orig_cu_remove_peer)(id, SEL, id, NSUInteger, void (^)(NSError *));
static void (*g_orig_cu_find_peer)(id, SEL, id, NSUInteger, void (^)(id, NSError *));

/* Saved CoreTelephonyClient IMPs. */
static void (*g_orig_ct_copy_carrier_bundle)(id, SEL, id, void (^)(id, NSError *));
static void (*g_orig_ct_get_sub_info)(id, SEL, void (^)(id, NSError *));

/* Saved remote_device_browse_present pointer. */
typedef void *(*rw_rdbp_fn_t)(uint32_t type, dispatch_queue_t queue, void (^callback)(void *device, bool canceled));
static rw_rdbp_fn_t g_orig_remote_device_browse_present = NULL;

static bool rw_ld_usb_apple_enabled(void) {
    static int cached = -1;
    int v = __atomic_load_n(&cached, __ATOMIC_ACQUIRE);
    if (v >= 0) {
        return v == 1;
    }
    int enabled = 0;
    size_t len = sizeof(enabled);
    if (sysctlbyname("kern.hakios.usb_apple", &enabled, &len, NULL, 0) != 0) {
        enabled = 0;
    }
    v = (enabled == 1) ? 1 : 0;
    __atomic_store_n(&cached, v, __ATOMIC_RELEASE);
    return v == 1;
}

static uint64_t rw_ld_read_dt_ecid(void) {
    static uint64_t cached_ecid = 0;
    uint64_t v = __atomic_load_n(&cached_ecid, __ATOMIC_ACQUIRE);
    if (v != 0u) {
        return v;
    }
    io_registry_entry_t chosen = IORegistryEntryFromPath(MACH_PORT_NULL, "IODeviceTree:/chosen");
    if (chosen != MACH_PORT_NULL) {
        CFTypeRef prop = IORegistryEntryCreateCFProperty(chosen, CFSTR("unique-chip-id"), kCFAllocatorDefault, 0);
        IOObjectRelease(chosen);
        if (prop != NULL) {
            if (CFGetTypeID(prop) == CFDataGetTypeID()) {
                const uint8_t *bytes = CFDataGetBytePtr((CFDataRef)prop);
                CFIndex len = CFDataGetLength((CFDataRef)prop);
                if (len > 0) {
                    (void)rw_ld_decode_dt_ecid(bytes, (size_t)len, &v);
                }
            } else if (CFGetTypeID(prop) == CFNumberGetTypeID()) {
                int64_t n = 0;
                if (CFNumberGetValue((CFNumberRef)prop, kCFNumberSInt64Type, &n) && n > 0) {
                    v = (uint64_t)n;
                }
            }
            CFRelease(prop);
        }
    }
    if (v == 0u) {
        /* Fallback: align with kernel kern.hakios.usb_serial (00008030<16 hex ECID>) if DT lacked unique-chip-id. */
        char serial[64] = {0};
        size_t slen = sizeof(serial) - 1u;
        if (sysctlbyname("kern.hakios.usb_serial", serial, &slen, NULL, 0) == 0 && slen >= 24u) {
            serial[sizeof(serial) - 1u] = '\0';
            uint64_t parsed = 0;
            bool ok = true;
            for (size_t i = 8u; i < 24u; i++) {
                char c = serial[i];
                uint64_t nib = 0;
                if (c >= '0' && c <= '9') nib = (uint64_t)(c - '0');
                else if (c >= 'a' && c <= 'f') nib = (uint64_t)(10 + (c - 'a'));
                else if (c >= 'A' && c <= 'F') nib = (uint64_t)(10 + (c - 'A'));
                else { ok = false; break; }
                parsed = (parsed << 4) | nib;
            }
            if (ok && parsed != 0u) {
                v = parsed;
            }
        }
    }
    if (v == 0u) {
        fprintf(stderr, "hakios-lockdown: warning: unique-chip-id and kern.hakios.usb_serial unavailable; falling back to ECID 1\n");
        v = 1ULL;
    }
    __atomic_store_n(&cached_ecid, v, __ATOMIC_RELEASE);
    return v;
}

static enum rw_ld_proc_role rw_ld_active_role(void) {
    if (!rw_ld_usb_apple_enabled()) {
        return RW_LD_ROLE_NONE;
    }
    enum rw_ld_proc_role role = rw_ld_classify_process(getprogname());
    if (role == RW_LD_ROLE_NONE) {
        return RW_LD_ROLE_NONE;
    }
    if (rw_ld_check_flag_file(RW_LD_DISABLE_PATH)) {
        return RW_LD_ROLE_NONE;
    }
    return role;
}

static bool rw_ld_active_for_lockdownd(void) {
    return rw_ld_active_role() == RW_LD_ROLE_LOCKDOWND;
}

static bool rw_ld_devmode_enabled(void) {
    return access(RW_LD_DEVMODE_OFF_PATH, F_OK) != 0;
}

static const char *rw_cu_store_dir(void) {
    return (geteuid() == 0) ? RW_CU_STORE_ROOT_DIR : RW_CU_STORE_MOBILE_DIR;
}

static const char *rw_cu_store_path(void) {
    return (geteuid() == 0) ? RW_CU_STORE_ROOT_PATH : RW_CU_STORE_MOBILE_PATH;
}

static bool rw_cu_forward_rapportd(void) {
    const char *v = getenv("RW_LD_FORWARD_RAPPORTD");
    return v != NULL && strcmp(v, "1") == 0;
}

static id rw_get_obj_prop(id obj, const char *sel_name) {
    if (obj == nil || sel_name == NULL) {
        return nil;
    }
    SEL s = sel_registerName(sel_name);
    if (![obj respondsToSelector:s]) {
        return nil;
    }
    return ((id (*)(id, SEL))objc_msgSend)(obj, s);
}

static void rw_set_obj_prop(id obj, const char *sel_name, id val) {
    if (obj == nil || sel_name == NULL) {
        return;
    }
    SEL s = sel_registerName(sel_name);
    if (![obj respondsToSelector:s]) {
        return;
    }
    ((void (*)(id, SEL, id))objc_msgSend)(obj, s, val);
}

static dispatch_queue_t rw_cu_mgr_queue(id mgr) {
    id q = rw_get_obj_prop(mgr, "dispatchQueue");
    if (q != nil) {
        return (dispatch_queue_t)q;
    }
    return dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0);
}

static NSError *rw_osstatus_error(NSInteger code) {
    return [NSError errorWithDomain:NSOSStatusErrorDomain code:code userInfo:nil];
}

static NSError *rw_timeout_error(void) {
    return [NSError errorWithDomain:NSPOSIXErrorDomain code:ETIMEDOUT userInfo:nil];
}

static NSMutableDictionary *rw_cu_load_store_locked(void) {
    NSMutableDictionary *root = nil;
    NSString *storePath = [NSString stringWithUTF8String:rw_cu_store_path()];
    NSData *data = [NSData dataWithContentsOfFile:storePath];
    if (data != nil && data.length > 0) {
        id plist = [NSPropertyListSerialization propertyListWithData:data
                                                             options:NSPropertyListMutableContainersAndLeaves
                                                              format:NULL
                                                               error:nil];
        if ([plist isKindOfClass:[NSDictionary class]]) {
            root = [plist mutableCopy];
        }
    }
    if (root == nil) {
        root = [NSMutableDictionary dictionary];
    }
    id existingPeers = root[@"Peers"];
    if ([existingPeers isKindOfClass:[NSDictionary class]]) {
        root[@"Peers"] = [existingPeers mutableCopy];
    } else {
        root[@"Peers"] = [NSMutableDictionary dictionary];
    }
    return root;
}

static NSError *rw_cu_save_store_locked(NSDictionary *store) {
    NSFileManager *fm = [NSFileManager defaultManager];
    const char *dirC = rw_cu_store_dir();
    const char *pathC = rw_cu_store_path();
    NSString *dirStr = [NSString stringWithUTF8String:dirC];
    NSError *dirErr = nil;
    NSDictionary *dirAttrs = @{NSFilePosixPermissions: @0755};
    if (![fm createDirectoryAtPath:dirStr
       withIntermediateDirectories:YES
                        attributes:dirAttrs
                             error:&dirErr]) {
        if (dirErr != nil) {
            return dirErr;
        }
        return rw_osstatus_error(RW_LD_ERR_INTERNAL);
    }

    NSError *plistErr = nil;
    NSData *binData = [NSPropertyListSerialization dataWithPropertyList:store
                                                               format:NSPropertyListBinaryFormat_v1_0
                                                              options:0
                                                                error:&plistErr];
    if (binData == nil) {
        return plistErr ?: rw_osstatus_error(RW_LD_ERR_INTERNAL);
    }

    char tmpPath[256];
    int tn = snprintf(tmpPath, sizeof(tmpPath), "%s/.cu_pairing_store.plist.tmp.XXXXXX", dirC);
    if (tn <= 0 || (size_t)tn >= sizeof(tmpPath)) {
        return rw_osstatus_error(RW_LD_ERR_INTERNAL);
    }
    int fd = mkstemp(tmpPath);
    if (fd < 0) {
        return [NSError errorWithDomain:NSPOSIXErrorDomain code:errno userInfo:nil];
    }

    const uint8_t *bytes = (const uint8_t *)binData.bytes;
    size_t remaining = (size_t)binData.length;
    size_t offset = 0;
    while (remaining > 0) {
        ssize_t written = write(fd, bytes + offset, remaining);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            int saved = errno;
            close(fd);
            unlink(tmpPath);
            return [NSError errorWithDomain:NSPOSIXErrorDomain code:saved userInfo:nil];
        }
        offset += (size_t)written;
        remaining -= (size_t)written;
    }

    if (fchmod(fd, 0600) != 0) {
        int saved = errno;
        close(fd);
        unlink(tmpPath);
        return [NSError errorWithDomain:NSPOSIXErrorDomain code:saved userInfo:nil];
    }
    (void)fsync(fd);
    if (close(fd) != 0) {
        int saved = errno;
        unlink(tmpPath);
        return [NSError errorWithDomain:NSPOSIXErrorDomain code:saved userInfo:nil];
    }
    if (rename(tmpPath, pathC) != 0) {
        int saved = errno;
        unlink(tmpPath);
        return [NSError errorWithDomain:NSPOSIXErrorDomain code:saved userInfo:nil];
    }
    return nil;
}

static id rw_cu_hydrate_identity(NSDictionary *entry) {
    if (![entry isKindOfClass:[NSDictionary class]]) {
        return nil;
    }
    NSString *idStr = entry[@"id"];
    NSData *pk = entry[@"pk"];
    NSData *sk = entry[@"sk"];
    NSData *irk = entry[@"irk"];
    if (![idStr isKindOfClass:[NSString class]] ||
        ![pk isKindOfClass:[NSData class]] || pk.length != 32 ||
        ![sk isKindOfClass:[NSData class]] || sk.length != 64) {
        return nil;
    }
    NSUUID *uuid = [[NSUUID alloc] initWithUUIDString:idStr];
    if (uuid == nil) {
        return nil;
    }
    Class clsIdent = objc_getClass("CUPairingIdentity");
    if (clsIdent == Nil) {
        return nil;
    }
    id ident = [[clsIdent alloc] init];
    if (ident == nil) {
        return nil;
    }
    rw_set_obj_prop(ident, "setIdentifier:", uuid);
    rw_set_obj_prop(ident, "setPublicKey:", pk);
    rw_set_obj_prop(ident, "setSecretKey:", sk);
    if ([irk isKindOfClass:[NSData class]] && irk.length > 0) {
        rw_set_obj_prop(ident, "setAltIRK:", irk);
    }
    return ident;
}

static id rw_cu_hydrate_peer(NSString *fallbackUUID, NSDictionary *entry) {
    if (![entry isKindOfClass:[NSDictionary class]]) {
        return nil;
    }
    Class clsPeer = objc_getClass("CUPairedPeer");
    if (clsPeer == Nil) {
        return nil;
    }
    id peer = [[clsPeer alloc] init];
    if (peer == nil) {
        return nil;
    }

    NSString *idStr = [entry[@"identifier"] isKindOfClass:[NSString class]] ? entry[@"identifier"] : fallbackUUID;
    if ([idStr isKindOfClass:[NSString class]] && idStr.length > 0) {
        NSUUID *uuid = [[NSUUID alloc] initWithUUIDString:idStr];
        if (uuid != nil) {
            rw_set_obj_prop(peer, "setIdentifier:", uuid);
        }
    }
    id pk = entry[@"publicKey"];
    if ([pk isKindOfClass:[NSData class]]) {
        rw_set_obj_prop(peer, "setPublicKey:", pk);
    }
    id name = entry[@"name"];
    if ([name isKindOfClass:[NSString class]]) {
        rw_set_obj_prop(peer, "setName:", name);
    }
    id model = entry[@"model"];
    if ([model isKindOfClass:[NSString class]]) {
        rw_set_obj_prop(peer, "setModel:", model);
    }
    id label = entry[@"label"];
    if ([label isKindOfClass:[NSString class]]) {
        rw_set_obj_prop(peer, "setLabel:", label);
    }
    id info = entry[@"info"];
    if ([info isKindOfClass:[NSDictionary class]]) {
        rw_set_obj_prop(peer, "setInfo:", info);
    }
    id acl = entry[@"acl"];
    if ([acl isKindOfClass:[NSDictionary class]]) {
        rw_set_obj_prop(peer, "setAcl:", acl);
    }
    id irk = entry[@"altIRK"];
    if ([irk isKindOfClass:[NSData class]]) {
        rw_set_obj_prop(peer, "setAltIRK:", irk);
    }
    id dateMod = entry[@"dateModified"];
    if ([dateMod isKindOfClass:[NSDate class]]) {
        rw_set_obj_prop(peer, "setDateModified:", dateMod);
    }
    return peer;
}

static NSString *rw_cu_find_peer_key_locked(NSDictionary *peers, id queryPeer) {
    if (peers == nil || queryPeer == nil) {
        return nil;
    }
    id identObj = rw_get_obj_prop(queryPeer, "identifier");
    NSString *uuidStr = [identObj isKindOfClass:[NSUUID class]] ? [(NSUUID *)identObj UUIDString] : nil;
    id pkObj = rw_get_obj_prop(queryPeer, "publicKey");
    NSData *queryPK = ([pkObj isKindOfClass:[NSData class]] && [(NSData *)pkObj length] > 0) ? (NSData *)pkObj : nil;

    if (uuidStr.length > 0) {
        NSDictionary *cand = peers[uuidStr];
        if ([cand isKindOfClass:[NSDictionary class]]) {
            id candPK = cand[@"publicKey"];
            if (queryPK == nil || ![candPK isKindOfClass:[NSData class]] || [candPK isEqualToData:queryPK]) {
                return uuidStr;
            }
        }
    }
    if (queryPK != nil) {
        NSArray *keys = [[peers allKeys] sortedArrayUsingSelector:@selector(compare:)];
        for (NSString *k in keys) {
            NSDictionary *cand = peers[k];
            if (![cand isKindOfClass:[NSDictionary class]]) {
                continue;
            }
            id candPK = cand[@"publicKey"];
            if ([candPK isKindOfClass:[NSData class]] && [candPK isEqualToData:queryPK]) {
                return k;
            }
        }
    }
    return nil;
}

static void rw_cu_get_pairing_identity(id self, SEL _cmd, NSUInteger options, void (^completion)(id, NSError *)) {
    if (rw_cu_forward_rapportd() && g_orig_cu_get_identity != NULL) {
        g_orig_cu_get_identity(self, _cmd, options, completion);
        return;
    }

    dispatch_queue_t q = rw_cu_mgr_queue(self);
    id ident = nil;
    NSError *err = nil;

    pthread_mutex_lock(&g_cu_store_lock);
    NSMutableDictionary *store = rw_cu_load_store_locked();
    ident = rw_cu_hydrate_identity(store[@"Identity"]);
    if (ident == nil) {
        Class clsIdent = objc_getClass("CUPairingIdentity");
        SEL randSel = sel_registerName("setRandomKeyPair");
        if (clsIdent != Nil) {
            id fresh = [[clsIdent alloc] init];
            NSUUID *uuid = [NSUUID UUID];
            uint8_t irkBuf[16];
            arc4random_buf(irkBuf, sizeof(irkBuf));
            NSData *irk = [NSData dataWithBytes:irkBuf length:sizeof(irkBuf)];
            rw_set_obj_prop(fresh, "setIdentifier:", uuid);
            rw_set_obj_prop(fresh, "setAltIRK:", irk);
            if ([fresh respondsToSelector:randSel]) {
                ((void (*)(id, SEL))objc_msgSend)(fresh, randSel);
            }
            id pk = rw_get_obj_prop(fresh, "publicKey");
            id sk = rw_get_obj_prop(fresh, "secretKey");
            if ([pk isKindOfClass:[NSData class]] && [(NSData *)pk length] == 32 &&
                [sk isKindOfClass:[NSData class]] && [(NSData *)sk length] == 64) {
                store[@"Identity"] = @{
                    @"id": uuid.UUIDString,
                    @"pk": pk,
                    @"sk": sk,
                    @"irk": irk,
                };
                err = rw_cu_save_store_locked(store);
                if (err == nil) {
                    ident = fresh;
                }
            } else {
                err = rw_osstatus_error(RW_LD_ERR_INTERNAL);
            }
        } else {
            err = rw_osstatus_error(RW_LD_ERR_INTERNAL);
        }
    }
    pthread_mutex_unlock(&g_cu_store_lock);

    if (completion != nil) {
        void (^cb)(id, NSError *) = [completion copy];
        dispatch_async(q, ^{
            cb(ident, err);
        });
    }
}

static void rw_cu_delete_pairing_identity(id self, SEL _cmd, NSUInteger options, void (^completion)(NSError *)) {
    if (rw_cu_forward_rapportd() && g_orig_cu_delete_identity != NULL) {
        g_orig_cu_delete_identity(self, _cmd, options, completion);
        return;
    }

    dispatch_queue_t q = rw_cu_mgr_queue(self);
    NSError *err = nil;

    pthread_mutex_lock(&g_cu_store_lock);
    NSMutableDictionary *store = rw_cu_load_store_locked();
    if (store[@"Identity"] != nil) {
        [store removeObjectForKey:@"Identity"];
        err = rw_cu_save_store_locked(store);
    }
    pthread_mutex_unlock(&g_cu_store_lock);

    if (completion != nil) {
        void (^cb)(NSError *) = [completion copy];
        dispatch_async(q, ^{
            cb(err);
        });
    }
}

static void rw_cu_get_paired_peers(id self, SEL _cmd, NSUInteger options, void (^completion)(NSArray *, NSError *)) {
    if (rw_cu_forward_rapportd() && g_orig_cu_get_peers != NULL) {
        g_orig_cu_get_peers(self, _cmd, options, completion);
        return;
    }

    dispatch_queue_t q = rw_cu_mgr_queue(self);
    NSMutableArray *result = [NSMutableArray array];

    pthread_mutex_lock(&g_cu_store_lock);
    NSMutableDictionary *store = rw_cu_load_store_locked();
    NSDictionary *peers = store[@"Peers"];
    NSArray *keys = [[peers allKeys] sortedArrayUsingSelector:@selector(compare:)];
    for (NSString *k in keys) {
        id hydrated = rw_cu_hydrate_peer(k, peers[k]);
        if (hydrated != nil) {
            [result addObject:hydrated];
        }
    }
    pthread_mutex_unlock(&g_cu_store_lock);

    if (completion != nil) {
        void (^cb)(NSArray *, NSError *) = [completion copy];
        NSArray *snapshot = [result copy];
        dispatch_async(q, ^{
            cb(snapshot, nil);
        });
    }
}

static void rw_cu_save_paired_peer(id self, SEL _cmd, id peer, NSUInteger options, void (^completion)(NSError *)) {
    if (rw_cu_forward_rapportd() && g_orig_cu_save_peer != NULL) {
        g_orig_cu_save_peer(self, _cmd, peer, options, completion);
        return;
    }

    dispatch_queue_t q = rw_cu_mgr_queue(self);
    NSError *err = nil;

    if (peer == nil) {
        err = rw_osstatus_error(RW_LD_ERR_PARAM);
    } else {
        id identObj = rw_get_obj_prop(peer, "identifier");
        NSString *uuidStr = [identObj isKindOfClass:[NSUUID class]] ? [(NSUUID *)identObj UUIDString] : nil;
        id pkObj = rw_get_obj_prop(peer, "publicKey");
        NSData *pk = ([pkObj isKindOfClass:[NSData class]] && [(NSData *)pkObj length] > 0) ? (NSData *)pkObj : nil;
        id nameObj = rw_get_obj_prop(peer, "name");
        id modelObj = rw_get_obj_prop(peer, "model");
        id labelObj = rw_get_obj_prop(peer, "label");
        id infoObj = rw_get_obj_prop(peer, "info");
        id aclObj = rw_get_obj_prop(peer, "acl");
        id irkObj = rw_get_obj_prop(peer, "altIRK");
        id dateObj = rw_get_obj_prop(peer, "dateModified");

        pthread_mutex_lock(&g_cu_store_lock);
        NSMutableDictionary *store = rw_cu_load_store_locked();
        NSMutableDictionary *peers = store[@"Peers"];
        NSString *targetKey = uuidStr;
        if (targetKey.length == 0 && pk != nil) {
            targetKey = rw_cu_find_peer_key_locked(peers, peer);
            if (targetKey.length == 0) {
                targetKey = [[NSUUID UUID] UUIDString];
            }
        }
        if (targetKey.length == 0) {
            err = rw_osstatus_error(RW_LD_ERR_PARAM);
        } else {
            NSMutableDictionary *entry = nil;
            if ([peers[targetKey] isKindOfClass:[NSDictionary class]]) {
                entry = [peers[targetKey] mutableCopy];
            } else {
                entry = [NSMutableDictionary dictionary];
            }
            entry[@"identifier"] = targetKey;
            if (pk != nil) {
                entry[@"publicKey"] = pk;
            }
            if ([nameObj isKindOfClass:[NSString class]]) {
                entry[@"name"] = nameObj;
            }
            if ([modelObj isKindOfClass:[NSString class]]) {
                entry[@"model"] = modelObj;
            }
            if ([labelObj isKindOfClass:[NSString class]]) {
                entry[@"label"] = labelObj;
            }
            if ([infoObj isKindOfClass:[NSDictionary class]]) {
                if ([entry[@"info"] isKindOfClass:[NSDictionary class]]) {
                    NSMutableDictionary *mergedInfo = [entry[@"info"] mutableCopy];
                    [mergedInfo addEntriesFromDictionary:(NSDictionary *)infoObj];
                    entry[@"info"] = [mergedInfo copy];
                } else {
                    entry[@"info"] = [(NSDictionary *)infoObj copy];
                }
            }
            if ([aclObj isKindOfClass:[NSDictionary class]]) {
                if ([entry[@"acl"] isKindOfClass:[NSDictionary class]]) {
                    NSMutableDictionary *mergedAcl = [entry[@"acl"] mutableCopy];
                    [mergedAcl addEntriesFromDictionary:(NSDictionary *)aclObj];
                    entry[@"acl"] = [mergedAcl copy];
                } else {
                    entry[@"acl"] = [(NSDictionary *)aclObj copy];
                }
            }
            if ([irkObj isKindOfClass:[NSData class]] && [(NSData *)irkObj length] > 0) {
                entry[@"altIRK"] = irkObj;
            }
            entry[@"dateModified"] = [dateObj isKindOfClass:[NSDate class]] ? dateObj : [NSDate date];
            peers[targetKey] = entry;
            err = rw_cu_save_store_locked(store);
        }
        pthread_mutex_unlock(&g_cu_store_lock);
    }

    if (completion != nil) {
        void (^cb)(NSError *) = [completion copy];
        dispatch_async(q, ^{
            cb(err);
        });
    }
}

static void rw_cu_remove_paired_peer(id self, SEL _cmd, id peer, NSUInteger options, void (^completion)(NSError *)) {
    if (rw_cu_forward_rapportd() && g_orig_cu_remove_peer != NULL) {
        g_orig_cu_remove_peer(self, _cmd, peer, options, completion);
        return;
    }

    dispatch_queue_t q = rw_cu_mgr_queue(self);
    NSError *err = nil;

    if (peer == nil) {
        err = rw_osstatus_error(RW_LD_ERR_PARAM);
    } else {
        pthread_mutex_lock(&g_cu_store_lock);
        NSMutableDictionary *store = rw_cu_load_store_locked();
        NSMutableDictionary *peers = store[@"Peers"];
        NSString *key = rw_cu_find_peer_key_locked(peers, peer);
        if (key != nil) {
            [peers removeObjectForKey:key];
            err = rw_cu_save_store_locked(store);
        } else {
            err = rw_osstatus_error(RW_LD_ERR_NOT_FOUND);
        }
        pthread_mutex_unlock(&g_cu_store_lock);
    }

    if (completion != nil) {
        void (^cb)(NSError *) = [completion copy];
        dispatch_async(q, ^{
            cb(err);
        });
    }
}

static void rw_cu_find_paired_peer(id self, SEL _cmd, id peer, NSUInteger options, void (^completion)(id, NSError *)) {
    if (rw_cu_forward_rapportd() && g_orig_cu_find_peer != NULL) {
        g_orig_cu_find_peer(self, _cmd, peer, options, completion);
        return;
    }

    dispatch_queue_t q = rw_cu_mgr_queue(self);
    id found = nil;
    NSError *err = nil;

    if (peer == nil) {
        err = rw_osstatus_error(RW_LD_ERR_NOT_FOUND);
    } else {
        pthread_mutex_lock(&g_cu_store_lock);
        NSMutableDictionary *store = rw_cu_load_store_locked();
        NSDictionary *peers = store[@"Peers"];
        NSString *key = rw_cu_find_peer_key_locked(peers, peer);
        if (key != nil) {
            found = rw_cu_hydrate_peer(key, peers[key]);
        }
        pthread_mutex_unlock(&g_cu_store_lock);
        if (found == nil) {
            err = rw_osstatus_error(RW_LD_ERR_NOT_FOUND);
        }
    }

    if (completion != nil) {
        void (^cb)(id, NSError *) = [completion copy];
        dispatch_async(q, ^{
            cb(found, err);
        });
    }
}

static void rw_install_cu_pairing_hooks(void) {
    (void)dlopen("/System/Library/PrivateFrameworks/CoreUtils.framework/CoreUtils", RTLD_NOW);
    Class clsMgr = objc_getClass("CUPairingManager");
    if (clsMgr == Nil) {
        return;
    }

    Method m;
    if ((m = class_getInstanceMethod(clsMgr, sel_registerName("getPairingIdentityWithOptions:completion:"))) != NULL) {
        g_orig_cu_get_identity = (void (*)(id, SEL, NSUInteger, void (^)(id, NSError *)))
            method_setImplementation(m, (IMP)rw_cu_get_pairing_identity);
    }
    if ((m = class_getInstanceMethod(clsMgr, sel_registerName("deletePairingIdentityWithOptions:completion:"))) != NULL) {
        g_orig_cu_delete_identity = (void (*)(id, SEL, NSUInteger, void (^)(NSError *)))
            method_setImplementation(m, (IMP)rw_cu_delete_pairing_identity);
    }
    if ((m = class_getInstanceMethod(clsMgr, sel_registerName("getPairedPeersWithOptions:completion:"))) != NULL) {
        g_orig_cu_get_peers = (void (*)(id, SEL, NSUInteger, void (^)(NSArray *, NSError *)))
            method_setImplementation(m, (IMP)rw_cu_get_paired_peers);
    }
    if ((m = class_getInstanceMethod(clsMgr, sel_registerName("savePairedPeer:options:completion:"))) != NULL) {
        g_orig_cu_save_peer = (void (*)(id, SEL, id, NSUInteger, void (^)(NSError *)))
            method_setImplementation(m, (IMP)rw_cu_save_paired_peer);
    }
    if ((m = class_getInstanceMethod(clsMgr, sel_registerName("removePairedPeer:options:completion:"))) != NULL) {
        g_orig_cu_remove_peer = (void (*)(id, SEL, id, NSUInteger, void (^)(NSError *)))
            method_setImplementation(m, (IMP)rw_cu_remove_paired_peer);
    }
    if ((m = class_getInstanceMethod(clsMgr, sel_registerName("findPairedPeer:options:completion:"))) != NULL) {
        g_orig_cu_find_peer = (void (*)(id, SEL, id, NSUInteger, void (^)(id, NSError *)))
            method_setImplementation(m, (IMP)rw_cu_find_paired_peer);
    }
}

static RWLockdownTimeoutState *rw_make_ct_timeout_guard(id completion, void (^*out_wrapped)(id, NSError *)) {
    if (completion == nil) {
        *out_wrapped = nil;
        return nil;
    }
    RWLockdownTimeoutState *state = [[RWLockdownTimeoutState alloc] init];
    rw_ld_latch_init(&state->latch);
    state.callback = completion;

    *out_wrapped = ^(id result, NSError *err) {
        if (rw_ld_latch_try_fire(&state->latch)) {
            void (^cb)(id, NSError *) = state.callback;
            state.callback = nil;
            if (cb != nil) {
                cb(result, err);
            }
        }
    };

    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, RW_LD_TIMEOUT_NS),
                   dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0),
                   ^{
                       if (rw_ld_latch_try_fire(&state->latch)) {
                           void (^cb)(id, NSError *) = state.callback;
                           state.callback = nil;
                           if (cb != nil) {
                               cb(nil, rw_timeout_error());
                           }
                       }
                   });
    return state;
}

static void rw_ct_copy_carrier_bundle(id self, SEL _cmd, id ctx, void (^completion)(id, NSError *)) {
    if (g_orig_ct_copy_carrier_bundle == NULL) {
        if (completion != nil) {
            completion(nil, rw_timeout_error());
        }
        return;
    }
    void (^wrapped)(id, NSError *) = nil;
    (void)rw_make_ct_timeout_guard(completion, &wrapped);
    g_orig_ct_copy_carrier_bundle(self, _cmd, ctx, wrapped);
}

static void rw_ct_get_subscription_info(id self, SEL _cmd, void (^completion)(id, NSError *)) {
    if (g_orig_ct_get_sub_info == NULL) {
        if (completion != nil) {
            completion(nil, rw_timeout_error());
        }
        return;
    }
    void (^wrapped)(id, NSError *) = nil;
    (void)rw_make_ct_timeout_guard(completion, &wrapped);
    g_orig_ct_get_sub_info(self, _cmd, wrapped);
}

static bool rw_ct_method_takes_block_at(Method m, unsigned int total_args, unsigned int block_arg_idx) {
    if (m == NULL) {
        return false;
    }
    if (method_getNumberOfArguments(m) != total_args) {
        return false;
    }
    char ret_buf[16];
    method_getReturnType(m, ret_buf, sizeof(ret_buf));
    if (ret_buf[0] != 'v') {
        return false;
    }
    char arg_buf[32];
    method_getArgumentType(m, block_arg_idx, arg_buf, sizeof(arg_buf));
    return strncmp(arg_buf, "@?", 2) == 0;
}

static void rw_ct_try_install_hooks(void) {
    if (!rw_ld_active_for_lockdownd()) {
        return;
    }
    pthread_mutex_lock(&g_ct_swizzle_lock);
    if (!g_ct_swizzled) {
        Class clsCT = objc_getClass("CoreTelephonyClient");
        if (clsCT != Nil) {
            Method mBundle = class_getInstanceMethod(clsCT, sel_registerName("copyCarrierBundleLocation:completion:"));
            if (rw_ct_method_takes_block_at(mBundle, 4, 3)) {
                g_orig_ct_copy_carrier_bundle = (void (*)(id, SEL, id, void (^)(id, NSError *)))
                    method_setImplementation(mBundle, (IMP)rw_ct_copy_carrier_bundle);
            }
            Method mSub = class_getInstanceMethod(clsCT, sel_registerName("getSubscriptionInfo:"));
            if (rw_ct_method_takes_block_at(mSub, 3, 2)) {
                g_orig_ct_get_sub_info = (void (*)(id, SEL, void (^)(id, NSError *)))
                    method_setImplementation(mSub, (IMP)rw_ct_get_subscription_info);
            }
            g_ct_swizzled = YES;
        }
    }
    pthread_mutex_unlock(&g_ct_swizzle_lock);
}

static void rw_ct_image_added_cb(const struct mach_header *mh, intptr_t vmaddr_slide) {
    (void)mh;
    (void)vmaddr_slide;
    if (g_dyld_replaying != 0 || g_ct_swizzled) {
        return;
    }
    rw_ct_try_install_hooks();
}

static void *hook_remote_device_browse_present(uint32_t type,
                                              dispatch_queue_t queue,
                                              void (^callback)(void *device, bool canceled)) {
    if (callback == nil) {
        if (g_orig_remote_device_browse_present != NULL) {
            return g_orig_remote_device_browse_present(type, queue, callback);
        }
        return NULL;
    }

    dispatch_queue_t target_q = queue ?: dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0);
    RWLockdownTimeoutState *state = [[RWLockdownTimeoutState alloc] init];
    rw_ld_latch_init(&state->latch);
    state.callback = callback;

    void (^wrapped)(void *device, bool canceled) = ^(void *device, bool canceled) {
        void (^cb)(void *, bool) = state.callback;
        if (cb == nil) {
            return;
        }
        if (device != NULL && !canceled) {
            if (!rw_ld_latch_has_fired(&state->latch)) {
                cb(device, false);
            }
            return;
        }
        if (rw_ld_latch_try_fire(&state->latch)) {
            state.callback = nil;
            cb(NULL, true);
        }
    };

    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, RW_LD_TIMEOUT_NS),
                   target_q,
                   ^{
                       if (rw_ld_latch_try_fire(&state->latch)) {
                           void (^cb)(void *, bool) = state.callback;
                           state.callback = nil;
                           if (cb != nil) {
                               cb(NULL, true);
                           }
                       }
                   });

    if (g_orig_remote_device_browse_present != NULL) {
        return g_orig_remote_device_browse_present(type, target_q, wrapped);
    }
    dispatch_async(target_q, ^{
        if (rw_ld_latch_try_fire(&state->latch)) {
            void (^cb)(void *, bool) = state.callback;
            state.callback = nil;
            if (cb != nil) {
                cb(NULL, true);
            }
        }
    });
    return NULL;
}

static void rw_rebind_main_exe_symbol(const char *sym_name, void *replacement, void **out_orig) {
    if (sym_name == NULL || replacement == NULL) {
        return;
    }
    void *sym = dlsym(RTLD_DEFAULT, sym_name);
    if (sym == NULL) {
        return;
    }
    void *stripped_sym = ptrauth_strip(sym, ptrauth_key_asia);
    if (out_orig != NULL) {
        *out_orig = sym;
    }

    const struct mach_header_64 *mh = (const struct mach_header_64 *)_dyld_get_image_header(0);
    if (mh == NULL || mh->magic != MH_MAGIC_64) {
        return;
    }
    intptr_t slide = _dyld_get_image_vmaddr_slide(0);
    const uint8_t *lc_ptr = (const uint8_t *)(mh + 1);
    void *raw_repl = ptrauth_strip(replacement, ptrauth_key_asia);

    for (uint32_t i = 0; i < mh->ncmds; i++) {
        const struct load_command *lc = (const struct load_command *)lc_ptr;
        if (lc->cmd == LC_SEGMENT_64) {
            const struct segment_command_64 *seg = (const struct segment_command_64 *)lc;
            bool is_const_got_seg = (strncmp(seg->segname, "__DATA_CONST", 16) == 0 ||
                                     strncmp(seg->segname, "__AUTH_CONST", 16) == 0 ||
                                     strncmp(seg->segname, "__DATA", 16) == 0 ||
                                     strncmp(seg->segname, "__AUTH", 16) == 0);
            if (is_const_got_seg) {
                const struct section_64 *sects = (const struct section_64 *)(seg + 1);
                for (uint32_t s = 0; s < seg->nsects; s++) {
                    bool is_auth_got = (strncmp(sects[s].sectname, "__auth_got", 16) == 0);
                    bool is_plain_got = (strncmp(sects[s].sectname, "__got", 16) == 0);
                    if (!is_auth_got && !is_plain_got) {
                        continue;
                    }
                    uintptr_t start = (uintptr_t)((uint64_t)sects[s].addr + (uint64_t)slide);
                    size_t count = (size_t)(sects[s].size / sizeof(void *));
                    void **slots = (void **)start;
                    for (size_t idx = 0; idx < count; idx++) {
                        void *cur = slots[idx];
                        if (cur != NULL && ptrauth_strip(cur, ptrauth_key_asia) == stripped_sym) {
                            uintptr_t slot_addr = (uintptr_t)&slots[idx];
                            vm_address_t page_addr = (vm_address_t)(slot_addr & ~(uintptr_t)(vm_page_size - 1));
                            kern_return_t kr = vm_protect(mach_task_self(),
                                                          page_addr,
                                                          vm_page_size,
                                                          FALSE,
                                                          VM_PROT_READ | VM_PROT_WRITE);
                            if (kr != KERN_SUCCESS) {
                                kr = vm_protect(mach_task_self(),
                                                page_addr,
                                                vm_page_size,
                                                FALSE,
                                                VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY);
                            }
                            if (kr == KERN_SUCCESS) {
                                if (is_auth_got) {
                                    slots[idx] = ptrauth_sign_unauthenticated(
                                        raw_repl,
                                        ptrauth_key_asia,
                                        (const void *)slot_addr);
                                } else {
                                    slots[idx] = raw_repl;
                                }
                                (void)vm_protect(mach_task_self(),
                                                 page_addr,
                                                 vm_page_size,
                                                 FALSE,
                                                 VM_PROT_READ);
                            }
                        }
                    }
                }
            }
        }
        lc_ptr += lc->cmdsize;
    }
}

static void rw_install_remote_device_hook(void) {
    rw_rebind_main_exe_symbol(
        "remote_device_browse_present",
        (void *)&hook_remote_device_browse_present,
        (void **)&g_orig_remote_device_browse_present);
}

/* ---- lockdownd ActivationState shim ---- */
typedef CFStringRef (*rw_mae_state_fn_t)(CFErrorRef *err);
static rw_mae_state_fn_t g_orig_mae_get_activation_state = NULL;

static CFStringRef hook_MAEGetActivationStateWithError(CFErrorRef *err) {
    CFStringRef orig = NULL;
    if (g_orig_mae_get_activation_state != NULL) {
        orig = g_orig_mae_get_activation_state(err);
    }
    if (orig != NULL && CFStringCompare(orig, CFSTR("Unactivated"), 0) != kCFCompareEqualTo) {
        return orig;
    }
    if (orig != NULL) {
        CFRelease(orig);
    }
    if (err != NULL && *err != NULL) {
        CFRelease(*err);
        *err = NULL;
    }
    return CFStringCreateWithCString(kCFAllocatorDefault, "Activated", kCFStringEncodingUTF8);
}

/* ---- amfid Developer Mode SEP/kext shims ---- */
static uint32_t hook_AMFIGetSecurityBootMode(uint32_t *out_mode) {
    if (out_mode != NULL) {
        *out_mode = 2u;
    }
    return 0u;
}

static uint32_t hook_AMFIGetSecurityBootModeArmed(uint32_t *out_armed) {
    if (out_armed != NULL) {
        *out_armed = rw_ld_devmode_enabled() ? 1u : 0u;
    }
    return 0u;
}

static uint32_t hook_AMFIArmSecurityBootMode(uint32_t mode) {
    if (mode == 0u) {
        int fd = open(RW_LD_DEVMODE_OFF_PATH, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        if (fd >= 0) {
            (void)fchmod(fd, 0644);
            close(fd);
        }
    } else {
        (void)unlink(RW_LD_DEVMODE_OFF_PATH);
    }
    (void)notify_post("security.mac.amfi.developer_mode_status.changed");
    return 0u;
}

static uint32_t hook_AMFICompleteSecurityBootMode(uint32_t mode) {
    (void)mode;
    return 0u;
}

static uint32_t hook_AMFIDeveloperModeCommit(uint32_t state) {
    (void)state;
    return 0u;
}

/* ---- mobile_storage_proxy Personalized DeveloperDiskImage shims ---- */
static void rw_ddi_ensure_state_dir(void) {
    (void)mkdir("/private/var/hakios", 0755);
    (void)mkdir(RW_DDI_STATE_DIR, 0755);
    (void)chmod(RW_DDI_STATE_DIR, 0755);
}

static bool rw_ddi_write_file_atomic(const char *path, const uint8_t *buf, size_t len) {
    rw_ddi_ensure_state_dir();
    char tmp[256];
    int n = snprintf(tmp, sizeof(tmp), "%s.tmp.%d", path, (int)getpid());
    if (n <= 0 || (size_t)n >= sizeof(tmp)) {
        return false;
    }
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        return false;
    }
    size_t off = 0;
    while (off < len) {
        ssize_t w = write(fd, buf + off, len - off);
        if (w < 0) {
            if (errno == EINTR) continue;
            close(fd);
            unlink(tmp);
            return false;
        }
        off += (size_t)w;
    }
    (void)fchmod(fd, 0644);
    (void)fsync(fd);
    if (close(fd) != 0) {
        unlink(tmp);
        return false;
    }
    if (rename(tmp, path) != 0) {
        unlink(tmp);
        return false;
    }
    return true;
}

static NSData *rw_ddi_read_or_create_nonce(void) {
    uint8_t buf[48];
    int fd = open(RW_DDI_NONCE_PATH, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        ssize_t r = read(fd, buf, sizeof(buf));
        close(fd);
        if (r == (ssize_t)sizeof(buf)) {
            return [NSData dataWithBytes:buf length:sizeof(buf)];
        }
    }
    arc4random_buf(buf, sizeof(buf));
    (void)rw_ddi_write_file_atomic(RW_DDI_NONCE_PATH, buf, sizeof(buf));
    return [NSData dataWithBytes:buf length:sizeof(buf)];
}

static int rw_ddi_spawn_mounter(const char *cmd, const char *arg1) {
    char *const clean_env[] = {
        "PATH=/var/jb/usr/bin:/var/jb/bin:/usr/bin:/bin:/usr/sbin:/sbin",
        NULL,
    };
    char *argv_mount[4] = { (char *)RW_DDI_MOUNTER_BIN, (char *)cmd, (char *)arg1, NULL };
    char *argv_unmount[3] = { (char *)RW_DDI_MOUNTER_BIN, (char *)cmd, NULL };
    pid_t pid = -1;
    int rc = posix_spawn(&pid, RW_DDI_MOUNTER_BIN, NULL, NULL,
                         arg1 != NULL ? argv_mount : argv_unmount,
                         clean_env);
    if (rc != 0 || pid <= 0) {
        return rc != 0 ? rc : -1;
    }
    int status = 0;
    while (waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) {
            return errno;
        }
    }
    if (WIFEXITED(status)) {
        return WEXITSTATUS(status);
    }
    return -1;
}

static bool hook_MobileStorageCopyDeveloperModeStatusWithError(CFDictionaryRef opts, CFErrorRef *err) {
    (void)opts;
    if (err != NULL) {
        *err = NULL;
    }
    return rw_ld_devmode_enabled();
}

static CFDataRef hook_MobileStorageCopyNonce(CFDictionaryRef opts, CFErrorRef *err) {
    (void)opts;
    if (err != NULL) {
        *err = NULL;
    }
    NSData *d = rw_ddi_read_or_create_nonce();
    return CFDataCreate(kCFAllocatorDefault, (const UInt8 *)d.bytes, (CFIndex)d.length);
}

static bool hook_MobileStorageRollNonce(CFDictionaryRef opts, CFErrorRef *err) {
    (void)opts;
    if (err != NULL) {
        *err = NULL;
    }
    uint8_t buf[48];
    arc4random_buf(buf, sizeof(buf));
    return rw_ddi_write_file_atomic(RW_DDI_NONCE_PATH, buf, sizeof(buf));
}

static CFDictionaryRef hook_MobileStorageCopyPersonalizationIdentifiersWithError(CFDictionaryRef opts, CFErrorRef *err) {
    (void)opts;
    if (err != NULL) {
        *err = NULL;
    }
    NSDictionary *ids = @{
        @"BoardId": @(RW_LD_BOARD_ID_VALUE),
        @"ChipID": @(RW_LD_CHIP_ID_VALUE),
        @"UniqueChipID": @(rw_ld_read_dt_ecid()),
        @"SecurityDomain": @(RW_LD_SEC_DOMAIN_VALUE),
        @"CertificateProductionStatus": @1,
        @"CertificateSecurityMode": @1,
        @"EffectiveProductionStatusAp": @1,
        @"EffectiveSecurityModeAp": @1,
    };
    return (CFDictionaryRef)CFBridgingRetain(ids);
}

static CFStringRef hook_MobileStorageMountWithError(CFStringRef path, CFDictionaryRef opts, CFErrorRef *err) {
    if (err != NULL) {
        *err = NULL;
    }
    char path_utf8[1024];
    path_utf8[0] = '\0';
    if (path == NULL || !CFStringGetCString(path, path_utf8, (CFIndex)sizeof(path_utf8), kCFStringEncodingUTF8) || path_utf8[0] == '\0') {
        if (err != NULL) {
            *err = (CFErrorRef)CFBridgingRetain(rw_osstatus_error(RW_LD_ERR_PARAM));
        }
        return NULL;
    }
    if (rw_ddi_spawn_mounter("mount", path_utf8) != 0) {
        if (err != NULL) {
            *err = (CFErrorRef)CFBridgingRetain(rw_osstatus_error(RW_LD_ERR_INTERNAL));
        }
        return NULL;
    }

    uint8_t sig_buf[48];
    NSData *sig_data = nil;
    if (opts != NULL) {
        NSDictionary *nd = (__bridge NSDictionary *)opts;
        id cand = nd[@"ImageSignature"];
        if ([cand isKindOfClass:[NSData class]] && [(NSData *)cand length] > 0) {
            sig_data = (NSData *)cand;
        }
    }
    if (sig_data != nil) {
        (void)rw_ddi_write_file_atomic(RW_DDI_SIG_PATH, (const uint8_t *)sig_data.bytes, (size_t)sig_data.length);
    } else {
        memset(sig_buf, 0, sizeof(sig_buf));
        typedef unsigned char *(*cc_sha384_fn_t)(const void *, uint32_t, unsigned char *);
        cc_sha384_fn_t cc_sha384 = (cc_sha384_fn_t)dlsym(RTLD_DEFAULT, "CC_SHA384");
        if (cc_sha384 != NULL) {
            (void)cc_sha384(path_utf8, (uint32_t)strlen(path_utf8), sig_buf);
        } else {
            size_t plen = strlen(path_utf8);
            for (size_t i = 0; i < sizeof(sig_buf); i++) {
                sig_buf[i] = (uint8_t)(path_utf8[i % plen] ^ (uint8_t)(0xA5u + i));
            }
        }
        (void)rw_ddi_write_file_atomic(RW_DDI_SIG_PATH, sig_buf, sizeof(sig_buf));
    }
    (void)notify_post("com.apple.mobile.storage_mounted");
    (void)notify_post("com.apple.mobile.disk_image_mounted");
    return CFStringCreateWithCString(kCFAllocatorDefault, "/System/Developer", kCFStringEncodingUTF8);
}

static CFArrayRef hook_MobileStorageCopyDevicesWithError(CFDictionaryRef opts, CFErrorRef *err) {
    (void)opts;
    if (err != NULL) {
        *err = NULL;
    }
    NSData *sig = [NSData dataWithContentsOfFile:@RW_DDI_SIG_PATH];
    bool marker_ok = (access(RW_DDI_MOUNT_MARKER, F_OK) == 0) || (access(RW_DDI_FALLBACK_MARKER, F_OK) == 0);
    if (sig == nil || sig.length == 0 || !marker_ok) {
        return (CFArrayRef)CFBridgingRetain(@[]);
    }
    NSDictionary *pers = @{
        @"DeviceType": @"DiskImage",
        @"DiskImageType": @"Personalized",
        @"PersonalizedImageType": @"DeveloperDiskImage",
        @"IsMounted": @YES,
        @"IsReadOnly": @YES,
        @"MountPath": @"/System/Developer",
        @"ImageSignature": sig,
    };
    NSDictionary *legacy = @{
        @"DeviceType": @"DiskImage",
        @"DiskImageType": @"Developer",
        @"IsMounted": @YES,
        @"IsReadOnly": @YES,
        @"MountPath": @"/System/Developer",
        @"ImageSignature": sig,
    };
    return (CFArrayRef)CFBridgingRetain(@[pers, legacy]);
}

static bool hook_MobileStorageUnmountWithError(CFStringRef path, CFDictionaryRef opts, CFErrorRef *err) {
    (void)path;
    (void)opts;
    if (err != NULL) {
        *err = NULL;
    }
    int rc = rw_ddi_spawn_mounter("unmount", NULL);
    (void)unlink(RW_DDI_SIG_PATH);
    (void)notify_post("com.apple.mobile.storage_unmounted");
    return rc == 0;
}

static CFTypeRef hook_MGCopyAnswer(CFStringRef key, CFDictionaryRef options) {
    if (key == NULL) {
        return MGCopyAnswer(key, options);
    }

    enum rw_ld_proc_role role = rw_ld_active_role();
    if (role == RW_LD_ROLE_NONE || role == RW_LD_ROLE_AMFID) {
        return MGCopyAnswer(key, options);
    }

    char buf[256];
    const char *key_utf8 = CFStringGetCStringPtr(key, kCFStringEncodingUTF8);
    if (key_utf8 == NULL) {
        if (CFStringGetCString(key, buf, (CFIndex)sizeof(buf), kCFStringEncodingUTF8)) {
            key_utf8 = buf;
        }
    }

    bool mg_passthrough = rw_ld_check_flag_file(RW_LD_MG_PASSTHROUGH_PATH);
    bool keep_8015 = (access(RW_LD_KEEP_8015_UDID_PATH, F_OK) == 0);
    int32_t s32_val = 0;
    enum rw_ld_mg_action act = rw_ld_effective_mg_action_ex(key_utf8, false, mg_passthrough, keep_8015, &s32_val);

    switch (act) {
    case RW_LD_MG_RETURN_NULL:
        return NULL;
    case RW_LD_MG_CHIP_ID:
    case RW_LD_MG_BOARD_ID:
    case RW_LD_MG_SEC_DOMAIN:
        return CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &s32_val);
    case RW_LD_MG_REWRITE_UDID: {
        CFTypeRef orig = MGCopyAnswer(key, options);
        if (orig != NULL && CFGetTypeID(orig) == CFStringGetTypeID()) {
            char orig_buf[96];
            char new_buf[96];
            if (CFStringGetCString((CFStringRef)orig, orig_buf, (CFIndex)sizeof(orig_buf), kCFStringEncodingUTF8) &&
                rw_ld_rewrite_canonical_udid(orig_buf, keep_8015, new_buf, sizeof(new_buf))) {
                CFRelease(orig);
                return CFStringCreateWithCString(kCFAllocatorDefault, new_buf, kCFStringEncodingUTF8);
            }
        }
        return orig;
    }
    case RW_LD_MG_PASSTHROUGH:
    default:
        return MGCopyAnswer(key, options);
    }
}

static int hook_sysctlbyname(const char *name, void *oldp, size_t *oldlenp, void *newp, size_t newlen) {
    if (rw_ld_active_role() != RW_LD_ROLE_NONE) {
        int out_errno = 0;
        if (rw_ld_handle_devmode_sysctl(name, oldp, oldlenp, newp, newlen, rw_ld_devmode_enabled(), &out_errno)) {
            if (out_errno != 0) {
                errno = out_errno;
                return -1;
            }
            return 0;
        }
    }
    return sysctlbyname(name, oldp, oldlenp, newp, newlen);
}

static int hook_getsockopt(int sockfd, int level, int optname, void *optval, socklen_t *optlen) {
    if (level == IPPROTO_TCP && optname == 0x204 &&
        optval != NULL && optlen != NULL && *optlen >= (socklen_t)sizeof(int) &&
        rw_ld_active_for_lockdownd() && rw_ld_check_flag_file(RW_LD_LOOPBACK_SELFTEST_PATH)) {
        *(int *)optval = 0;
        *optlen = (socklen_t)sizeof(int);
        return 0;
    }
    return getsockopt(sockfd, level, optname, optval, optlen);
}

extern kern_return_t bootstrap_look_up(mach_port_t bp, const char *service_name, mach_port_t *sp);

static kern_return_t hook_bootstrap_look_up(mach_port_t bp, const char *service_name, mach_port_t *sp) {
    if (service_name != NULL && strncmp(service_name, "com.apple.fairplayd", 19) == 0 &&
        rw_ld_active_for_lockdownd()) {
        if (sp != NULL) {
            *sp = MACH_PORT_NULL;
        }
        return 1102; /* BOOTSTRAP_UNKNOWN_SERVICE: avoid permanent mach_msg hang on missing fairplayd */
    }
    return bootstrap_look_up(bp, service_name, sp);
}

DYLD_INTERPOSE(hook_bootstrap_look_up, bootstrap_look_up)
DYLD_INTERPOSE(hook_MGCopyAnswer, MGCopyAnswer)
DYLD_INTERPOSE(hook_sysctlbyname, sysctlbyname)
DYLD_INTERPOSE(hook_getsockopt, getsockopt)

__attribute__((constructor))
static void rw_lockdown26_init(void) {
    enum rw_ld_proc_role role = rw_ld_active_role();
    if (role == RW_LD_ROLE_NONE) {
        return;
    }

    @autoreleasepool {
        switch (role) {
        case RW_LD_ROLE_LOCKDOWND:
            rw_install_cu_pairing_hooks();
            rw_ct_try_install_hooks();
            if (!g_ct_swizzled) {
                g_dyld_replaying = 1;
                _dyld_register_func_for_add_image(rw_ct_image_added_cb);
                g_dyld_replaying = 0;
                rw_ct_try_install_hooks();
            }
            rw_install_remote_device_hook();
            rw_rebind_main_exe_symbol(
                "MAEGetActivationStateWithError",
                (void *)&hook_MAEGetActivationStateWithError,
                (void **)&g_orig_mae_get_activation_state);
            break;
        case RW_LD_ROLE_REMOTEPAIRING:
            rw_install_cu_pairing_hooks();
            break;
        case RW_LD_ROLE_AMFID:
            rw_rebind_main_exe_symbol("AMFIGetSecurityBootMode", (void *)&hook_AMFIGetSecurityBootMode, NULL);
            rw_rebind_main_exe_symbol("AMFIGetSecurityBootModeArmed", (void *)&hook_AMFIGetSecurityBootModeArmed, NULL);
            rw_rebind_main_exe_symbol("AMFIArmSecurityBootMode", (void *)&hook_AMFIArmSecurityBootMode, NULL);
            rw_rebind_main_exe_symbol("AMFICompleteSecurityBootMode", (void *)&hook_AMFICompleteSecurityBootMode, NULL);
            rw_rebind_main_exe_symbol("AMFIDeveloperModeCommit", (void *)&hook_AMFIDeveloperModeCommit, NULL);
            break;
        case RW_LD_ROLE_STORAGE_PROXY:
            rw_rebind_main_exe_symbol("MobileStorageCopyDeveloperModeStatusWithError", (void *)&hook_MobileStorageCopyDeveloperModeStatusWithError, NULL);
            rw_rebind_main_exe_symbol("MobileStorageCopyCryptexNonceWithError", (void *)&hook_MobileStorageCopyNonce, NULL);
            rw_rebind_main_exe_symbol("MobileStorageCopyPersonalizationNonceWithError", (void *)&hook_MobileStorageCopyNonce, NULL);
            rw_rebind_main_exe_symbol("MobileStorageRollCryptexNonceWithError", (void *)&hook_MobileStorageRollNonce, NULL);
            rw_rebind_main_exe_symbol("MobileStorageRollPersonalizationNonceWithError", (void *)&hook_MobileStorageRollNonce, NULL);
            rw_rebind_main_exe_symbol("MobileStorageCopyPersonalizationIdentifiersWithError", (void *)&hook_MobileStorageCopyPersonalizationIdentifiersWithError, NULL);
            rw_rebind_main_exe_symbol("MobileStorageMountWithError", (void *)&hook_MobileStorageMountWithError, NULL);
            rw_rebind_main_exe_symbol("MobileStorageCopyDevicesWithError", (void *)&hook_MobileStorageCopyDevicesWithError, NULL);
            rw_rebind_main_exe_symbol("MobileStorageUnmountWithError", (void *)&hook_MobileStorageUnmountWithError, NULL);
            break;
        case RW_LD_ROLE_REMOTED:
        case RW_LD_ROLE_NONE:
        default:
            break;
        }
    }
}
