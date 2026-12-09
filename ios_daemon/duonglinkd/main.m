/*
 * duonglinkd v1.0.1 — Pure USB-Cable On-Device VSync Aim (0x06) + Multi-Touch IOHIDEvent (0x04)
 * Dành riêng cho iPhone 11 iOS 16.1.1 (Dopamine roothide) kết nối thuần cáp sạc USB (usbmux :19876).
 *
 * Bản chốt hạ tối giản:
 *   - Đã loại bỏ hoàn toàn: luồng quay H.264 (:19878), CoreVideo/CoreMedia/VideoToolbox,
 *     kênh UDP (:19877), và ghi log đĩa định kỳ mỗi 2 giây -> cực nhẹ, 0% nhiễu Wi-Fi/CPU.
 *   - Cả 3 luồng (TCP nhận cáp USB, CADisplayLink VSync, aim_vsync_thread) đều chạy ở
 *     QOS_CLASS_USER_INTERACTIVE (PRIO -20).
 *   - Khóa pha giữa khung 60 Hz (+4.0 ms & +12.33 ms), co-flush delta khi bấm nút combat,
 *     đổi ngón đón đầu trong khoảng nghỉ 8.33 ms, và chặn cứng tối đa 5 ngón trên iPhone 11.
 */

#import <Foundation/Foundation.h>
#import <objc/message.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <pthread/qos.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#define DUONGLINK_TCP_PORT 19876
#define MAX_CONTACTS 16
#define MAX_PAYLOAD 16384

typedef void *IOHIDEventRef;
typedef void *IOHIDEventSystemClientRef;

typedef IOHIDEventSystemClientRef (*fn_IOHIDEventSystemClientCreate)(CFAllocatorRef);
typedef IOHIDEventRef (*fn_IOHIDEventCreateDigitizerEvent)(
    CFAllocatorRef allocator, uint64_t timeStamp, uint32_t transducer,
    uint32_t index, uint32_t identity, uint32_t eventMask, uint32_t buttonMask,
    double x, double y, double z, double tipPressure, double twist,
    Boolean range, Boolean touch, uint32_t options);
typedef IOHIDEventRef (*fn_IOHIDEventCreateDigitizerFingerEvent)(
    CFAllocatorRef allocator, uint64_t timeStamp, uint32_t index,
    uint32_t identity, uint32_t eventMask, double x, double y, double z,
    double tipPressure, double twist, Boolean range, Boolean touch,
    uint32_t options);
typedef void (*fn_IOHIDEventAppendEvent)(IOHIDEventRef parent, IOHIDEventRef child, uint32_t options);
typedef void (*fn_IOHIDEventSetIntegerValue)(IOHIDEventRef event, uint32_t field, CFIndex value);
typedef void (*fn_IOHIDEventSetFloatValue)(IOHIDEventRef event, uint32_t field, double value);
typedef void (*fn_IOHIDEventSetSenderID)(IOHIDEventRef event, uint64_t senderID);
typedef void (*fn_IOHIDEventSystemClientDispatchEvent)(IOHIDEventSystemClientRef client, IOHIDEventRef event);

static fn_IOHIDEventSystemClientCreate p_ClientCreate = NULL;
static fn_IOHIDEventCreateDigitizerEvent p_CreateDigitizer = NULL;
static fn_IOHIDEventCreateDigitizerFingerEvent p_CreateFinger = NULL;
static fn_IOHIDEventAppendEvent p_AppendEvent = NULL;
static fn_IOHIDEventSetIntegerValue p_SetIntValue = NULL;
static fn_IOHIDEventSetFloatValue p_SetFloatValue = NULL;
static fn_IOHIDEventSetSenderID p_SetSenderID = NULL;
static fn_IOHIDEventSystemClientDispatchEvent p_DispatchEvent = NULL;

static IOHIDEventSystemClientRef g_hid_client = NULL;
static volatile sig_atomic_t g_running = 1;
static mach_timebase_info_data_t g_timebase = {1, 1};

// Hằng số IOHIDDigitizer chuẩn của Apple IOKit (đã xác minh ổn định trên iPhone 11 iOS 16.1.1)
static const uint32_t kTransducerHand = 3;
static const uint32_t kEventMaskRange = (1u << 0);
static const uint32_t kEventMaskTouch = (1u << 1);
static const uint32_t kEventMaskPosition = (1u << 2);
static const uint32_t kFieldMajorRadius = 0x000B0014;
static const uint32_t kFieldMinorRadius = 0x000B0015;
static const uint32_t kFieldIsDisplayIntegrated = 0x000B0019;
static const uint64_t kDuongLinkSenderID = 0x8000000817319372ULL;

static const uint8_t kAimCidPool[4] = {2, 11, 12, 13};

static inline int is_aim_cid(uint8_t cid) {
    return (cid == 2 || cid == 11 || cid == 12 || cid == 13);
}

typedef struct {
    uint8_t active;
    uint8_t contact_id;
    double x;
    double y;
} TrackedContact;

static TrackedContact g_contacts[MAX_CONTACTS];
static pthread_mutex_t g_touch_lock = PTHREAD_MUTEX_INITIALIZER;

typedef struct {
    int enabled;
    int active;
    uint8_t session_id;
    uint8_t orientation; // 0=portrait, 1=landscape_left, 2=landscape_right
    int vsync_120hz;
    int directional_recenter;
    int invert_y;
    double sens_x;
    double sens_y;
    double anchor_x;
    double anchor_y;
    double box_min_x;
    double box_max_x;
    double box_min_y;
    double box_max_y;
    double move_min_x;
    double move_max_x;
    double move_min_y;
    double move_max_y;
    double recenter_nudge;
    double vsync_phase_ms;

    double aim_x;
    double aim_y;
    uint8_t cid_idx;

    int has_cum;
    int32_t last_cum_dx;
    int32_t last_cum_dy;
    int32_t pending_dx;
    int32_t pending_dy;

    uint64_t last_move_ticks;
    uint64_t last_btn_ticks;
    int post_recenter_nudge_ticks;
} OnDeviceAimState;

static OnDeviceAimState g_aim;

// Mốc VSync phần cứng từ CADisplayLink
static volatile uint64_t g_last_vsync_ticks = 0;
static volatile uint64_t g_next_refresh_ticks = 0;
static volatile int g_mach_rt_ok = 0;
typedef double (*fn_CACurrentMediaTime)(void);
static fn_CACurrentMediaTime p_CACurrentMediaTime = NULL;
static volatile uint32_t g_vsync_callbacks = 0;

// Thống kê nhẹ gửi về gói pong (0x05) cho chẩn đoán Windows
static uint32_t g_ping_max_us = 0;
static uint32_t g_ping_coalesced = 0;

static inline double ticks_to_ms(uint64_t dt) {
    return ((double)dt * (double)g_timebase.numer / (double)g_timebase.denom) / 1e6;
}

static inline uint64_t ns_to_ticks(double ns) {
    return (uint64_t)(ns * (double)g_timebase.denom / (double)g_timebase.numer);
}

static inline double clamp01(double v) {
    if (v < 0.0) return 0.0;
    if (v > 1.0) return 1.0;
    return v;
}

static inline void map_orientation_pt(double x, double y, uint8_t orient, double *out_nx, double *out_ny) {
    double cx = clamp01(x);
    double cy = clamp01(y);
    if (orient == 1) { // landscape_left (Free Fire)
        *out_nx = 1.0 - cy;
        *out_ny = cx;
    } else if (orient == 2) { // landscape_right
        *out_nx = cy;
        *out_ny = 1.0 - cx;
    } else {
        *out_nx = cx;
        *out_ny = cy;
    }
}

static void on_signal(int sig) {
    (void)sig;
    g_running = 0;
}

static int load_iokit_symbols(void) {
    void *h = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_LAZY);
    if (!h) {
        fprintf(stderr, "[duonglinkd v1.0.2] Không nạp được IOKit.framework\n");
        return -1;
    }
    p_ClientCreate = (fn_IOHIDEventSystemClientCreate)dlsym(h, "IOHIDEventSystemClientCreate");
    p_CreateDigitizer = (fn_IOHIDEventCreateDigitizerEvent)dlsym(h, "IOHIDEventCreateDigitizerEvent");
    p_CreateFinger = (fn_IOHIDEventCreateDigitizerFingerEvent)dlsym(h, "IOHIDEventCreateDigitizerFingerEvent");
    p_AppendEvent = (fn_IOHIDEventAppendEvent)dlsym(h, "IOHIDEventAppendEvent");
    p_SetIntValue = (fn_IOHIDEventSetIntegerValue)dlsym(h, "IOHIDEventSetIntegerValue");
    p_SetFloatValue = (fn_IOHIDEventSetFloatValue)dlsym(h, "IOHIDEventSetFloatValue");
    p_SetSenderID = (fn_IOHIDEventSetSenderID)dlsym(h, "IOHIDEventSetSenderID");
    p_DispatchEvent = (fn_IOHIDEventSystemClientDispatchEvent)dlsym(h, "IOHIDEventSystemClientDispatchEvent");

    if (!p_ClientCreate || !p_CreateDigitizer || !p_CreateFinger || !p_AppendEvent || !p_DispatchEvent) {
        fprintf(stderr, "[duonglinkd v1.0.2] Thiếu symbol IOHIDEvent trong IOKit\n");
        return -1;
    }
    g_hid_client = p_ClientCreate(kCFAllocatorDefault);
    if (!g_hid_client) {
        fprintf(stderr, "[duonglinkd v1.0.2] IOHIDEventSystemClientCreate trả về NULL (kiểm tra entitlements)\n");
        return -1;
    }
    return 0;
}

static void dispatch_release_all_locked(void) {
    if (!g_hid_client) return;

    int any = 0;
    for (int i = 0; i < MAX_CONTACTS; i++) {
        if (g_contacts[i].active) {
            any = 1;
            break;
        }
    }
    g_aim.active = 0;
    g_aim.pending_dx = 0;
    g_aim.pending_dy = 0;
    g_aim.has_cum = 0;
    if (!any) return;

    uint64_t ts = mach_absolute_time();
    IOHIDEventRef parent = p_CreateDigitizer(
        kCFAllocatorDefault, ts, kTransducerHand, 0, 0,
        kEventMaskRange | kEventMaskTouch, 0,
        0.0, 0.0, 0.0, 0.0, 0.0, false, false, 0);
    if (!parent) return;

    if (p_SetIntValue) p_SetIntValue(parent, kFieldIsDisplayIntegrated, 1);
    if (p_SetSenderID) p_SetSenderID(parent, kDuongLinkSenderID);

    for (int i = 0; i < MAX_CONTACTS; i++) {
        if (!g_contacts[i].active) continue;
        IOHIDEventRef child = p_CreateFinger(
            kCFAllocatorDefault, ts, g_contacts[i].contact_id, g_contacts[i].contact_id,
            kEventMaskRange | kEventMaskTouch,
            g_contacts[i].x, g_contacts[i].y, 0.0, 0.0, 0.0,
            false, false, 0);
        if (child) {
            p_AppendEvent(parent, child, 0);
            CFRelease(child);
        }
        g_contacts[i].active = 0;
    }

    p_DispatchEvent(g_hid_client, parent);
    CFRelease(parent);
}

static void dispatch_release_all(void) {
    pthread_mutex_lock(&g_touch_lock);
    dispatch_release_all_locked();
    pthread_mutex_unlock(&g_touch_lock);
}

static void dispatch_unified_snapshot_locked(uint8_t down_cid, uint8_t up_cid, double up_nx, double up_ny) {
    if (!g_hid_client) return;

    uint64_t t0 = mach_absolute_time();
    uint64_t ts = t0;
    Boolean any_touch = false;
    uint32_t parent_mask = 0;
    int child_count = 0;

    for (int i = 0; i < MAX_CONTACTS; i++) {
        if (!g_contacts[i].active) continue;
        any_touch = true;
        child_count++;
        if ((uint8_t)i == down_cid) {
            parent_mask |= (kEventMaskRange | kEventMaskTouch | kEventMaskPosition);
        } else {
            parent_mask |= kEventMaskPosition;
        }
    }
    if (up_cid != 0) {
        child_count++;
        parent_mask |= (kEventMaskRange | kEventMaskTouch | kEventMaskPosition);
    }
    if (child_count == 0) return;
    if (parent_mask == 0) parent_mask = kEventMaskPosition;

    IOHIDEventRef parent = p_CreateDigitizer(
        kCFAllocatorDefault, ts, kTransducerHand, 0, 0,
        parent_mask, 0, 0.0, 0.0, 0.0, 0.0, 0.0,
        any_touch, any_touch, 0);
    if (!parent) return;

    if (p_SetIntValue) p_SetIntValue(parent, kFieldIsDisplayIntegrated, 1);
    if (p_SetSenderID) p_SetSenderID(parent, kDuongLinkSenderID);

    for (int i = 0; i < MAX_CONTACTS; i++) {
        if (!g_contacts[i].active) continue;
        uint8_t cid = g_contacts[i].contact_id;
        uint32_t mask = (cid == down_cid)
            ? (kEventMaskRange | kEventMaskTouch | kEventMaskPosition)
            : kEventMaskPosition;
        IOHIDEventRef child = p_CreateFinger(
            kCFAllocatorDefault, ts, cid, cid, mask,
            g_contacts[i].x, g_contacts[i].y, 0.0, 1.0, 0.0,
            true, true, 0);
        if (child) {
            if (p_SetFloatValue) {
                p_SetFloatValue(child, kFieldMajorRadius, 5.0);
                p_SetFloatValue(child, kFieldMinorRadius, 5.0);
            }
            p_AppendEvent(parent, child, 0);
            CFRelease(child);
        }
    }

    if (up_cid != 0) {
        IOHIDEventRef child = p_CreateFinger(
            kCFAllocatorDefault, ts, up_cid, up_cid,
            (kEventMaskRange | kEventMaskTouch | kEventMaskPosition),
            up_nx, up_ny, 0.0, 0.0, 0.0,
            false, false, 0);
        if (child) {
            if (p_SetFloatValue) {
                p_SetFloatValue(child, kFieldMajorRadius, 0.0);
                p_SetFloatValue(child, kFieldMinorRadius, 0.0);
            }
            p_AppendEvent(parent, child, 0);
            CFRelease(child);
        }
    }

    p_DispatchEvent(g_hid_client, parent);
    CFRelease(parent);

    double dms = ticks_to_ms(mach_absolute_time() - t0);
    uint32_t dus = (uint32_t)(dms * 1000.0);
    if (dus > g_ping_max_us) g_ping_max_us = dus;
}

static int is_pure_move_payload(const uint8_t *buf, size_t len) {
    if (len < 4) return 0;
    if (buf[0] != 0x04) return 0;
    if ((buf[1] & 0x01) != 0) return 0;
    uint8_t count = buf[2];
    if (count == 0 || count > MAX_CONTACTS || len < (size_t)(4 + count * 8)) return 0;
    for (uint8_t i = 0; i < count; i++) {
        const uint8_t *c = buf + 4 + i * 8;
        if (c[1] != 2) return 0;
    }
    return 1;
}

static void dispatch_report(const uint8_t *buf, size_t len) {
    if (len < 4 || buf[0] != 0x04) return;
    uint8_t flags = buf[1];
    uint8_t count = buf[2];

    pthread_mutex_lock(&g_touch_lock);

    if ((flags & 0x01) != 0) {
        g_aim.enabled = 0;
        dispatch_release_all_locked();
        pthread_mutex_unlock(&g_touch_lock);
        return;
    }
    if (count == 0 || len < (size_t)(4 + count * 8)) {
        pthread_mutex_unlock(&g_touch_lock);
        return;
    }
    if (count > MAX_CONTACTS) count = MAX_CONTACTS;

    uint64_t t0 = mach_absolute_time();
    uint64_t ts = t0;
    Boolean any_touch = false;
    uint32_t parent_mask = 0;
    int on_device_aim = g_aim.enabled;
    int include_aim = (on_device_aim && g_aim.active);
    uint8_t aim_cid = kAimCidPool[g_aim.cid_idx & 3];

    for (uint8_t i = 0; i < count; i++) {
        const uint8_t *c = buf + 4 + i * 8;
        uint8_t cid = c[0];
        if (on_device_aim && is_aim_cid(cid)) continue;
        uint8_t phase = c[1];
        uint8_t tip = c[2];
        if (tip && (phase == 1 || phase == 2)) any_touch = true;
        if (phase == 1 || phase == 3 || phase == 4) parent_mask |= (kEventMaskRange | kEventMaskTouch);
        if (phase == 2) parent_mask |= kEventMaskPosition;
        g_aim.last_btn_ticks = t0;
    }
    if (include_aim && aim_cid < MAX_CONTACTS && g_contacts[aim_cid].active) {
        any_touch = true;
        parent_mask |= kEventMaskPosition;
    }
    if (parent_mask == 0) parent_mask = kEventMaskPosition;

    IOHIDEventRef parent = p_CreateDigitizer(
        kCFAllocatorDefault, ts, kTransducerHand, 0, 0,
        parent_mask, 0, 0.0, 0.0, 0.0, 0.0, 0.0,
        any_touch, any_touch, 0);
    if (!parent) {
        pthread_mutex_unlock(&g_touch_lock);
        return;
    }

    if (p_SetIntValue) p_SetIntValue(parent, kFieldIsDisplayIntegrated, 1);
    if (p_SetSenderID) p_SetSenderID(parent, kDuongLinkSenderID);

    int appended = 0;
    int active_btn_budget = include_aim ? 4 : 5;
    int active_btn_used = 0;
    for (uint8_t i = 0; i < count; i++) {
        const uint8_t *c = buf + 4 + i * 8;
        uint8_t cid = c[0];
        if (on_device_aim && is_aim_cid(cid)) continue;
        uint8_t phase = c[1];
        uint8_t tip = c[2];
        uint16_t x_u16 = (uint16_t)c[4] | ((uint16_t)c[5] << 8);
        uint16_t y_u16 = (uint16_t)c[6] | ((uint16_t)c[7] << 8);
        double nx = (double)x_u16 / 65535.0;
        double ny = (double)y_u16 / 65535.0;

        Boolean in_contact = (tip != 0 && (phase == 1 || phase == 2));
        if (in_contact) {
            if (active_btn_used >= active_btn_budget && cid >= 4) {
                // Chặn cứng tối đa 5 ngón trên iPhone 11 (4 nút + 1 ngón aim)
                if (cid < MAX_CONTACTS && g_contacts[cid].active) {
                    in_contact = false;
                    phase = 3;
                } else {
                    continue;
                }
            } else {
                active_btn_used++;
            }
        }
        uint32_t mask = (phase == 2)
            ? kEventMaskPosition
            : (kEventMaskRange | kEventMaskTouch | kEventMaskPosition);

        if (cid < MAX_CONTACTS) {
            g_contacts[cid].active = in_contact ? 1 : 0;
            g_contacts[cid].contact_id = cid;
            g_contacts[cid].x = nx;
            g_contacts[cid].y = ny;
        }

        IOHIDEventRef child = p_CreateFinger(
            kCFAllocatorDefault, ts, cid, cid, mask,
            nx, ny, 0.0, in_contact ? 1.0 : 0.0, 0.0,
            in_contact, in_contact, 0);
        if (child) {
            if (p_SetFloatValue) {
                double radius = in_contact ? 5.0 : 0.0;
                p_SetFloatValue(child, kFieldMajorRadius, radius);
                p_SetFloatValue(child, kFieldMinorRadius, radius);
            }
            p_AppendEvent(parent, child, 0);
            CFRelease(child);
            appended++;
        }
    }

    // Co-flush delta rê tâm thực sự ngay trong gói nút combat để tránh 0-pixel stall
    if (include_aim && aim_cid < MAX_CONTACTS && g_contacts[aim_cid].active) {
        if (g_aim.pending_dx != 0 || g_aim.pending_dy != 0) {
            double cdx = (double)g_aim.pending_dx * g_aim.sens_x;
            double cdy = (double)g_aim.pending_dy * g_aim.sens_y * (g_aim.invert_y ? -1.0 : 1.0);
            if (cdx > 0.16) cdx = 0.16; else if (cdx < -0.16) cdx = -0.16;
            if (cdy > 0.16) cdy = 0.16; else if (cdy < -0.16) cdy = -0.16;
            double tx = g_aim.aim_x + cdx;
            double ty = g_aim.aim_y + cdy;
            if (tx >= g_aim.move_min_x && tx <= g_aim.move_max_x &&
                ty >= g_aim.move_min_y && ty <= g_aim.move_max_y) {
                g_aim.pending_dx = 0;
                g_aim.pending_dy = 0;
                g_aim.aim_x = tx;
                g_aim.aim_y = ty;
                g_aim.last_move_ticks = t0;
                double anx = 0.0, any = 0.0;
                map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &anx, &any);
                g_contacts[aim_cid].x = anx;
                g_contacts[aim_cid].y = any;
            }
        }
        IOHIDEventRef child = p_CreateFinger(
            kCFAllocatorDefault, ts, aim_cid, aim_cid, kEventMaskPosition,
            g_contacts[aim_cid].x, g_contacts[aim_cid].y, 0.0, 1.0, 0.0,
            true, true, 0);
        if (child) {
            if (p_SetFloatValue) {
                p_SetFloatValue(child, kFieldMajorRadius, 5.0);
                p_SetFloatValue(child, kFieldMinorRadius, 5.0);
            }
            p_AppendEvent(parent, child, 0);
            CFRelease(child);
            appended++;
        }
    }

    if (appended > 0) {
        p_DispatchEvent(g_hid_client, parent);
        double dms = ticks_to_ms(mach_absolute_time() - t0);
        uint32_t dus = (uint32_t)(dms * 1000.0);
        if (dus > g_ping_max_us) g_ping_max_us = dus;
    }
    CFRelease(parent);
    pthread_mutex_unlock(&g_touch_lock);
}

static inline float read_f32_le(const uint8_t *p) {
    float v = 0.0f;
    memcpy(&v, p, 4);
    return v;
}

static inline int32_t read_i32_le(const uint8_t *p) {
    int32_t v = 0;
    memcpy(&v, p, 4);
    return v;
}

static void lift_ondevice_aim_locked(void) {
    if (!g_aim.active) return;
    uint8_t cid = kAimCidPool[g_aim.cid_idx & 3];
    double ux = g_contacts[cid].x;
    double uy = g_contacts[cid].y;
    g_contacts[cid].active = 0;
    g_aim.active = 0;
    g_aim.cid_idx = (uint8_t)((g_aim.cid_idx + 1) & 3);
    dispatch_unified_snapshot_locked(0, cid, ux, uy);
}

static void handle_ondevice_aim_packet(const uint8_t *buf, size_t len) {
    if (len < 4 || buf[0] != 0x06) return;
    uint8_t sub = buf[1];

    pthread_mutex_lock(&g_touch_lock);

    if (sub == 0x01 && len >= 56) {
        uint8_t orient = buf[2];
        uint8_t flags = buf[3];
        uint8_t new_sid = (uint8_t)((flags >> 4) & 0x0F);
        int enable = (flags & 0x01) != 0;
        int vsync_120 = (flags & 0x02) != 0;
        int dir_recenter = (flags & 0x04) != 0;
        int inv_y = (flags & 0x08) != 0;

        double sens_x = (double)read_f32_le(buf + 4);
        double sens_y = (double)read_f32_le(buf + 8);
        double anchor_x = (double)read_f32_le(buf + 12);
        double anchor_y = (double)read_f32_le(buf + 16);
        double bmin_x = (double)read_f32_le(buf + 20);
        double bmax_x = (double)read_f32_le(buf + 24);
        double bmin_y = (double)read_f32_le(buf + 28);
        double bmax_y = (double)read_f32_le(buf + 32);
        double mmin_x = (double)read_f32_le(buf + 36);
        double mmax_x = (double)read_f32_le(buf + 40);
        double mmin_y = (double)read_f32_le(buf + 44);
        double mmax_y = (double)read_f32_le(buf + 48);
        double nudge = (double)read_f32_le(buf + 52);
        double phase_ms = (len >= 60) ? (double)read_f32_le(buf + 56) : -2.0;
        if (phase_ms < -8.0) phase_ms = -8.0;
        if (phase_ms > 8.0) phase_ms = 8.0;

        int session_changed = (!g_aim.enabled || g_aim.session_id != new_sid);
        if (!enable) {
            lift_ondevice_aim_locked();
            g_aim.enabled = 0;
            g_aim.pending_dx = 0;
            g_aim.pending_dy = 0;
            g_aim.has_cum = 0;
        } else {
            if (session_changed) {
                lift_ondevice_aim_locked();
                g_aim.has_cum = 0;
                g_aim.pending_dx = 0;
                g_aim.pending_dy = 0;
                g_aim.aim_x = anchor_x;
                g_aim.aim_y = anchor_y;
            }
            g_aim.enabled = 1;
            g_aim.session_id = new_sid;
            g_aim.orientation = orient;
            g_aim.vsync_120hz = vsync_120;
            g_aim.directional_recenter = dir_recenter;
            g_aim.invert_y = inv_y;
            g_aim.sens_x = sens_x;
            g_aim.sens_y = sens_y;
            g_aim.anchor_x = anchor_x;
            g_aim.anchor_y = anchor_y;
            g_aim.box_min_x = bmin_x;
            g_aim.box_max_x = bmax_x;
            g_aim.box_min_y = bmin_y;
            g_aim.box_max_y = bmax_y;
            g_aim.move_min_x = mmin_x;
            g_aim.move_max_x = mmax_x;
            g_aim.move_min_y = mmin_y;
            g_aim.move_max_y = mmax_y;
            g_aim.recenter_nudge = nudge;
            g_aim.vsync_phase_ms = phase_ms;
        }
    } else if (sub == 0x02 && len >= 12) {
        if (g_aim.enabled && buf[2] == g_aim.session_id) {
            int32_t cum_dx = read_i32_le(buf + 4);
            int32_t cum_dy = read_i32_le(buf + 8);
            if (!g_aim.has_cum) {
                g_aim.last_cum_dx = cum_dx;
                g_aim.last_cum_dy = cum_dy;
                g_aim.has_cum = 1;
                g_aim.pending_dx += cum_dx;
                g_aim.pending_dy += cum_dy;
            } else {
                int32_t ddx = (int32_t)((uint32_t)cum_dx - (uint32_t)g_aim.last_cum_dx);
                int32_t ddy = (int32_t)((uint32_t)cum_dy - (uint32_t)g_aim.last_cum_dy);
                g_aim.last_cum_dx = cum_dx;
                g_aim.last_cum_dy = cum_dy;
                g_aim.pending_dx += ddx;
                g_aim.pending_dy += ddy;
            }
        }
    } else if (sub == 0x03) {
        // Nhả riêng ngón aim (không chạm vào WASD hay các nút combat đang giữ!)
        lift_ondevice_aim_locked();
        g_aim.enabled = 0;
        g_aim.pending_dx = 0;
        g_aim.pending_dy = 0;
        g_aim.has_cum = 0;
    }

    pthread_mutex_unlock(&g_touch_lock);
}

@interface DLVSyncObserver : NSObject
- (void)onVSync:(id)link;
@end

@implementation DLVSyncObserver
- (void)onVSync:(id)link {
    uint64_t now_ticks = mach_absolute_time();
    g_last_vsync_ticks = now_ticks;
    uint64_t target_ticks = now_ticks + ns_to_ticks(16666667.0);
    if (link && p_CACurrentMediaTime) {
        SEL selTarget = NSSelectorFromString(@"targetTimestamp");
        if ([link respondsToSelector:selTarget]) {
            double (*msgDbl)(id, SEL) = (double (*)(id, SEL))objc_msgSend;
            double tgt = msgDbl(link, selTarget);
            double cur = p_CACurrentMediaTime();
            double dt_sec = tgt - cur;
            if (dt_sec > 0.0005 && dt_sec < 0.040) {
                target_ticks = now_ticks + ns_to_ticks(dt_sec * 1e9);
            }
        }
    }
    g_next_refresh_ticks = target_ticks;
    g_vsync_callbacks++;
}
@end

static void *vsync_observer_thread(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    @autoreleasepool {
        void *qc = dlopen("/System/Library/Frameworks/QuartzCore.framework/QuartzCore", RTLD_LAZY);
        if (qc) p_CACurrentMediaTime = (fn_CACurrentMediaTime)dlsym(qc, "CACurrentMediaTime");
        Class dlClass = NSClassFromString(@"CADisplayLink");
        if (!dlClass) return NULL;
        DLVSyncObserver *obs = [[DLVSyncObserver alloc] init];
        SEL selCreate = NSSelectorFromString(@"displayLinkWithTarget:selector:");
        if (![dlClass respondsToSelector:selCreate]) return NULL;
        id (*msgCreate)(id, SEL, id, SEL) = (id (*)(id, SEL, id, SEL))objc_msgSend;
        id link = msgCreate(dlClass, selCreate, obs, @selector(onVSync:));
        if (!link) return NULL;
        SEL selAdd = NSSelectorFromString(@"addToRunLoop:forMode:");
        void (*msgAdd)(id, SEL, id, id) = (void (*)(id, SEL, id, id))objc_msgSend;
        msgAdd(link, selAdd, [NSRunLoop currentRunLoop], NSRunLoopCommonModes);

        while (g_running) {
            @autoreleasepool {
                [[NSRunLoop currentRunLoop] runMode:NSDefaultRunLoopMode
                                         beforeDate:[NSDate dateWithTimeIntervalSinceNow:0.25]];
            }
        }
        SEL selInv = NSSelectorFromString(@"invalidate");
        if ([link respondsToSelector:selInv]) {
            void (*msgInv)(id, SEL) = (void (*)(id, SEL))objc_msgSend;
            msgInv(link, selInv);
        }
    }
    return NULL;
}

static int has_non_aim_fingers_locked(void) {
    for (int i = 0; i < MAX_CONTACTS; i++) {
        if (g_contacts[i].active && !is_aim_cid((uint8_t)i)) return 1;
    }
    return 0;
}

static void enable_mach_realtime_aim(void) {
    // Nâng luồng rê tâm lên tầng Mach Real-Time (cùng băng ưu tiên CoreAudio)
    // để không bị game Free Fire chiếm CPU khi giao tranh nặng.
    thread_time_constraint_policy_data_t policy;
    policy.period = (uint32_t)ns_to_ticks(8333333.0);      // Chu kỳ 120 Hz (8.333 ms)
    policy.computation = (uint32_t)ns_to_ticks(800000.0);  // Ngân sách 0.8 ms
    policy.constraint = (uint32_t)ns_to_ticks(2000000.0);  // Hạn chót 2.0 ms
    policy.preemptible = 1;
    thread_port_t self_port = mach_thread_self();
    kern_return_t kr = thread_policy_set(
        self_port,
        THREAD_TIME_CONSTRAINT_POLICY,
        (thread_policy_t)&policy,
        THREAD_TIME_CONSTRAINT_POLICY_COUNT
    );
    mach_port_deallocate(mach_task_self(), self_port);
    if (kr == KERN_SUCCESS) {
        g_mach_rt_ok = 1;
        printf("[duonglinkd v1.0.2] Đã kích hoạt Mach Real-Time (THREAD_TIME_CONSTRAINT_POLICY) cho luồng aim.\n");
        fflush(stdout);
    }
}

static void *aim_vsync_thread(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    enable_mach_realtime_aim();

    uint64_t next_tick = mach_absolute_time();
    uint64_t up_down_gap_ticks = ns_to_ticks(1000000.0);   // 1.0 ms UP -> DOWN
    uint64_t down_move_gap_ticks = ns_to_ticks(1200000.0); // 1.2 ms DOWN -> MOVE
    while (g_running) {
        double interval_ns = g_aim.vsync_120hz ? 8333333.0 : 16666667.0;
        uint64_t interval_ticks = ns_to_ticks(interval_ns);

        uint64_t vs = g_last_vsync_ticks;
        uint64_t tgt = g_next_refresh_ticks;
        uint64_t now = mach_absolute_time();
        if (vs != 0 && tgt != 0 && now >= vs && ticks_to_ms(now - vs) < 40.0) {
            double p_ms = g_aim.vsync_phase_ms;
            if (p_ms < -8.0) p_ms = -8.0;
            if (p_ms > 8.0) p_ms = 8.0;
            uint64_t anchor = (p_ms >= 0.0)
                ? (tgt + ns_to_ticks(p_ms * 1000000.0))
                : ((tgt > ns_to_ticks((-p_ms) * 1000000.0)) ? (tgt - ns_to_ticks((-p_ms) * 1000000.0)) : now);
            while (anchor > now + interval_ticks) {
                anchor -= interval_ticks;
            }
            while (anchor <= now) {
                anchor += interval_ticks;
            }
            next_tick = anchor;
        } else {
            next_tick += interval_ticks;
            if (next_tick <= now || ticks_to_ms(next_tick - now) > 25.0) {
                next_tick = now + interval_ticks;
            }
        }

        mach_wait_until(next_tick);
        if (!g_running) break;

        pthread_mutex_lock(&g_touch_lock);
        if (!g_aim.enabled) {
            pthread_mutex_unlock(&g_touch_lock);
            continue;
        }

        int32_t raw_dx = g_aim.pending_dx;
        int32_t raw_dy = g_aim.pending_dy;
        g_aim.pending_dx = 0;
        g_aim.pending_dy = 0;
        uint64_t tick_now = mach_absolute_time();

        if (raw_dx == 0 && raw_dy == 0) {
            if (g_aim.active
                && !has_non_aim_fingers_locked()
                && ticks_to_ms(tick_now - g_aim.last_move_ticks) >= 400.0
                && (g_aim.last_btn_ticks == 0 || ticks_to_ms(tick_now - g_aim.last_btn_ticks) >= 400.0)) {
                double mx = (g_aim.move_max_x - g_aim.move_min_x) * 0.06;
                double my = (g_aim.move_max_y - g_aim.move_min_y) * 0.06;
                if (g_aim.aim_x <= g_aim.move_min_x + mx || g_aim.aim_x >= g_aim.move_max_x - mx ||
                    g_aim.aim_y <= g_aim.move_min_y + my || g_aim.aim_y >= g_aim.move_max_y - my) {
                    lift_ondevice_aim_locked();
                }
            }
            pthread_mutex_unlock(&g_touch_lock);
            continue;
        }

        g_aim.last_move_ticks = tick_now;
        double dx = (double)raw_dx * g_aim.sens_x;
        double dy = (double)raw_dy * g_aim.sens_y * (g_aim.invert_y ? -1.0 : 1.0);

        if (dx > 0.16) dx = 0.16; else if (dx < -0.16) dx = -0.16;
        if (dy > 0.16) dy = 0.16; else if (dy < -0.16) dy = -0.16;

        if (!g_aim.active) {
            g_aim.aim_x = g_aim.anchor_x;
            g_aim.aim_y = g_aim.anchor_y;
            uint8_t cid = kAimCidPool[g_aim.cid_idx & 3];
            double nx = 0.0, ny = 0.0;
            map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &nx, &ny);
            g_contacts[cid].active = 1;
            g_contacts[cid].contact_id = cid;
            g_contacts[cid].x = nx;
            g_contacts[cid].y = ny;
            g_aim.active = 1;
            g_aim.post_recenter_nudge_ticks = 0;
            dispatch_unified_snapshot_locked(cid, 0, 0.0, 0.0);
            pthread_mutex_unlock(&g_touch_lock);

            mach_wait_until(mach_absolute_time() + down_move_gap_ticks);

            pthread_mutex_lock(&g_touch_lock);
            if (!g_aim.enabled || !g_aim.active) {
                pthread_mutex_unlock(&g_touch_lock);
                continue;
            }
        }

        double target_x = g_aim.aim_x + dx;
        double target_y = g_aim.aim_y + dy;
        int hit_x = (target_x < g_aim.move_min_x || target_x > g_aim.move_max_x);
        int hit_y = (target_y < g_aim.move_min_y || target_y > g_aim.move_max_y);

        if (hit_x || hit_y) {
            lift_ondevice_aim_locked();
            pthread_mutex_unlock(&g_touch_lock);

            mach_wait_until(mach_absolute_time() + up_down_gap_ticks);

            pthread_mutex_lock(&g_touch_lock);
            if (!g_aim.enabled) {
                pthread_mutex_unlock(&g_touch_lock);
                continue;
            }

            double new_x = g_aim.anchor_x;
            double new_y = g_aim.anchor_y;
            if (g_aim.directional_recenter) {
                double bw = g_aim.box_max_x - g_aim.box_min_x;
                double bh = g_aim.box_max_y - g_aim.box_min_y;
                if (hit_x) {
                    new_x = (dx > 0.0) ? (g_aim.box_min_x + bw * 0.02) : (g_aim.box_max_x - bw * 0.02);
                }
                if (hit_y) {
                    new_y = (dy > 0.0) ? (g_aim.box_min_y + bh * 0.02) : (g_aim.box_max_y - bh * 0.02);
                }
            }
            g_aim.aim_x = new_x;
            g_aim.aim_y = new_y;
            uint8_t cid = kAimCidPool[g_aim.cid_idx & 3];
            double nx = 0.0, ny = 0.0;
            map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &nx, &ny);
            g_contacts[cid].active = 1;
            g_contacts[cid].contact_id = cid;
            g_contacts[cid].x = nx;
            g_contacts[cid].y = ny;
            g_aim.active = 1;
            g_aim.post_recenter_nudge_ticks = 1;
            dispatch_unified_snapshot_locked(cid, 0, 0.0, 0.0);
            pthread_mutex_unlock(&g_touch_lock);

            mach_wait_until(mach_absolute_time() + down_move_gap_ticks);

            pthread_mutex_lock(&g_touch_lock);
            if (!g_aim.enabled || !g_aim.active) {
                pthread_mutex_unlock(&g_touch_lock);
                continue;
            }
            target_x = g_aim.aim_x + dx;
            target_y = g_aim.aim_y + dy;
        }

        double nudge_x = 0.0, nudge_y = 0.0;
        if (g_aim.post_recenter_nudge_ticks > 0) {
            g_aim.post_recenter_nudge_ticks--;
            if (g_aim.post_recenter_nudge_ticks == 0 && g_aim.recenter_nudge > 0.0) {
                double mag = hypot(dx, dy);
                if (mag > 1e-9) {
                    nudge_x = (dx / mag) * g_aim.recenter_nudge;
                    nudge_y = (dy / mag) * g_aim.recenter_nudge;
                }
            }
        }

        target_x += nudge_x;
        target_y += nudge_y;
        if (target_x < g_aim.move_min_x) target_x = g_aim.move_min_x;
        if (target_x > g_aim.move_max_x) target_x = g_aim.move_max_x;
        if (target_y < g_aim.move_min_y) target_y = g_aim.move_min_y;
        if (target_y > g_aim.move_max_y) target_y = g_aim.move_max_y;

        g_aim.aim_x = target_x;
        g_aim.aim_y = target_y;
        uint8_t cid = kAimCidPool[g_aim.cid_idx & 3];
        double nx = 0.0, ny = 0.0;
        map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &nx, &ny);
        g_contacts[cid].active = 1;
        g_contacts[cid].contact_id = cid;
        g_contacts[cid].x = nx;
        g_contacts[cid].y = ny;
        dispatch_unified_snapshot_locked(0, 0, 0.0, 0.0);

        // Pre-Emptive Inter-Tick Edge Handoff: đổi ngón trước trong khoảng nghỉ 8.33 ms
        double span_x = g_aim.move_max_x - g_aim.move_min_x;
        double span_y = g_aim.move_max_y - g_aim.move_min_y;
        int near_x = (dx > 0.0 && g_aim.aim_x >= g_aim.move_max_x - span_x * 0.10)
                  || (dx < 0.0 && g_aim.aim_x <= g_aim.move_min_x + span_x * 0.10);
        int near_y = (dy > 0.0 && g_aim.aim_y >= g_aim.move_max_y - span_y * 0.10)
                  || (dy < 0.0 && g_aim.aim_y <= g_aim.move_min_y + span_y * 0.10);
        if (near_x || near_y) {
            double pre_x = g_aim.anchor_x;
            double pre_y = g_aim.anchor_y;
            if (g_aim.directional_recenter) {
                double bw = g_aim.box_max_x - g_aim.box_min_x;
                double bh = g_aim.box_max_y - g_aim.box_min_y;
                if (near_x) {
                    pre_x = (dx > 0.0) ? (g_aim.box_min_x + bw * 0.04) : (g_aim.box_max_x - bw * 0.04);
                }
                if (near_y) {
                    pre_y = (dy > 0.0) ? (g_aim.box_min_y + bh * 0.04) : (g_aim.box_max_y - bh * 0.04);
                }
            }
            lift_ondevice_aim_locked();
            pthread_mutex_unlock(&g_touch_lock);

            mach_wait_until(mach_absolute_time() + up_down_gap_ticks);

            pthread_mutex_lock(&g_touch_lock);
            if (g_aim.enabled && !g_aim.active) {
                g_aim.aim_x = pre_x;
                g_aim.aim_y = pre_y;
                uint8_t ncid = kAimCidPool[g_aim.cid_idx & 3];
                double nnx = 0.0, nny = 0.0;
                map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &nnx, &nny);
                g_contacts[ncid].active = 1;
                g_contacts[ncid].contact_id = ncid;
                g_contacts[ncid].x = nnx;
                g_contacts[ncid].y = nny;
                g_aim.active = 1;
                g_aim.post_recenter_nudge_ticks = 1;
                dispatch_unified_snapshot_locked(ncid, 0, 0.0, 0.0);
            }
        }

        pthread_mutex_unlock(&g_touch_lock);
    }
    return NULL;
}

static int recv_exact(int fd, uint8_t *dst, size_t n) {
    size_t got = 0;
    while (got < n) {
        ssize_t r = recv(fd, dst + got, n - got, 0);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) return -1;
        got += (size_t)r;
    }
    return 0;
}

static int recv_tcp_frame(int fd, uint8_t *dst, uint16_t *out_len) {
    uint8_t hdr[2];
    if (recv_exact(fd, hdr, 2) != 0) return -1;
    uint16_t len = (uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8);
    if (len == 0 || len > MAX_PAYLOAD) return -1;
    if (recv_exact(fd, dst, len) != 0) return -1;
    *out_len = len;
    return 0;
}

static int socket_has_data(int fd) {
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(fd, &rfds);
    struct timeval tv = {0, 0};
    return select(fd + 1, &rfds, NULL, NULL, &tv) > 0;
}

static void build_pong_bytes(const uint8_t *ping_payload, uint8_t pong[12]) {
    pong[0] = 0x05;
    pong[1] = 0x01;
    pong[2] = (g_vsync_callbacks > 0) ? 1 : 0;
    pong[3] = 0x08; // Tương thích giao thức 0x06 On-Device Aim
    memcpy(pong + 4, ping_payload + 4, 4);

    uint16_t max_us16 = (g_ping_max_us > 65535u) ? 65535u : (uint16_t)g_ping_max_us;
    uint16_t coal16 = (g_ping_coalesced > 65535u) ? 65535u : (uint16_t)g_ping_coalesced;
    g_ping_max_us = 0;
    g_ping_coalesced = 0;

    pong[8] = (uint8_t)(max_us16 & 0xFF);
    pong[9] = (uint8_t)((max_us16 >> 8) & 0xFF);
    pong[10] = (uint8_t)(coal16 & 0xFF);
    pong[11] = (uint8_t)((coal16 >> 8) & 0xFF);
}

static void close_client_and_release(int *cli_tcp, int *tcp_has_next) {
    pthread_mutex_lock(&g_touch_lock);
    g_aim.enabled = 0;
    dispatch_release_all_locked();
    pthread_mutex_unlock(&g_touch_lock);
    if (*cli_tcp >= 0) {
        close(*cli_tcp);
        *cli_tcp = -1;
    }
    *tcp_has_next = 0;
}


// ============================================================================
// DuongLink v1.0.0 — CHẾ ĐỘ ON-DEVICE (OTG / BLUETOOTH HID) + ĐỒNG BỘ 0x07
// Chạy chung lõi Mach Real-Time VSync Aim + IOHIDEvent 5 ngón, 0% PC, ~1-2 ms!
// Tự nhường quyền khi PC Windows kết nối vào :19876 và tự chạy lại khi rút PC.
// ============================================================================

#define ONDEVICE_CFG_PATH "/var/mobile/Library/Preferences/com.duonglink.ondevice.json"
#define MAX_OD_BUTTONS 32

typedef void (*IOHIDEventSystemClientEventCallback)(
    void *target, void *refcon, void *sender, IOHIDEventRef event);
typedef void (*fn_IOHIDEventSystemClientSetMatchingMultiple)(
    IOHIDEventSystemClientRef client, CFArrayRef multiple);
typedef void (*fn_IOHIDEventSystemClientRegisterEventCallback)(
    IOHIDEventSystemClientRef client, IOHIDEventSystemClientEventCallback cb, void *target, void *refcon);
typedef void (*fn_IOHIDEventSystemClientScheduleWithRunLoop)(
    IOHIDEventSystemClientRef client, CFRunLoopRef runloop, CFStringRef mode);
typedef uint32_t (*fn_IOHIDEventGetType)(IOHIDEventRef event);
typedef CFIndex (*fn_IOHIDEventGetIntegerValue)(IOHIDEventRef event, uint32_t field);
typedef double (*fn_IOHIDEventGetFloatValue)(IOHIDEventRef event, uint32_t field);

static fn_IOHIDEventSystemClientCreate p_OdCreateClient = NULL;
static fn_IOHIDEventSystemClientSetMatchingMultiple p_SetMatchingMultiple = NULL;
static fn_IOHIDEventSystemClientRegisterEventCallback p_RegisterEventCallback = NULL;
static fn_IOHIDEventSystemClientScheduleWithRunLoop p_ScheduleWithRunLoop = NULL;
static fn_IOHIDEventGetType p_EventGetType = NULL;
static fn_IOHIDEventGetIntegerValue p_EventGetInt = NULL;
static fn_IOHIDEventGetFloatValue p_EventGetFloat = NULL;

typedef struct {
    uint16_t hid_usage; // USB HID Keyboard Usage ID (0x04='A'..), hoặc 0xFF01=LMB, 0xFF02=RMB
    double x;
    double y;
    uint8_t active_cid;
    int pressed;
} OdButton;

typedef struct {
    int enabled;
    int locked;
    uint8_t orientation;
    uint16_t toggle_usage;
    double sens_x;
    double sens_y;
    double phase_ms;
    double aim_cx, aim_cy, aim_rx, aim_ry;
    double wasd_cx, wasd_cy, wasd_r;
    int w_down, a_down, s_down, d_down;
    uint8_t wasd_cid;
    int btn_count;
    OdButton btns[MAX_OD_BUTTONS];
} OnDeviceState;

static OnDeviceState g_od;
static volatile sig_atomic_t g_pc_client_connected = 0;
static volatile sig_atomic_t g_reload_od_cfg = 0;

static void on_sighup(int sig) {
    (void)sig;
    g_reload_od_cfg = 1;
}

static uint16_t key_name_to_hid_usage(NSString *name) {
    NSString *u = [[name uppercaseString] stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceAndNewlineCharacterSet]];
    if (u.length == 1) {
        unichar ch = [u characterAtIndex:0];
        if (ch >= 'A' && ch <= 'Z') return (uint16_t)(0x04 + (ch - 'A'));
        if (ch >= '1' && ch <= '9') return (uint16_t)(0x1E + (ch - '1'));
        if (ch == '0') return 0x27;
    }
    if ([u isEqualToString:@"LMB"]) return 0xFF01;
    if ([u isEqualToString:@"RMB"]) return 0xFF02;
    if ([u isEqualToString:@"SPC"] || [u isEqualToString:@"SPACE"]) return 0x2C;
    if ([u isEqualToString:@"TAB"]) return 0x2B;
    if ([u isEqualToString:@"ESC"] || [u isEqualToString:@"ESCAPE"]) return 0x29;
    if ([u isEqualToString:@"SHF"] || [u isEqualToString:@"SHIFT"] || [u isEqualToString:@"LSHIFT"]) return 0xE1;
    if ([u isEqualToString:@"CTRL"] || [u isEqualToString:@"LCTRL"]) return 0xE0;
    if ([u isEqualToString:@"ALT"] || [u isEqualToString:@"LALT"] || [u isEqualToString:@"OPTION"]) return 0xE2;
    if ([u isEqualToString:@"CAPS"] || [u isEqualToString:@"CAPSLOCK"]) return 0x39;
    return 0;
}

static uint8_t alloc_od_cid_locked(void) {
    // Dành cid 1..15, tránh trùng kAimCidPool (12..15)
    for (uint8_t c = 1; c <= 11; c++) {
        if (!g_contacts[c].active) return c;
    }
    return 0;
}

static void od_release_all_locked(void) {
    if (g_od.wasd_cid && g_contacts[g_od.wasd_cid].active) {
        double ux = g_contacts[g_od.wasd_cid].x;
        double uy = g_contacts[g_od.wasd_cid].y;
        g_contacts[g_od.wasd_cid].active = 0;
        dispatch_unified_snapshot_locked(0, g_od.wasd_cid, ux, uy);
    }
    g_od.wasd_cid = 0;
    g_od.w_down = g_od.a_down = g_od.s_down = g_od.d_down = 0;
    for (int i = 0; i < g_od.btn_count; i++) {
        uint8_t cid = g_od.btns[i].active_cid;
        if (cid && g_contacts[cid].active) {
            double ux = g_contacts[cid].x;
            double uy = g_contacts[cid].y;
            g_contacts[cid].active = 0;
            dispatch_unified_snapshot_locked(0, cid, ux, uy);
        }
        g_od.btns[i].active_cid = 0;
        g_od.btns[i].pressed = 0;
    }
    lift_ondevice_aim_locked();
    g_od.locked = 0;
    g_aim.enabled = 0;
}

static void od_sync_aim_config_locked(int enable_aim) {
    g_aim.orientation = g_od.orientation;
    g_aim.sens_x = g_od.sens_x;
    g_aim.sens_y = g_od.sens_y;
    g_aim.anchor_x = g_od.aim_cx;
    g_aim.anchor_y = g_od.aim_cy;
    g_aim.box_min_x = fmax(0.05, g_od.aim_cx - g_od.aim_rx);
    g_aim.box_max_x = fmin(0.95, g_od.aim_cx + g_od.aim_rx);
    g_aim.box_min_y = fmax(0.05, g_od.aim_cy - g_od.aim_ry);
    g_aim.box_max_y = fmin(0.95, g_od.aim_cy + g_od.aim_ry);
    g_aim.move_min_x = fmax(0.02, g_aim.box_min_x - 0.03);
    g_aim.move_max_x = fmin(0.98, g_aim.box_max_x + 0.03);
    g_aim.move_min_y = fmax(0.02, g_aim.box_min_y - 0.03);
    g_aim.move_max_y = fmin(0.98, g_aim.box_max_y + 0.03);
    g_aim.vsync_phase_ms = g_od.phase_ms;
    if (enable_aim) {
        g_aim.aim_x = g_od.aim_cx;
        g_aim.aim_y = g_od.aim_cy;
        g_aim.pending_dx = 0;
        g_aim.pending_dy = 0;
        g_aim.enabled = 1;
    } else {
        lift_ondevice_aim_locked();
        g_aim.enabled = 0;
    }
}

static void load_ondevice_profile(void) {
    @autoreleasepool {
        NSData *data = [NSData dataWithContentsOfFile:@ONDEVICE_CFG_PATH];
        pthread_mutex_lock(&g_touch_lock);
        if (!data) {
            g_od.enabled = 0;
            g_od.orientation = 1; // landscape_left
            g_od.toggle_usage = 0xE2; // ALT
            g_od.sens_x = 0.00060;
            g_od.sens_y = 0.00030;
            g_od.phase_ms = -2.0;
            g_od.aim_cx = 0.68; g_od.aim_cy = 0.50; g_od.aim_rx = 0.18; g_od.aim_ry = 0.22;
            g_od.wasd_cx = 0.16; g_od.wasd_cy = 0.72; g_od.wasd_r = 0.085;
            g_od.btn_count = 0;
            pthread_mutex_unlock(&g_touch_lock);
            return;
        }
        NSDictionary *j = [NSJSONSerialization JSONObjectWithData:data options:0 error:nil];
        if (![j isKindOfClass:[NSDictionary class]]) {
            pthread_mutex_unlock(&g_touch_lock);
            return;
        }
        g_od.enabled = [j[@"ondevice_enabled"] boolValue] ? 1 : 0;
        NSString *ori = [j[@"orientation"] isKindOfClass:[NSString class]] ? j[@"orientation"] : @"landscape_left";
        if ([ori isEqualToString:@"portrait"]) g_od.orientation = 0;
        else if ([ori isEqualToString:@"landscape_right"]) g_od.orientation = 2;
        else g_od.orientation = 1;

        NSString *tk = [j[@"toggle_key"] isKindOfClass:[NSString class]] ? j[@"toggle_key"] : @"ALT";
        uint16_t tu = key_name_to_hid_usage(tk);
        g_od.toggle_usage = tu ? tu : 0xE2;

        double sx = [j[@"sens_x"] doubleValue];
        double sy = [j[@"sens_y"] doubleValue];
        g_od.sens_x = (sx > 1e-6 && sx < 0.05) ? sx : 0.00060;
        g_od.sens_y = (sy > 1e-6 && sy < 0.05) ? sy : 0.00030;
        double ph = j[@"vsync_phase_ms"] ? [j[@"vsync_phase_ms"] doubleValue] : -2.0;
        if (ph < -8.0) ph = -8.0;
        if (ph > 8.0) ph = 8.0;
        g_od.phase_ms = ph;

        g_od.aim_cx = j[@"aim_cx"] ? [j[@"aim_cx"] doubleValue] : 0.68;
        g_od.aim_cy = j[@"aim_cy"] ? [j[@"aim_cy"] doubleValue] : 0.50;
        g_od.aim_rx = j[@"aim_rx"] ? [j[@"aim_rx"] doubleValue] : 0.18;
        g_od.aim_ry = j[@"aim_ry"] ? [j[@"aim_ry"] doubleValue] : 0.22;

        NSDictionary *wasd = [j[@"wasd"] isKindOfClass:[NSDictionary class]] ? j[@"wasd"] : nil;
        g_od.wasd_cx = wasd[@"cx"] ? [wasd[@"cx"] doubleValue] : 0.16;
        g_od.wasd_cy = wasd[@"cy"] ? [wasd[@"cy"] doubleValue] : 0.72;
        g_od.wasd_r  = wasd[@"radius"] ? [wasd[@"radius"] doubleValue] : 0.085;

        NSArray *btns = [j[@"buttons"] isKindOfClass:[NSArray class]] ? j[@"buttons"] : @[];
        int cnt = 0;
        for (id item in btns) {
            if (cnt >= MAX_OD_BUTTONS) break;
            if (![item isKindOfClass:[NSDictionary class]]) continue;
            uint16_t u = key_name_to_hid_usage(item[@"key"]);
            if (!u) continue;
            g_od.btns[cnt].hid_usage = u;
            g_od.btns[cnt].x = [item[@"x"] doubleValue];
            g_od.btns[cnt].y = [item[@"y"] doubleValue];
            g_od.btns[cnt].active_cid = 0;
            g_od.btns[cnt].pressed = 0;
            cnt++;
        }
        g_od.btn_count = cnt;
        if (!g_od.enabled && !g_pc_client_connected) {
            od_release_all_locked();
        }
        pthread_mutex_unlock(&g_touch_lock);
    }
}

static void handle_ondevice_profile_sync_packet(const uint8_t *buf, size_t len) {
    if (len < 4 || buf[0] != 0x07) return;
    uint16_t jlen = 0;
    memcpy(&jlen, buf + 2, 2);
    if ((size_t)(4 + jlen) > len || jlen == 0) return;
    @autoreleasepool {
        NSData *data = [NSData dataWithBytes:buf + 4 length:jlen];
        [data writeToFile:@ONDEVICE_CFG_PATH atomically:YES];
    }
    load_ondevice_profile();
}

static void od_update_wasd_locked(void) {
    double dx = (g_od.d_down ? 1.0 : 0.0) - (g_od.a_down ? 1.0 : 0.0);
    double dy = (g_od.s_down ? 1.0 : 0.0) - (g_od.w_down ? 1.0 : 0.0);
    if (dx == 0.0 && dy == 0.0) {
        if (g_od.wasd_cid && g_contacts[g_od.wasd_cid].active) {
            double ux = g_contacts[g_od.wasd_cid].x;
            double uy = g_contacts[g_od.wasd_cid].y;
            g_contacts[g_od.wasd_cid].active = 0;
            dispatch_unified_snapshot_locked(0, g_od.wasd_cid, ux, uy);
        }
        g_od.wasd_cid = 0;
        return;
    }
    double mag = hypot(dx, dy);
    if (mag > 0.0) { dx /= mag; dy /= mag; }
    double gx = g_od.wasd_cx + dx * g_od.wasd_r;
    double gy = g_od.wasd_cy + dy * g_od.wasd_r;
    double nx = 0.0, ny = 0.0;
    map_orientation_pt(gx, gy, g_od.orientation, &nx, &ny);
    if (!g_od.wasd_cid) {
        g_od.wasd_cid = alloc_od_cid_locked();
        if (!g_od.wasd_cid) return;
        g_contacts[g_od.wasd_cid].active = 1;
        g_contacts[g_od.wasd_cid].x = nx;
        g_contacts[g_od.wasd_cid].y = ny;
        dispatch_unified_snapshot_locked(g_od.wasd_cid, 0, 0.0, 0.0);
    } else {
        g_contacts[g_od.wasd_cid].x = nx;
        g_contacts[g_od.wasd_cid].y = ny;
        dispatch_unified_snapshot_locked(0, 0, 0.0, 0.0);
    }
}

static void od_handle_usage_locked(uint16_t usage, int down) {
    if (usage == g_od.toggle_usage && down) {
        g_od.locked = !g_od.locked;
        od_sync_aim_config_locked(g_od.locked);
        return;
    }
    if (usage == 0x29 && down) { // ESC -> nhả khẩn cấp
        od_release_all_locked();
        return;
    }
    if (usage == 0x1A) { g_od.w_down = down; od_update_wasd_locked(); return; }
    if (usage == 0x04) { g_od.a_down = down; od_update_wasd_locked(); return; }
    if (usage == 0x16) { g_od.s_down = down; od_update_wasd_locked(); return; }
    if (usage == 0x07) { g_od.d_down = down; od_update_wasd_locked(); return; }

    for (int i = 0; i < g_od.btn_count; i++) {
        if (g_od.btns[i].hid_usage != usage) continue;
        if (down && !g_od.btns[i].pressed) {
            uint8_t cid = alloc_od_cid_locked();
            if (!cid) return;
            double nx = 0.0, ny = 0.0;
            map_orientation_pt(g_od.btns[i].x, g_od.btns[i].y, g_od.orientation, &nx, &ny);
            g_contacts[cid].active = 1;
            g_contacts[cid].x = nx;
            g_contacts[cid].y = ny;
            g_od.btns[i].active_cid = cid;
            g_od.btns[i].pressed = 1;
            dispatch_unified_snapshot_locked(cid, 0, 0.0, 0.0);
        } else if (!down && g_od.btns[i].pressed) {
            uint8_t cid = g_od.btns[i].active_cid;
            g_od.btns[i].pressed = 0;
            g_od.btns[i].active_cid = 0;
            if (cid && g_contacts[cid].active) {
                double ux = g_contacts[cid].x;
                double uy = g_contacts[cid].y;
                g_contacts[cid].active = 0;
                dispatch_unified_snapshot_locked(0, cid, ux, uy);
            }
        }
    }
}

static void on_physical_hid_event(void *target, void *refcon, void *sender, IOHIDEventRef event) {
    (void)target; (void)refcon; (void)sender;
    if (!event || g_pc_client_connected) return;
    if (g_reload_od_cfg) {
        g_reload_od_cfg = 0;
        load_ondevice_profile();
    }
    if (!g_od.enabled || !p_EventGetType) return;

    uint32_t etype = p_EventGetType(event);
    if (etype == 17 && p_EventGetFloat) { // kIOHIDEventTypePointer
        double dx = p_EventGetFloat(event, (17u << 16) | 0u);
        double dy = p_EventGetFloat(event, (17u << 16) | 1u);
        uint32_t bmask = p_EventGetInt ? (uint32_t)p_EventGetInt(event, (17u << 16) | 3u) : 0;
        pthread_mutex_lock(&g_touch_lock);
        if (g_od.locked && (dx != 0.0 || dy != 0.0)) {
            g_aim.pending_dx += (int32_t)llround(dx);
            g_aim.pending_dy += (int32_t)llround(dy);
        }
        static uint32_t prev_bmask = 0;
        if (bmask != prev_bmask) {
            int l_now = (bmask & 1u) != 0, l_old = (prev_bmask & 1u) != 0;
            int r_now = (bmask & 2u) != 0, r_old = (prev_bmask & 2u) != 0;
            prev_bmask = bmask;
            if (l_now != l_old && g_od.locked) od_handle_usage_locked(0xFF01, l_now);
            if (r_now != r_old && g_od.locked) od_handle_usage_locked(0xFF02, r_now);
        }
        pthread_mutex_unlock(&g_touch_lock);
    } else if (etype == 3 && p_EventGetInt) { // kIOHIDEventTypeKeyboard
        uint32_t page = (uint32_t)p_EventGetInt(event, (3u << 16) | 0u);
        uint32_t usage = (uint32_t)p_EventGetInt(event, (3u << 16) | 1u);
        int down = p_EventGetInt(event, (3u << 16) | 2u) != 0;
        if (page == 0x07 && usage > 0) {
            pthread_mutex_lock(&g_touch_lock);
            od_handle_usage_locked((uint16_t)usage, down);
            pthread_mutex_unlock(&g_touch_lock);
        }
    }
}

static void *ondevice_hid_thread(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    void *iokit = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_LAZY);
    if (!iokit) return NULL;
    p_OdCreateClient = (fn_IOHIDEventSystemClientCreate)dlsym(iokit, "IOHIDEventSystemClientCreate");
    p_SetMatchingMultiple = (fn_IOHIDEventSystemClientSetMatchingMultiple)dlsym(iokit, "IOHIDEventSystemClientSetMatchingMultiple");
    p_RegisterEventCallback = (fn_IOHIDEventSystemClientRegisterEventCallback)dlsym(iokit, "IOHIDEventSystemClientRegisterEventCallback");
    p_ScheduleWithRunLoop = (fn_IOHIDEventSystemClientScheduleWithRunLoop)dlsym(iokit, "IOHIDEventSystemClientScheduleWithRunLoop");
    p_EventGetType = (fn_IOHIDEventGetType)dlsym(iokit, "IOHIDEventGetType");
    p_EventGetInt = (fn_IOHIDEventGetIntegerValue)dlsym(iokit, "IOHIDEventGetIntegerValue");
    p_EventGetFloat = (fn_IOHIDEventGetFloatValue)dlsym(iokit, "IOHIDEventGetFloatValue");
    if (!p_OdCreateClient || !p_SetMatchingMultiple || !p_RegisterEventCallback || !p_ScheduleWithRunLoop) {
        return NULL;
    }
    @autoreleasepool {
        IOHIDEventSystemClientRef client = p_OdCreateClient(kCFAllocatorDefault);
        if (!client) return NULL;
        NSArray *match = @[
            @{ @"PrimaryUsagePage": @(1), @"PrimaryUsage": @(2) }, // Mouse
            @{ @"PrimaryUsagePage": @(1), @"PrimaryUsage": @(6) }, // Keyboard
        ];
        p_SetMatchingMultiple(client, (__bridge CFArrayRef)match);
        p_RegisterEventCallback(client, on_physical_hid_event, NULL, NULL);
        p_ScheduleWithRunLoop(client, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
        while (g_running) {
            CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.25, false);
            if (g_reload_od_cfg) {
                g_reload_od_cfg = 0;
                load_ondevice_profile();
            }
        }
        CFRelease(client);
    }
    return NULL;
}


int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);
    signal(SIGHUP, on_sighup);
    load_ondevice_profile();
    pthread_t od_tid;
    if (pthread_create(&od_tid, NULL, ondevice_hid_thread, NULL) == 0) {
        pthread_detach(od_tid);
    }

    mach_timebase_info(&g_timebase);
    setpriority(PRIO_PROCESS, 0, -20);
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    memset(g_contacts, 0, sizeof(g_contacts));
    memset(&g_aim, 0, sizeof(g_aim));
    g_aim.vsync_phase_ms = -2.0;

    if (load_iokit_symbols() != 0) {
        return 1;
    }

    int srv_tcp = socket(AF_INET, SOCK_STREAM, 0);
    if (srv_tcp < 0) {
        perror("[duonglinkd v1.0.2] socket TCP");
        return 1;
    }
    int yes = 1;
    setsockopt(srv_tcp, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // Thuần cáp USB usbmuxd (127.0.0.1:19876)
    addr.sin_port = htons(DUONGLINK_TCP_PORT);

    if (bind(srv_tcp, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        perror("[duonglinkd v1.0.2] bind TCP :19876");
        close(srv_tcp);
        return 1;
    }
    if (listen(srv_tcp, 2) != 0) {
        perror("[duonglinkd v1.0.2] listen TCP");
        close(srv_tcp);
        return 1;
    }

    pthread_t vsync_tid, aim_tid;
    pthread_create(&vsync_tid, NULL, vsync_observer_thread, NULL);
    pthread_detach(vsync_tid);
    pthread_create(&aim_tid, NULL, aim_vsync_thread, NULL);
    pthread_detach(aim_tid);

    printf("[duonglinkd v1.0.2] Sẵn sàng thuần cáp USB (127.0.0.1:%d, VSync +4.0ms, 5-ngón).\n", DUONGLINK_TCP_PORT);
    fflush(stdout);

    int cli_tcp = -1;
    uint8_t tcp_next_buf[MAX_PAYLOAD];
    uint16_t tcp_next_len = 0;
    int tcp_has_next = 0;

    while (g_running) {
        if (cli_tcp >= 0 && tcp_has_next) {
            tcp_has_next = 0;
            if (tcp_next_len >= 8 && tcp_next_buf[0] == 0x05) {
                uint8_t pong[12];
                build_pong_bytes(tcp_next_buf, pong);
                (void)send(cli_tcp, pong, sizeof(pong), 0);
            } else if (tcp_next_len >= 4 && tcp_next_buf[0] == 0x06) {
                handle_ondevice_aim_packet(tcp_next_buf, tcp_next_len);
            } else {
                dispatch_report(tcp_next_buf, tcp_next_len);
            }
            continue;
        }

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(srv_tcp, &rfds);
        int maxfd = srv_tcp;
        if (cli_tcp >= 0) {
            FD_SET(cli_tcp, &rfds);
            if (cli_tcp > maxfd) maxfd = cli_tcp;
        }

        struct timeval tv = {0, 200000}; // 200 ms timeout kiểm tra g_running
        int sel = select(maxfd + 1, &rfds, NULL, NULL, &tv);
        if (sel < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (sel == 0) continue;

        if (FD_ISSET(srv_tcp, &rfds)) {
            int new_cli = accept(srv_tcp, NULL, NULL);
            if (new_cli >= 0) {
                if (cli_tcp >= 0) {
                    close_client_and_release(&cli_tcp, &tcp_has_next);
                }
                cli_tcp = new_cli;
                int buf_sz = 32768;
                setsockopt(cli_tcp, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
                setsockopt(cli_tcp, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
                setsockopt(cli_tcp, SOL_SOCKET, SO_RCVBUF, &buf_sz, sizeof(buf_sz));
                setsockopt(cli_tcp, SOL_SOCKET, SO_SNDBUF, &buf_sz, sizeof(buf_sz));
                printf("[duonglinkd v1.0.2] Đã kết nối Windows qua cáp USB.\n");
                fflush(stdout);
            }
        }

        if (cli_tcp >= 0 && FD_ISSET(cli_tcp, &rfds)) {
            uint8_t cur_buf[MAX_PAYLOAD];
            uint16_t cur_len = 0;
            if (recv_tcp_frame(cli_tcp, cur_buf, &cur_len) != 0) {
                close_client_and_release(&cli_tcp, &tcp_has_next);
                printf("[duonglinkd v1.0.2] Ngắt cáp USB — đã nhả toàn bộ điểm chạm.\n");
                fflush(stdout);
                continue;
            }

            if (cur_len >= 8 && cur_buf[0] == 0x05) {
                uint8_t pong[12];
                build_pong_bytes(cur_buf, pong);
                (void)send(cli_tcp, pong, sizeof(pong), 0);
            } else if (cur_len >= 4 && cur_buf[0] == 0x07) {
                handle_ondevice_profile_sync_packet(cur_buf, cur_len);
            } else if (cur_len >= 4 && cur_buf[0] == 0x06) {
                handle_ondevice_aim_packet(cur_buf, cur_len);
                // Xả ngay toàn bộ gói 0x06/0x05 đang chờ sẵn trong buffer TCP (không cần quay lại select)
                while (socket_has_data(cli_tcp)) {
                    uint8_t peek_buf[MAX_PAYLOAD];
                    uint16_t peek_len = 0;
                    if (recv_tcp_frame(cli_tcp, peek_buf, &peek_len) != 0) {
                        close_client_and_release(&cli_tcp, &tcp_has_next);
                        break;
                    }
                    if (peek_len >= 8 && peek_buf[0] == 0x05) {
                        uint8_t pong[12];
                        build_pong_bytes(peek_buf, pong);
                        (void)send(cli_tcp, pong, sizeof(pong), 0);
                    } else if (peek_len >= 4 && peek_buf[0] == 0x06) {
                        handle_ondevice_aim_packet(peek_buf, peek_len);
                    } else {
                        memcpy(tcp_next_buf, peek_buf, peek_len);
                        tcp_next_len = peek_len;
                        tcp_has_next = 1;
                        break;
                    }
                }
            } else if (is_pure_move_payload(cur_buf, cur_len)) {
                int read_err = 0;
                while (socket_has_data(cli_tcp)) {
                    uint8_t peek_buf[MAX_PAYLOAD];
                    uint16_t peek_len = 0;
                    if (recv_tcp_frame(cli_tcp, peek_buf, &peek_len) != 0) {
                        read_err = 1;
                        break;
                    }
                    if (peek_len >= 8 && peek_buf[0] == 0x05) {
                        uint8_t pong[12];
                        build_pong_bytes(peek_buf, pong);
                        (void)send(cli_tcp, pong, sizeof(pong), 0);
                    } else if (peek_len >= 4 && peek_buf[0] == 0x06) {
                        handle_ondevice_aim_packet(peek_buf, peek_len);
                    } else if (is_pure_move_payload(peek_buf, peek_len)) {
                        memcpy(cur_buf, peek_buf, peek_len);
                        cur_len = peek_len;
                        g_ping_coalesced++;
                    } else {
                        memcpy(tcp_next_buf, peek_buf, peek_len);
                        tcp_next_len = peek_len;
                        tcp_has_next = 1;
                        break;
                    }
                }
                if (read_err) {
                    close_client_and_release(&cli_tcp, &tcp_has_next);
                } else {
                    dispatch_report(cur_buf, cur_len);
                }
            } else {
                dispatch_report(cur_buf, cur_len);
            }
        }
    }

    dispatch_release_all();
    if (cli_tcp >= 0) close(cli_tcp);
    close(srv_tcp);
    return 0;
}
