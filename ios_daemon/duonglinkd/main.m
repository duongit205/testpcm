/*
 * duonglinkd v1.2.0 — Universal Runtime Engine (0x06/0x01 + 0x06/0x04) + Live Telemetry (0x05/0x02)
 * Dành riêng cho iPhone 11 iOS 16.1.1 (Dopamine roothide) kết nối thuần cáp sạc USB (usbmux :19876).
 *
 * Tính năng v1.2.0:
 *   - Toàn bộ tham số rê tâm/đổi ngón nhận nóng qua USB (gói 0x06/0x04, 48 byte) không cần build lại .deb.
 *   - Hỗ trợ 4 chế độ đổi ngón (0=2-VSync Classic, 1=End-of-Frame, 2=2-VSync Zero-Lurch, 3=Overlap Dual-Finger).
 *   - Phản hồi Telemetry thật 46 byte (gói 0x05/0x02) về Windows để tự đọc và tự điều chỉnh chủ động.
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
    int32_t carry_dx;
    int32_t carry_dy;

    uint64_t last_move_ticks;
    uint64_t last_btn_ticks;
    int post_recenter_nudge_ticks;

    // Tham số runtime nhận nóng qua gói 0x06/0x04 (48 byte)
    uint8_t handoff_mode; // 0=2-VSync Classic, 1=End-of-Frame, 2=2-VSync Zero-Lurch, 3=Overlap Dual-Finger
    uint8_t flags2;       // bit0=adaptive_carry, bit1=aspect_nudge
    double max_step_x;
    double max_step_y;
    int32_t carry_cap;
    double carry_decay;
    double edge_margin;
    double safe_min_x;
    double move_up_gap_ms;
    double up_down_gap_ms;
    double down_move_gap_ms;
    double idle_edge_margin;
    double idle_edge_ms;
    double smooth_alpha;
    double anti_boost;
    double frac_dx;
    double frac_dy;

    // Trạng thái đổi ngón 2-VSync
    int pending_recenter;
    double recenter_target_x;
    double recenter_target_y;

    // Bộ đếm telemetry thật gửi về gói 0x05/0x03
    uint32_t tel_aim_moves;
    uint32_t tel_aim_recenters;
    uint32_t tel_recenters_x;
    uint32_t tel_recenters_y;
    uint32_t tel_edge_overshoots;
    uint32_t tel_step_clips;
    uint32_t tel_carry_peak;
    uint32_t tel_carry_reversals;
    uint32_t tel_vsync_jitter_us;
    uint32_t tel_max_raw_dx;
    uint32_t tel_max_raw_dy;
    uint32_t tel_late_ticks;
    uint32_t tel_sum_abs_dx;
    uint32_t tel_sum_abs_dy;
    uint64_t last_wake_ticks;
    int skip_next_jitter;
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
        fprintf(stderr, "[duonglinkd v1.2.0] Không nạp được IOKit.framework\n");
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
        fprintf(stderr, "[duonglinkd v1.2.0] Thiếu symbol IOHIDEvent trong IOKit\n");
        return -1;
    }
    g_hid_client = p_ClientCreate(kCFAllocatorDefault);
    if (!g_hid_client) {
        fprintf(stderr, "[duonglinkd v1.2.0] IOHIDEventSystemClientCreate trả về NULL (kiểm tra entitlements)\n");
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
    g_aim.carry_dx = 0;
    g_aim.carry_dy = 0;
    g_aim.has_cum = 0;
    g_aim.pending_recenter = 0;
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
    int fire_down = 0;
    int fire_up = 0;
    int action_down = 0;
    int active_btn_budget = include_aim ? 4 : 5;
    int active_btn_used = 0;
    for (uint8_t i = 0; i < count; i++) {
        const uint8_t *c = buf + 4 + i * 8;
        uint8_t cid = c[0];
        if (on_device_aim && is_aim_cid(cid)) continue;
        uint8_t phase = c[1];
        if (cid == 3 && phase == 1) fire_down = 1;
        if (cid == 3 && (phase == 3 || phase == 4)) fire_up = 1;
        if (cid >= 4 && phase == 1) action_down = 1;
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

    // Atomic Fire + Aim Co-Flush hoặc Auto-Reset khi nhả bắn / bấm phím thao tác ở mép
    if (include_aim && aim_cid < MAX_CONTACTS && g_contacts[aim_cid].active) {
        int off_center_fire = (
            g_aim.aim_y <= g_aim.move_min_y + 0.34 ||
            g_aim.aim_y >= g_aim.move_max_y - 0.34 ||
            fabs(g_aim.aim_x - g_aim.anchor_x) >= 0.14
        );
        int near_edge_action = (
            g_aim.aim_y <= g_aim.move_min_y + 0.26 ||
            g_aim.aim_y >= g_aim.move_max_y - 0.26 ||
            g_aim.aim_x >= g_aim.move_max_x - 0.14 ||
            g_aim.aim_x <= g_aim.move_min_x + 0.20
        );
        if (!fire_down && ((fire_up && off_center_fire) || (action_down && !g_contacts[3].active && near_edge_action))) {
            IOHIDEventRef up_child = p_CreateFinger(
                kCFAllocatorDefault, ts, aim_cid, aim_cid,
                (kEventMaskRange | kEventMaskTouch | kEventMaskPosition),
                g_contacts[aim_cid].x, g_contacts[aim_cid].y, 0.0, 0.0, 0.0,
                false, false, 0);
            if (up_child) {
                if (p_SetFloatValue) {
                    p_SetFloatValue(up_child, kFieldMajorRadius, 0.0);
                    p_SetFloatValue(up_child, kFieldMinorRadius, 0.0);
                }
                p_AppendEvent(parent, up_child, 0);
                CFRelease(up_child);
                appended++;
            }
            g_contacts[aim_cid].active = 0;
            g_aim.active = 0;
            g_aim.cid_idx = (uint8_t)((g_aim.cid_idx + 1) & 3);
            g_aim.pending_recenter = 0;
            g_aim.carry_dx = 0;
            g_aim.carry_dy = 0;
            g_aim.frac_dx = 0.0;
            g_aim.frac_dy = 0.0;
            g_aim.aim_x = g_aim.anchor_x;
            g_aim.aim_y = g_aim.anchor_y;
            g_aim.post_recenter_nudge_ticks = 0;
        } else {
            if (fire_down && (g_aim.pending_dx != 0 || g_aim.pending_dy != 0)) {
                double fdx = (double)g_aim.pending_dx * g_aim.sens_x;
                double fdy = (double)g_aim.pending_dy * g_aim.sens_y * (g_aim.invert_y ? -1.0 : 1.0);
                double nx_aim = g_aim.aim_x + fdx;
                double ny_aim = g_aim.aim_y + fdy;
                if (nx_aim >= g_aim.move_min_x + 0.01 && nx_aim <= g_aim.move_max_x - 0.01 &&
                    ny_aim >= g_aim.move_min_y + 0.01 && ny_aim <= g_aim.move_max_y - 0.01 &&
                    fabs(fdx) <= 0.18 && fabs(fdy) <= 0.14) {
                    g_aim.aim_x = nx_aim;
                    g_aim.aim_y = ny_aim;
                    double fnx = 0.0, fny = 0.0;
                    map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &fnx, &fny);
                    g_contacts[aim_cid].x = fnx;
                    g_contacts[aim_cid].y = fny;
                    g_aim.pending_dx = 0;
                    g_aim.pending_dy = 0;
                    g_aim.frac_dx = 0.0;
                    g_aim.frac_dy = 0.0;
                    g_aim.last_move_ticks = t0;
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
    uint8_t primary_cid = kAimCidPool[g_aim.cid_idx & 3];
    uint8_t lifted_cid = 0;
    double ux = 0.0, uy = 0.0;
    for (int k = 0; k < 4; k++) {
        uint8_t c = kAimCidPool[k];
        if (g_contacts[c].active) {
            if (lifted_cid == 0 || c == primary_cid) {
                lifted_cid = c;
                ux = g_contacts[c].x;
                uy = g_contacts[c].y;
            }
            g_contacts[c].active = 0;
        }
    }
    if (!g_aim.active && lifted_cid == 0) return;
    if (lifted_cid == 0) {
        lifted_cid = primary_cid;
        ux = g_contacts[lifted_cid].x;
        uy = g_contacts[lifted_cid].y;
    }
    g_aim.active = 0;
    g_aim.cid_idx = (uint8_t)((g_aim.cid_idx + 1) & 3);
    dispatch_unified_snapshot_locked(0, lifted_cid, ux, uy);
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
            g_aim.carry_dx = 0;
            g_aim.carry_dy = 0;
            g_aim.has_cum = 0;
            g_aim.pending_recenter = 0;
            g_aim.frac_dx = 0.0;
            g_aim.frac_dy = 0.0;
        } else {
            if (session_changed) {
                lift_ondevice_aim_locked();
                g_aim.has_cum = 0;
                g_aim.pending_dx = 0;
                g_aim.pending_dy = 0;
                g_aim.carry_dx = 0;
                g_aim.carry_dy = 0;
                g_aim.pending_recenter = 0;
                g_aim.frac_dx = 0.0;
                g_aim.frac_dy = 0.0;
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
            if (fabs(g_aim.vsync_phase_ms - phase_ms) > 0.05) {
                g_aim.skip_next_jitter = 1;
            }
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
        g_aim.carry_dx = 0;
        g_aim.carry_dy = 0;
        g_aim.has_cum = 0;
        g_aim.pending_recenter = 0;
        g_aim.frac_dx = 0.0;
        g_aim.frac_dy = 0.0;
    } else if (sub == 0x05) {
        // Nháy chuột tức thì kiểu BlueStacks: nhấc ngón aim ngay, xóa tồn/carry/frac & tái căn tâm,
        // GIỮ NGUYÊN phiên aim enabled, last_cum_dx/dy, WASD và các nút combat đang giữ.
        if (g_aim.active) {
            lift_ondevice_aim_locked();
        }
        g_aim.pending_dx = 0;
        g_aim.pending_dy = 0;
        g_aim.carry_dx = 0;
        g_aim.carry_dy = 0;
        g_aim.frac_dx = 0.0;
        g_aim.frac_dy = 0.0;
        g_aim.pending_recenter = 0;
        g_aim.aim_x = g_aim.anchor_x;
        g_aim.aim_y = g_aim.anchor_y;
        g_aim.post_recenter_nudge_ticks = 0;
    } else if (sub == 0x04 && len >= 48) {
        // Gói cấu hình nóng tham số runtime (<4B11f> hoặc <4B12f>) — không reset phiên hay nhấc ngón
        uint8_t mode = buf[2];
        if (mode > 5) mode = 5;
        uint8_t flags2 = buf[3];
        double v_max_step_x = (double)read_f32_le(buf + 4);
        double v_max_step_y = (double)read_f32_le(buf + 8);
        double v_carry_cap = (double)read_f32_le(buf + 12);
        double v_carry_decay = (double)read_f32_le(buf + 16);
        double v_edge_margin = (double)read_f32_le(buf + 20);
        double v_safe_min_x = (double)read_f32_le(buf + 24);
        double v_move_up_ms = (double)read_f32_le(buf + 28);
        double v_up_down_ms = (double)read_f32_le(buf + 32);
        double v_down_move_ms = (double)read_f32_le(buf + 36);
        double v_idle_margin = (double)read_f32_le(buf + 40);
        double v_idle_ms = (double)read_f32_le(buf + 44);
        double v_smooth_alpha = (len >= 52) ? (double)read_f32_le(buf + 48) : g_aim.smooth_alpha;
        double v_anti_boost = (len >= 56) ? (double)read_f32_le(buf + 52) : g_aim.anti_boost;

        if (v_max_step_x <= 0.0) v_max_step_x = 0.0;
        else {
            if (v_max_step_x < 0.04) v_max_step_x = 0.04;
            if (v_max_step_x > 0.60) v_max_step_x = 0.60;
        }
        if (v_max_step_y <= 0.0) v_max_step_y = 0.0;
        else {
            if (v_max_step_y < 0.04) v_max_step_y = 0.04;
            if (v_max_step_y > 0.50) v_max_step_y = 0.50;
        }
        if (v_carry_cap < 0.0) v_carry_cap = 0.0;
        if (v_carry_cap > 600.0) v_carry_cap = 600.0;
        if (v_carry_decay < 0.0) v_carry_decay = 0.0;
        if (v_carry_decay > 1.0) v_carry_decay = 1.0;
        if (v_edge_margin < 0.0) v_edge_margin = 0.0;
        if (v_edge_margin > 0.15) v_edge_margin = 0.15;
        if (v_safe_min_x < 0.30) v_safe_min_x = 0.30;
        if (v_safe_min_x > 0.85) v_safe_min_x = 0.85;
        if (v_move_up_ms < 0.0) v_move_up_ms = 0.0;
        if (v_move_up_ms > 4.0) v_move_up_ms = 4.0;
        if (v_up_down_ms < 0.2) v_up_down_ms = 0.2;
        if (v_up_down_ms > 6.0) v_up_down_ms = 6.0;
        if (v_down_move_ms < 0.3) v_down_move_ms = 0.3;
        if (v_down_move_ms > 6.0) v_down_move_ms = 6.0;
        if (v_idle_margin < 0.0) v_idle_margin = 0.0;
        if (v_idle_margin > 0.40) v_idle_margin = 0.40;
        if (v_idle_ms < 0.0) v_idle_ms = 0.0;
        if (v_idle_ms > 2000.0) v_idle_ms = 2000.0;
        if (v_smooth_alpha < 0.0) v_smooth_alpha = 0.0;
        if (v_smooth_alpha > 0.75) v_smooth_alpha = 0.75;
        if (v_anti_boost < 0.0) v_anti_boost = 0.0;
        if (v_anti_boost > 0.65) v_anti_boost = 0.65;

        g_aim.handoff_mode = mode;
        g_aim.flags2 = flags2;
        g_aim.max_step_x = v_max_step_x;
        g_aim.max_step_y = v_max_step_y;
        g_aim.carry_cap = (int32_t)llround(v_carry_cap);
        g_aim.carry_decay = v_carry_decay;
        g_aim.edge_margin = v_edge_margin;
        g_aim.safe_min_x = v_safe_min_x;
        g_aim.move_up_gap_ms = v_move_up_ms;
        g_aim.up_down_gap_ms = v_up_down_ms;
        g_aim.down_move_gap_ms = v_down_move_ms;
        g_aim.idle_edge_margin = v_idle_margin;
        g_aim.idle_edge_ms = v_idle_ms;
        g_aim.smooth_alpha = v_smooth_alpha;
        g_aim.anti_boost = v_anti_boost;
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

static int has_fire_finger_locked(void) {
    return g_contacts[3].active ? 1 : 0;
}

static void compute_initial_spawn_locked(int32_t fresh_dx, int32_t fresh_dy, double *out_x, double *out_y) {
    double safe_min_x = fmax(g_aim.box_min_x, g_aim.safe_min_x);
    double safe_max_x = fmax(safe_min_x + 0.05, g_aim.box_max_x);
    double x = g_aim.anchor_x;
    if (g_aim.directional_recenter && abs(fresh_dx) >= 8) {
        x = (fresh_dx > 0) ? (safe_min_x + 0.008) : (safe_max_x - 0.008);
    }
    if (x < safe_min_x) x = safe_min_x;
    if (x > safe_max_x) x = safe_max_x;

    double y = g_aim.anchor_y;
    if (g_aim.directional_recenter && abs(fresh_dy) >= 6) {
        int32_t eff_dy = g_aim.invert_y ? -fresh_dy : fresh_dy;
        double y_lo = g_aim.box_min_y + 0.04;
        double y_hi = g_aim.box_max_y - 0.04;
        if (y_hi > y_lo + 0.05) {
            if (eff_dy < 0) {
                y = fmin(y_hi, 0.78);
            } else {
                y = fmax(y_lo, 0.14);
            }
        }
    }
    if (y < g_aim.box_min_y) y = g_aim.box_min_y;
    if (y > g_aim.box_max_y) y = g_aim.box_max_y;

    *out_x = x;
    *out_y = y;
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
        printf("[duonglinkd v1.2.9] Đã kích hoạt Mach Real-Time (120Hz THREAD_TIME_CONSTRAINT_POLICY) cho luồng aim.\n");
        fflush(stdout);
    }
}

static void compute_recenter_target_locked(
    double dx,
    double dy,
    int recenter_x,
    int recenter_y,
    double *out_x,
    double *out_y
) {
    double safe_min_x = fmax(g_aim.box_min_x, g_aim.safe_min_x);
    double safe_max_x = fmax(safe_min_x + 0.05, g_aim.box_max_x);
    double new_x = g_aim.aim_x;
    double new_y = g_aim.aim_y;
    if (g_aim.directional_recenter) {
        if (recenter_x) {
            new_x = (dx > 0.0) ? (safe_min_x + 0.005) : (safe_max_x - 0.005);
        }
        if (recenter_y) {
            new_y = (dy > 0.0) ? (g_aim.box_min_y + 0.01) : (g_aim.box_max_y - 0.01);
        }
    } else {
        new_x = g_aim.anchor_x;
        new_y = g_aim.anchor_y;
    }
    if (new_x < safe_min_x) new_x = safe_min_x;
    if (new_x > safe_max_x) new_x = safe_max_x;
    if (new_y < g_aim.box_min_y) new_y = g_aim.box_min_y;
    if (new_y > g_aim.box_max_y) new_y = g_aim.box_max_y;
    *out_x = new_x;
    *out_y = new_y;
}

static void recenter_end_of_frame_locked(
    double dx,
    double dy,
    int recenter_x,
    int recenter_y,
    uint64_t pre_up_gap_ticks,
    uint64_t up_down_gap_ticks
) {
    if (pre_up_gap_ticks > 0) {
        pthread_mutex_unlock(&g_touch_lock);
        mach_wait_until(mach_absolute_time() + pre_up_gap_ticks);
        pthread_mutex_lock(&g_touch_lock);
        if (!g_aim.enabled || !g_aim.active) return;
    }

    double new_x = g_aim.aim_x;
    double new_y = g_aim.aim_y;
    compute_recenter_target_locked(dx, dy, recenter_x, recenter_y, &new_x, &new_y);

    lift_ondevice_aim_locked();

    pthread_mutex_unlock(&g_touch_lock);
    mach_wait_until(mach_absolute_time() + up_down_gap_ticks);

    pthread_mutex_lock(&g_touch_lock);
    if (!g_aim.enabled) return;

    g_aim.aim_x = new_x;
    g_aim.aim_y = new_y;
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

static void recenter_overlap_locked(
    double dx,
    double dy,
    int recenter_x,
    int recenter_y,
    uint64_t up_down_gap_ticks
) {
    double new_x = g_aim.aim_x;
    double new_y = g_aim.aim_y;
    compute_recenter_target_locked(dx, dy, recenter_x, recenter_y, &new_x, &new_y);

    uint8_t old_cid = kAimCidPool[g_aim.cid_idx & 3];
    double old_nx = g_contacts[old_cid].x;
    double old_ny = g_contacts[old_cid].y;
    uint8_t old_was_active = g_contacts[old_cid].active;

    g_aim.cid_idx = (uint8_t)((g_aim.cid_idx + 1) & 3);
    uint8_t new_cid = kAimCidPool[g_aim.cid_idx & 3];
    g_aim.aim_x = new_x;
    g_aim.aim_y = new_y;
    double nnx = 0.0, nny = 0.0;
    map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &nnx, &nny);
    g_contacts[new_cid].active = 1;
    g_contacts[new_cid].contact_id = new_cid;
    g_contacts[new_cid].x = nnx;
    g_contacts[new_cid].y = nny;
    g_aim.active = 1;
    g_aim.post_recenter_nudge_ticks = 1;
    dispatch_unified_snapshot_locked(new_cid, 0, 0.0, 0.0);

    if (old_was_active && old_cid != new_cid) {
        pthread_mutex_unlock(&g_touch_lock);
        mach_wait_until(mach_absolute_time() + up_down_gap_ticks);
        pthread_mutex_lock(&g_touch_lock);
        if (!g_aim.enabled) return;
        g_contacts[old_cid].active = 0;
        dispatch_unified_snapshot_locked(0, old_cid, old_nx, old_ny);
    }
}

static void *aim_vsync_thread(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    enable_mach_realtime_aim();

    uint64_t next_tick = mach_absolute_time();
    while (g_running) {
        double interval_ns = g_aim.vsync_120hz ? 8333333.0 : 16666667.0;
        double ideal_ms = interval_ns / 1e6;
        uint64_t interval_ticks = ns_to_ticks(interval_ns);

        uint64_t vs = g_last_vsync_ticks;
        uint64_t tgt = g_next_refresh_ticks;
        uint64_t now = mach_absolute_time();
        uint64_t min_ahead = now + ns_to_ticks(2000000.0);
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
            while (anchor <= min_ahead) {
                anchor += interval_ticks;
            }
            next_tick = anchor;
        } else {
            next_tick += interval_ticks;
            if (next_tick <= min_ahead || ticks_to_ms(next_tick - now) > 25.0) {
                next_tick = now + interval_ticks;
            }
        }

        mach_wait_until(next_tick);
        if (!g_running) break;

        uint64_t wake_ticks = mach_absolute_time();

        pthread_mutex_lock(&g_touch_lock);
        if (!g_aim.enabled) {
            g_aim.last_wake_ticks = wake_ticks;
            pthread_mutex_unlock(&g_touch_lock);
            continue;
        }

        if (wake_ticks > next_tick && ticks_to_ms(wake_ticks - next_tick) > 2.5) {
            g_aim.tel_late_ticks++;
        }
        if (g_aim.last_wake_ticks != 0 && wake_ticks > g_aim.last_wake_ticks) {
            if (g_aim.skip_next_jitter) {
                g_aim.skip_next_jitter = 0;
            } else {
                double wake_dt_ms = ticks_to_ms(wake_ticks - g_aim.last_wake_ticks);
                if (wake_dt_ms < 50.0) {
                    double jitter_us = fabs(wake_dt_ms - ideal_ms) * 1000.0;
                    uint32_t j_us = (jitter_us > 65535.0) ? 65535u : (uint32_t)jitter_us;
                    if (j_us > g_aim.tel_vsync_jitter_us) g_aim.tel_vsync_jitter_us = j_us;
                }
            }
        }
        g_aim.last_wake_ticks = wake_ticks;

        uint64_t move_up_gap_ticks = ns_to_ticks(g_aim.move_up_gap_ms * 1e6);
        uint64_t up_down_gap_ticks = ns_to_ticks(g_aim.up_down_gap_ms * 1e6);
        uint64_t down_move_gap_ticks = ns_to_ticks(g_aim.down_move_gap_ms * 1e6);
        uint8_t mode = g_aim.handoff_mode;
        int32_t cap = g_aim.carry_cap;
        double decay = ((g_aim.flags2 & 0x01) != 0) ? g_aim.carry_decay : 1.0;

        int32_t fresh_dx = g_aim.pending_dx;
        int32_t fresh_dy = g_aim.pending_dy;
        g_aim.pending_dx = 0;
        g_aim.pending_dy = 0;

        // Xả phần dư cũ nếu chuột đã đảo chiều để không kéo trôi ngược hướng
        int rev_hit = 0;
        if (fresh_dx != 0 && g_aim.carry_dx != 0 && ((fresh_dx > 0) != (g_aim.carry_dx > 0))) {
            g_aim.carry_dx = 0;
            rev_hit = 1;
        }
        if (fresh_dy != 0 && g_aim.carry_dy != 0 && ((fresh_dy > 0) != (g_aim.carry_dy > 0))) {
            g_aim.carry_dy = 0;
            rev_hit = 1;
        }
        if (rev_hit) g_aim.tel_carry_reversals++;

        int32_t raw_dx = fresh_dx + g_aim.carry_dx;
        int32_t raw_dy = fresh_dy + g_aim.carry_dy;
        g_aim.carry_dx = 0;
        g_aim.carry_dy = 0;
        uint64_t tick_now = mach_absolute_time();

        // Xả phần dư làm mượt nếu chuột đảo chiều để đổi hướng tức thì
        if (fresh_dx != 0 && g_aim.frac_dx != 0.0 && ((fresh_dx > 0) != (g_aim.frac_dx > 0.0))) {
            g_aim.frac_dx = 0.0;
        }
        if (fresh_dy != 0 && g_aim.frac_dy != 0.0 && ((fresh_dy > 0) != (g_aim.frac_dy > 0.0))) {
            g_aim.frac_dy = 0.0;
        }

        int has_frac_tail = (g_aim.smooth_alpha > 0.01 && (fabs(g_aim.frac_dx) >= 1.5 || fabs(g_aim.frac_dy) >= 1.5));
        if (raw_dx == 0 && raw_dy == 0 && !has_frac_tail) {
            g_aim.frac_dx = 0.0;
            g_aim.frac_dy = 0.0;
            if (g_aim.active
                && g_aim.idle_edge_ms > 0.0
                && !has_fire_finger_locked()
                && ticks_to_ms(tick_now - g_aim.last_move_ticks) >= g_aim.idle_edge_ms
                && (fabs(g_aim.aim_x - g_aim.anchor_x) >= g_aim.idle_edge_margin ||
                    fabs(g_aim.aim_y - g_aim.anchor_y) >= 0.15 ||
                    g_aim.aim_y <= g_aim.move_min_y + 0.20 ||
                    g_aim.aim_y >= g_aim.move_max_y - 0.20)) {
                lift_ondevice_aim_locked();
                g_aim.pending_recenter = 0;
            }
            pthread_mutex_unlock(&g_touch_lock);
            continue;
        }

        // Mode 4 (Split-Tick Zero-Dead-Frame): tách riêng DOWN khi recenter hoặc xoay/vẩy lớn (>= 8 counts);
        // khi nhích vi chỉnh nhẹ (< 8 counts) sau lúc nghỉ thì gửi DOWN -> MOVE ngay để không trễ nhịp đầu.
        if (!g_aim.active && mode == 4 && (g_aim.pending_recenter != 0 || abs(fresh_dx) >= 8 || abs(fresh_dy) >= 8)) {
            g_aim.pending_dx += fresh_dx;
            g_aim.pending_dy += fresh_dy;
            g_aim.carry_dx = raw_dx - fresh_dx;
            g_aim.carry_dy = raw_dy - fresh_dy;
            if (g_aim.pending_recenter) {
                g_aim.aim_x = g_aim.recenter_target_x;
                g_aim.aim_y = g_aim.recenter_target_y;
                g_aim.post_recenter_nudge_ticks = 1;
                g_aim.pending_recenter = 0;
            } else {
                compute_initial_spawn_locked(fresh_dx, fresh_dy, &g_aim.aim_x, &g_aim.aim_y);
                g_aim.post_recenter_nudge_ticks = 0;
            }
            uint8_t cid = kAimCidPool[g_aim.cid_idx & 3];
            double nx = 0.0, ny = 0.0;
            map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &nx, &ny);
            g_contacts[cid].active = 1;
            g_contacts[cid].contact_id = cid;
            g_contacts[cid].x = nx;
            g_contacts[cid].y = ny;
            g_aim.active = 1;
            g_aim.last_move_ticks = tick_now;
            dispatch_unified_snapshot_locked(cid, 0, 0.0, 0.0);
            pthread_mutex_unlock(&g_touch_lock);
            continue;
        }

        uint32_t abs_fdx = (uint32_t)(fresh_dx >= 0 ? fresh_dx : -fresh_dx);
        uint32_t abs_fdy = (uint32_t)(fresh_dy >= 0 ? fresh_dy : -fresh_dy);
        if (abs_fdx > g_aim.tel_max_raw_dx) g_aim.tel_max_raw_dx = abs_fdx;
        if (abs_fdy > g_aim.tel_max_raw_dy) g_aim.tel_max_raw_dy = abs_fdy;
        g_aim.tel_sum_abs_dx += abs_fdx;
        g_aim.tel_sum_abs_dy += abs_fdy;

        g_aim.last_move_ticks = tick_now;

        double total_x = (double)raw_dx + g_aim.frac_dx;
        double total_y = (double)raw_dy + g_aim.frac_dy;
        double emit_x = total_x;
        double emit_y = total_y;
        if (g_aim.smooth_alpha > 0.01 && abs(raw_dx) < 18 && abs(raw_dy) < 18) {
            double keep = 1.0 - g_aim.smooth_alpha;
            emit_x = total_x * keep;
            emit_y = total_y * keep;
            double rem_fx = total_x - emit_x;
            double rem_fy = total_y - emit_y;
            if (rem_fx > 250.0) rem_fx = 250.0; else if (rem_fx < -250.0) rem_fx = -250.0;
            if (rem_fy > 250.0) rem_fy = 250.0; else if (rem_fy < -250.0) rem_fy = -250.0;
            g_aim.frac_dx = rem_fx;
            g_aim.frac_dy = rem_fy;
        } else {
            g_aim.frac_dx = 0.0;
            g_aim.frac_dy = 0.0;
        }

        double step_emit_x = emit_x;
        double step_emit_y = emit_y;
        double dx = emit_x * g_aim.sens_x;
        double dy = emit_y * g_aim.sens_y * (g_aim.invert_y ? -1.0 : 1.0);

        // Làm đều toàn dải (Centered Linearizer): nâng vùng di hẹp + kìm vùng vẩy rộng quanh pivot_pt
        // Liên tục C0/C1, bảo toàn 100% góc kéo chéo, không dồn carry, tốc độ trung bình = 1.0x.
        if (g_aim.anti_boost > 0.001) {
            double sx_pt = (g_aim.orientation == 1 || g_aim.orientation == 2) ? 896.0 : 414.0;
            double sy_pt = (g_aim.orientation == 1 || g_aim.orientation == 2) ? 414.0 : 896.0;
            double vx_pt = dx * sx_pt;
            double vy_pt = dy * sy_pt;
            double mag_pt = hypot(vx_pt, vy_pt);
            if (mag_pt > 1e-6) {
                double pivot_pt = g_aim.vsync_120hz ? 5.5 : 11.0;
                double min_pt = g_aim.vsync_120hz ? 1.2 : 2.4;
                double eff_pt = (mag_pt < min_pt) ? min_pt : mag_pt;
                double comp = pow(eff_pt / pivot_pt, -g_aim.anti_boost);
                dx *= comp;
                dy *= comp;
                step_emit_x *= comp;
                step_emit_y *= comp;
            }
        }

        // Bảo toàn góc vẩy & tách giới hạn bước ngang/dọc từ cấu hình nóng
        double max_sx = g_aim.max_step_x;
        double max_sy = g_aim.max_step_y;
        double scale = 1.0;
        if (max_sx > 0.0 && fabs(dx) > max_sx) {
            scale = fmin(scale, max_sx / fabs(dx));
        }
        if (max_sy > 0.0 && fabs(dy) > max_sy) {
            scale = fmin(scale, max_sy / fabs(dy));
        }
        if (scale < 1.0) {
            g_aim.tel_step_clips++;
            double used_x = step_emit_x * scale;
            double used_y = step_emit_y * scale;
            int32_t rem_dx = (int32_t)llround((step_emit_x - used_x) * decay);
            int32_t rem_dy = (int32_t)llround((step_emit_y - used_y) * decay);
            int32_t next_cdx = g_aim.carry_dx + rem_dx;
            int32_t next_cdy = g_aim.carry_dy + rem_dy;
            if (next_cdx > cap) next_cdx = cap; else if (next_cdx < -cap) next_cdx = -cap;
            if (next_cdy > cap) next_cdy = cap; else if (next_cdy < -cap) next_cdy = -cap;
            g_aim.carry_dx = next_cdx;
            g_aim.carry_dy = next_cdy;
            uint32_t c_mag = (uint32_t)(abs(next_cdx) > abs(next_cdy) ? abs(next_cdx) : abs(next_cdy));
            if (c_mag > g_aim.tel_carry_peak) g_aim.tel_carry_peak = c_mag;
            step_emit_x = used_x;
            step_emit_y = used_y;
            dx *= scale;
            dy *= scale;
        }

        if (!g_aim.active) {
            if (g_aim.pending_recenter) {
                g_aim.aim_x = g_aim.recenter_target_x;
                g_aim.aim_y = g_aim.recenter_target_y;
                g_aim.post_recenter_nudge_ticks = 1;
                g_aim.pending_recenter = 0;
            } else {
                compute_initial_spawn_locked(fresh_dx, fresh_dy, &g_aim.aim_x, &g_aim.aim_y);
                g_aim.post_recenter_nudge_ticks = 0;
            }
            uint8_t cid = kAimCidPool[g_aim.cid_idx & 3];
            double nx = 0.0, ny = 0.0;
            map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &nx, &ny);
            g_contacts[cid].active = 1;
            g_contacts[cid].contact_id = cid;
            g_contacts[cid].x = nx;
            g_contacts[cid].y = ny;
            g_aim.active = 1;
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
            g_aim.tel_edge_overshoots++;
            double t_edge = 1.0;
            if (dx > 1e-9 && target_x > g_aim.move_max_x) {
                t_edge = fmin(t_edge, fmax(0.0, (g_aim.move_max_x - g_aim.aim_x) / dx));
            } else if (dx < -1e-9 && target_x < g_aim.move_min_x) {
                t_edge = fmin(t_edge, fmax(0.0, (g_aim.move_min_x - g_aim.aim_x) / dx));
            }
            if (dy > 1e-9 && target_y > g_aim.move_max_y) {
                t_edge = fmin(t_edge, fmax(0.0, (g_aim.move_max_y - g_aim.aim_y) / dy));
            } else if (dy < -1e-9 && target_y < g_aim.move_min_y) {
                t_edge = fmin(t_edge, fmax(0.0, (g_aim.move_min_y - g_aim.aim_y) / dy));
            }
            uint64_t pre_up_gap = move_up_gap_ticks;
            if (t_edge > 0.05) {
                g_aim.aim_x += dx * t_edge;
                g_aim.aim_y += dy * t_edge;
                uint8_t ecid = kAimCidPool[g_aim.cid_idx & 3];
                double enx = 0.0, eny = 0.0;
                map_orientation_pt(g_aim.aim_x, g_aim.aim_y, g_aim.orientation, &enx, &eny);
                g_contacts[ecid].active = 1;
                g_contacts[ecid].contact_id = ecid;
                g_contacts[ecid].x = enx;
                g_contacts[ecid].y = eny;
                dispatch_unified_snapshot_locked(0, 0, 0.0, 0.0);
                g_aim.tel_aim_moves++;
                pthread_mutex_unlock(&g_touch_lock);

                if (move_up_gap_ticks > 0) {
                    mach_wait_until(mach_absolute_time() + move_up_gap_ticks);
                }

                pthread_mutex_lock(&g_touch_lock);
                if (!g_aim.enabled) {
                    pthread_mutex_unlock(&g_touch_lock);
                    continue;
                }
                pre_up_gap = 0;
            } else {
                t_edge = 0.0;
            }

            // Bảo toàn 100% quãng đường còn lại khi đụng mép (không cắt bỏ bằng carry_decay)
            int32_t rem_raw_dx = (int32_t)llround(step_emit_x * (1.0 - t_edge));
            int32_t rem_raw_dy = (int32_t)llround(step_emit_y * (1.0 - t_edge));
            int32_t next_cdx = g_aim.carry_dx + rem_raw_dx;
            int32_t next_cdy = g_aim.carry_dy + rem_raw_dy;
            if (next_cdx > cap) next_cdx = cap; else if (next_cdx < -cap) next_cdx = -cap;
            if (next_cdy > cap) next_cdy = cap; else if (next_cdy < -cap) next_cdy = -cap;
            g_aim.carry_dx = next_cdx;
            g_aim.carry_dy = next_cdy;
            uint32_t c_mag = (uint32_t)(abs(next_cdx) > abs(next_cdy) ? abs(next_cdx) : abs(next_cdy));
            if (c_mag > g_aim.tel_carry_peak) g_aim.tel_carry_peak = c_mag;

            g_aim.tel_aim_recenters++;
            if (hit_x) g_aim.tel_recenters_x++;
            if (hit_y) g_aim.tel_recenters_y++;
            if (mode == 0 || mode == 2 || mode == 4 || mode == 5) {
                compute_recenter_target_locked(dx, dy, hit_x, hit_y, &g_aim.recenter_target_x, &g_aim.recenter_target_y);
                g_aim.pending_recenter = 1;
                lift_ondevice_aim_locked();
            } else if (mode == 3) {
                recenter_overlap_locked(dx, dy, hit_x, hit_y, up_down_gap_ticks);
            } else {
                recenter_end_of_frame_locked(dx, dy, hit_x, hit_y, pre_up_gap, up_down_gap_ticks);
            }
            pthread_mutex_unlock(&g_touch_lock);
            continue;
        }

        double nudge_x = 0.0, nudge_y = 0.0;
        if (g_aim.post_recenter_nudge_ticks > 0) {
            g_aim.post_recenter_nudge_ticks--;
            if (g_aim.post_recenter_nudge_ticks == 0 && g_aim.recenter_nudge > 0.0) {
                double aspect = ((g_aim.flags2 & 0x02) != 0 && (g_aim.orientation == 1 || g_aim.orientation == 2))
                    ? (896.0 / 414.0)
                    : 1.0;
                double dx_pt = dx * aspect;
                double dy_pt = dy;
                double mag_pt = hypot(dx_pt, dy_pt);
                if (mag_pt > 1e-9) {
                    double speed_scale = (fabs(dx) < 0.015) ? 0.5 : ((fabs(dx) >= 0.025) ? 1.15 : 1.0);
                    double eff_nudge = g_aim.recenter_nudge * speed_scale;
                    nudge_x = (dx_pt / mag_pt) * eff_nudge;
                    nudge_y = (dy_pt / mag_pt) * (eff_nudge * aspect);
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
        g_aim.tel_aim_moves++;

        double em = g_aim.edge_margin;
        if (em > 0.0) {
            int near_x = (dx > 1e-6 && target_x >= g_aim.move_max_x - em) ||
                         (dx < -1e-6 && target_x <= g_aim.move_min_x + em);
            int near_y = (dy > 1e-6 && target_y >= g_aim.move_max_y - em) ||
                         (dy < -1e-6 && target_y <= g_aim.move_min_y + em);
            int is_subtick1 = 1;
            if (g_aim.vsync_120hz && (mode == 4 || mode == 5) && tgt != 0 && tgt > wake_ticks && ticks_to_ms(tgt - wake_ticks) > 9.0) {
                is_subtick1 = 0;
            }
            if ((near_x || near_y) && !((mode == 4 || mode == 5) && g_aim.vsync_120hz && !is_subtick1)) {
                g_aim.tel_aim_recenters++;
                if (near_x) g_aim.tel_recenters_x++;
                if (near_y) g_aim.tel_recenters_y++;
                if (mode == 0 || mode == 2 || mode == 4 || mode == 5) {
                    compute_recenter_target_locked(dx, dy, near_x, near_y, &g_aim.recenter_target_x, &g_aim.recenter_target_y);
                    g_aim.pending_recenter = 1;
                    if (move_up_gap_ticks > 0) {
                        pthread_mutex_unlock(&g_touch_lock);
                        mach_wait_until(mach_absolute_time() + move_up_gap_ticks);
                        pthread_mutex_lock(&g_touch_lock);
                    }
                    if (g_aim.enabled && g_aim.active) {
                        lift_ondevice_aim_locked();
                    }
                } else if (mode == 3) {
                    if (move_up_gap_ticks > 0) {
                        pthread_mutex_unlock(&g_touch_lock);
                        mach_wait_until(mach_absolute_time() + move_up_gap_ticks);
                        pthread_mutex_lock(&g_touch_lock);
                    }
                    if (g_aim.enabled && g_aim.active) {
                        recenter_overlap_locked(dx, dy, near_x, near_y, up_down_gap_ticks);
                    }
                } else {
                    recenter_end_of_frame_locked(dx, dy, near_x, near_y, move_up_gap_ticks, up_down_gap_ticks);
                }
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

static inline void write_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v & 0xFF);
    dst[1] = (uint8_t)((v >> 8) & 0xFF);
}

static inline void write_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xFF);
    dst[1] = (uint8_t)((v >> 8) & 0xFF);
    dst[2] = (uint8_t)((v >> 16) & 0xFF);
    dst[3] = (uint8_t)((v >> 24) & 0xFF);
}

static inline uint16_t clamp_u16(uint32_t v) {
    return (v > 65535u) ? 65535u : (uint16_t)v;
}

static void build_pong_bytes(const uint8_t *ping_payload, uint8_t pong[50]) {
    pong[0] = 0x05;
    pong[1] = 0x03; // Extended telemetry v3 (50 byte)
    pong[2] = (uint8_t)(((g_vsync_callbacks > 0) ? 0x01 : 0x00) | (g_mach_rt_ok ? 0x02 : 0x00));
    pong[3] = 0x12; // Giao thức v1.2.9 FINAL (BlueStacks Flick Reset 0x06/0x05 + Auto-Reset Fire UP)
    memcpy(pong + 4, ping_payload + 4, 4);

    uint16_t max_us16 = clamp_u16(g_ping_max_us);
    uint16_t coal16 = clamp_u16(g_ping_coalesced);
    g_ping_max_us = 0;
    g_ping_coalesced = 0;

    pthread_mutex_lock(&g_touch_lock);
    uint16_t t_moves = clamp_u16(g_aim.tel_aim_moves);
    uint16_t t_rec = clamp_u16(g_aim.tel_aim_recenters);
    uint16_t t_rec_x = clamp_u16(g_aim.tel_recenters_x);
    uint16_t t_rec_y = clamp_u16(g_aim.tel_recenters_y);
    uint16_t t_over = clamp_u16(g_aim.tel_edge_overshoots);
    uint16_t t_clip = clamp_u16(g_aim.tel_step_clips);
    uint16_t t_cpeak = clamp_u16(g_aim.tel_carry_peak);
    uint16_t t_crev = clamp_u16(g_aim.tel_carry_reversals);
    uint16_t t_jit = clamp_u16(g_aim.tel_vsync_jitter_us);
    uint16_t t_mdx = clamp_u16(g_aim.tel_max_raw_dx);
    uint16_t t_mdy = clamp_u16(g_aim.tel_max_raw_dy);
    uint16_t t_late = clamp_u16(g_aim.tel_late_ticks);
    uint16_t t_ax = (uint16_t)llround(clamp01(g_aim.aim_x) * 65535.0);
    uint16_t t_ay = (uint16_t)llround(clamp01(g_aim.aim_y) * 65535.0);
    uint8_t t_mode = g_aim.handoff_mode;
    uint8_t t_hz = g_aim.vsync_120hz ? 120 : 60;
    uint32_t t_sdx = g_aim.tel_sum_abs_dx;
    uint32_t t_sdy = g_aim.tel_sum_abs_dy;

    g_aim.tel_aim_moves = 0;
    g_aim.tel_aim_recenters = 0;
    g_aim.tel_recenters_x = 0;
    g_aim.tel_recenters_y = 0;
    g_aim.tel_edge_overshoots = 0;
    g_aim.tel_step_clips = 0;
    g_aim.tel_carry_peak = 0;
    g_aim.tel_carry_reversals = 0;
    g_aim.tel_vsync_jitter_us = 0;
    g_aim.tel_max_raw_dx = 0;
    g_aim.tel_max_raw_dy = 0;
    g_aim.tel_late_ticks = 0;
    g_aim.tel_sum_abs_dx = 0;
    g_aim.tel_sum_abs_dy = 0;
    pthread_mutex_unlock(&g_touch_lock);

    write_u16_le(pong + 8, max_us16);
    write_u16_le(pong + 10, coal16);
    write_u16_le(pong + 12, t_moves);
    write_u16_le(pong + 14, t_rec);
    write_u16_le(pong + 16, t_over);
    write_u16_le(pong + 18, t_clip);
    write_u16_le(pong + 20, t_cpeak);
    write_u16_le(pong + 22, t_crev);
    write_u16_le(pong + 24, t_jit);
    write_u16_le(pong + 26, t_mdx);
    write_u16_le(pong + 28, t_mdy);
    write_u16_le(pong + 30, t_late);
    write_u16_le(pong + 32, t_ax);
    write_u16_le(pong + 34, t_ay);
    pong[36] = t_mode;
    pong[37] = t_hz;
    write_u32_le(pong + 38, t_sdx);
    write_u32_le(pong + 42, t_sdy);
    write_u16_le(pong + 46, t_rec_x);
    write_u16_le(pong + 48, t_rec_y);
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


int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    mach_timebase_info(&g_timebase);
    setpriority(PRIO_PROCESS, 0, -20);
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    memset(g_contacts, 0, sizeof(g_contacts));
    memset(&g_aim, 0, sizeof(g_aim));
    g_aim.vsync_phase_ms = -5.0;
    g_aim.handoff_mode = 5; // 120Hz Prime-Handover
    g_aim.flags2 = 0x03;    // adaptive_carry + aspect_nudge
    g_aim.max_step_x = 0.28;
    g_aim.max_step_y = 0.18;
    g_aim.carry_cap = 180;
    g_aim.carry_decay = 0.85;
    g_aim.edge_margin = 0.030;
    g_aim.safe_min_x = 0.56;
    g_aim.move_up_gap_ms = 0.4;
    g_aim.up_down_gap_ms = 0.8;
    g_aim.down_move_gap_ms = 1.0;
    g_aim.idle_edge_margin = 0.18;
    g_aim.idle_edge_ms = 90.0;
    g_aim.smooth_alpha = 0.0;
    g_aim.anti_boost = 0.25;

    if (load_iokit_symbols() != 0) {
        return 1;
    }

    int srv_tcp = socket(AF_INET, SOCK_STREAM, 0);
    if (srv_tcp < 0) {
        perror("[duonglinkd v1.2.0] socket TCP");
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
        perror("[duonglinkd v1.2.0] bind TCP :19876");
        close(srv_tcp);
        return 1;
    }
    if (listen(srv_tcp, 2) != 0) {
        perror("[duonglinkd v1.2.0] listen TCP");
        close(srv_tcp);
        return 1;
    }

    pthread_t vsync_tid, aim_tid;
    pthread_create(&vsync_tid, NULL, vsync_observer_thread, NULL);
    pthread_detach(vsync_tid);
    pthread_create(&aim_tid, NULL, aim_vsync_thread, NULL);
    pthread_detach(aim_tid);

    printf("[duonglinkd v1.2.5] Sẵn sàng thuần cáp USB (127.0.0.1:%d, Speed-Scaled Nudge + 1.0ms Prime-Handover).\n", DUONGLINK_TCP_PORT);
    fflush(stdout);

    int cli_tcp = -1;
    uint8_t tcp_next_buf[MAX_PAYLOAD];
    uint16_t tcp_next_len = 0;
    int tcp_has_next = 0;

    while (g_running) {
        if (cli_tcp >= 0 && tcp_has_next) {
            tcp_has_next = 0;
            if (tcp_next_len >= 8 && tcp_next_buf[0] == 0x05) {
                uint8_t pong[50];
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
                printf("[duonglinkd v1.2.0] Đã kết nối Windows qua cáp USB.\n");
                fflush(stdout);
            }
        }

        if (cli_tcp >= 0 && FD_ISSET(cli_tcp, &rfds)) {
            uint8_t cur_buf[MAX_PAYLOAD];
            uint16_t cur_len = 0;
            if (recv_tcp_frame(cli_tcp, cur_buf, &cur_len) != 0) {
                close_client_and_release(&cli_tcp, &tcp_has_next);
                printf("[duonglinkd v1.2.0] Ngắt cáp USB — đã nhả toàn bộ điểm chạm.\n");
                fflush(stdout);
                continue;
            }

            if (cur_len >= 8 && cur_buf[0] == 0x05) {
                uint8_t pong[50];
                build_pong_bytes(cur_buf, pong);
                (void)send(cli_tcp, pong, sizeof(pong), 0);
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
                        uint8_t pong[50];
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
                        uint8_t pong[50];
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
