/*
 * duonglinkd v1.1.4 — Pure USB-Cable On-Device VSync Aim (0x06) + Multi-Touch IOHIDEvent (0x04)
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
    int32_t carry_dx;
    int32_t carry_dy;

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
        fprintf(stderr, "[duonglinkd v1.1.4] Không nạp được IOKit.framework\n");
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
        fprintf(stderr, "[duonglinkd v1.1.4] Thiếu symbol IOHIDEvent trong IOKit\n");
        return -1;
    }
    g_hid_client = p_ClientCreate(kCFAllocatorDefault);
    if (!g_hid_client) {
        fprintf(stderr, "[duonglinkd v1.1.4] IOHIDEventSystemClientCreate trả về NULL (kiểm tra entitlements)\n");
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

    // Giữ nguyên ngón aim hiện có trong snapshot nút combat; toàn bộ delta rê tâm do aim_vsync_thread điều phối đúng nhịp VSync
    if (include_aim && aim_cid < MAX_CONTACTS && g_contacts[aim_cid].active) {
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
            g_aim.carry_dx = 0;
            g_aim.carry_dy = 0;
            g_aim.has_cum = 0;
        } else {
            if (session_changed) {
                lift_ondevice_aim_locked();
                g_aim.has_cum = 0;
                g_aim.pending_dx = 0;
                g_aim.pending_dy = 0;
                g_aim.carry_dx = 0;
                g_aim.carry_dy = 0;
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
        g_aim.carry_dx = 0;
        g_aim.carry_dy = 0;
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
    policy.period = (uint32_t)ns_to_ticks(16666667.0);     // Chu kỳ 60 Hz (16.667 ms)
    policy.computation = (uint32_t)ns_to_ticks(1000000.0); // Ngân sách 1.0 ms
    policy.constraint = (uint32_t)ns_to_ticks(3000000.0);  // Hạn chót 3.0 ms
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
        printf("[duonglinkd v1.1.4] Đã kích hoạt Mach Real-Time (THREAD_TIME_CONSTRAINT_POLICY) cho luồng aim.\n");
        fflush(stdout);
    }
}

static void *aim_vsync_thread(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    enable_mach_realtime_aim();

    uint64_t next_tick = mach_absolute_time();
    uint64_t move_up_gap_ticks = ns_to_ticks(400000.0);   // 0.4 ms MOVE -> UP
    uint64_t up_down_gap_ticks = ns_to_ticks(800000.0);   // 0.8 ms UP -> DOWN
    uint64_t down_move_gap_ticks = ns_to_ticks(800000.0); // 0.8 ms DOWN -> MOVE (khởi tạo)
    while (g_running) {
        double interval_ns = g_aim.vsync_120hz ? 8333333.0 : 16666667.0;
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

        pthread_mutex_lock(&g_touch_lock);
        if (!g_aim.enabled) {
            pthread_mutex_unlock(&g_touch_lock);
            continue;
        }

        int32_t fresh_dx = g_aim.pending_dx;
        int32_t fresh_dy = g_aim.pending_dy;
        g_aim.pending_dx = 0;
        g_aim.pending_dy = 0;

        // Xả phần dư cũ nếu chuột đã đảo chiều để không kéo trôi ngược hướng
        if (fresh_dx != 0 && g_aim.carry_dx != 0 && ((fresh_dx > 0) != (g_aim.carry_dx > 0))) {
            g_aim.carry_dx = 0;
        }
        if (fresh_dy != 0 && g_aim.carry_dy != 0 && ((fresh_dy > 0) != (g_aim.carry_dy > 0))) {
            g_aim.carry_dy = 0;
        }
        int32_t raw_dx = fresh_dx + g_aim.carry_dx;
        int32_t raw_dy = fresh_dy + g_aim.carry_dy;
        g_aim.carry_dx = 0;
        g_aim.carry_dy = 0;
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
        int32_t step_raw_dx = raw_dx;
        int32_t step_raw_dy = raw_dy;
        double dx = (double)raw_dx * g_aim.sens_x;
        double dy = (double)raw_dy * g_aim.sens_y * (g_aim.invert_y ? -1.0 : 1.0);

        // Bảo toàn góc vẩy & giới hạn vận tốc riêng từng trục (chặn Free Fire kích gia tốc vuốt dọc vọt trần)
        double max_step_x = 0.14;
        double max_step_y = 0.085;
        double scale = 1.0;
        if (fabs(dx) > max_step_x) {
            scale = fmin(scale, max_step_x / fabs(dx));
        }
        if (fabs(dy) > max_step_y) {
            scale = fmin(scale, max_step_y / fabs(dy));
        }
        if (scale < 1.0) {
            int32_t used_dx = (int32_t)llround((double)raw_dx * scale);
            int32_t used_dy = (int32_t)llround((double)raw_dy * scale);
            int32_t rem_dx = raw_dx - used_dx;
            int32_t rem_dy = raw_dy - used_dy;
            int32_t cap = 220;
            int32_t next_cdx = g_aim.carry_dx + rem_dx;
            int32_t next_cdy = g_aim.carry_dy + rem_dy;
            if (next_cdx > cap) next_cdx = cap; else if (next_cdx < -cap) next_cdx = -cap;
            if (next_cdy > cap) next_cdy = cap; else if (next_cdy < -cap) next_cdy = -cap;
            g_aim.carry_dx = next_cdx;
            g_aim.carry_dy = next_cdy;
            step_raw_dx = used_dx;
            step_raw_dy = used_dy;
            dx *= scale;
            dy *= scale;
        }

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
            // 1. Đi nốt đoạn tuyến tính tới sát mép trước khi nhấc ngón để không hụt hành trình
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
                pthread_mutex_unlock(&g_touch_lock);

                mach_wait_until(mach_absolute_time() + move_up_gap_ticks);

                pthread_mutex_lock(&g_touch_lock);
                if (!g_aim.enabled) {
                    pthread_mutex_unlock(&g_touch_lock);
                    continue;
                }
            } else {
                t_edge = 0.0;
            }

            // 2. Hoàn trả chính xác phần raw counts chưa dùng sang carry_dx/dy (0% mất hành trình)
            int32_t rem_raw_dx = (int32_t)llround((double)step_raw_dx * (1.0 - t_edge));
            int32_t rem_raw_dy = (int32_t)llround((double)step_raw_dy * (1.0 - t_edge));
            int32_t cap = 220;
            int32_t next_cdx = g_aim.carry_dx + rem_raw_dx;
            int32_t next_cdy = g_aim.carry_dy + rem_raw_dy;
            if (next_cdx > cap) next_cdx = cap; else if (next_cdx < -cap) next_cdx = -cap;
            if (next_cdy > cap) next_cdy = cap; else if (next_cdy < -cap) next_cdy = -cap;
            g_aim.carry_dx = next_cdx;
            g_aim.carry_dy = next_cdy;

            double saved_x = g_aim.aim_x;
            double saved_y = g_aim.aim_y;
            lift_ondevice_aim_locked();
            pthread_mutex_unlock(&g_touch_lock);

            mach_wait_until(mach_absolute_time() + up_down_gap_ticks);

            pthread_mutex_lock(&g_touch_lock);
            if (!g_aim.enabled) {
                pthread_mutex_unlock(&g_touch_lock);
                continue;
            }

            double new_x = saved_x;
            double new_y = saved_y;
            double bw = g_aim.box_max_x - g_aim.box_min_x;
            double bh = g_aim.box_max_y - g_aim.box_min_y;
            if (g_aim.directional_recenter) {
                if (hit_x) {
                    new_x = (dx > 0.0) ? (g_aim.box_min_x + bw * 0.06) : (g_aim.box_max_x - bw * 0.06);
                }
                if (hit_y) {
                    new_y = (dy > 0.0) ? (g_aim.box_min_y + bh * 0.06) : (g_aim.box_max_y - bh * 0.06);
                }
            } else {
                new_x = g_aim.anchor_x;
                new_y = g_aim.anchor_y;
            }
            // Đặt ngón mới (DOWN) luôn nằm an toàn trong nửa phải [box_min..box_max] để không chạm vào WASD/Fire
            if (new_x < g_aim.box_min_x) new_x = g_aim.box_min_x;
            if (new_x > g_aim.box_max_x) new_x = g_aim.box_max_x;
            if (new_y < g_aim.box_min_y) new_y = g_aim.box_min_y;
            if (new_y > g_aim.box_max_y) new_y = g_aim.box_max_y;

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
            // Tách khung (Frame-Separated Handoff): để MOVE của ngón mới chạy sạch ở nhịp VSync tiếp theo
            continue;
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

        // Recenter đón đầu sau MOVE (Proactive Post-Move Recenter):
        // Thực hiện trọn vẹn 100% MOVE của khung hình hiện tại trước, rồi mới nhấc & đặt ngón mới
        // trước nhịp VSync kế tiếp -> không khựng 1 frame và không dồn bước 2x.
        double margin = 0.06;
        int near_x = (dx > 1e-6 && target_x >= g_aim.move_max_x - margin) ||
                     (dx < -1e-6 && target_x <= g_aim.move_min_x + margin);
        int near_y = (dy > 1e-6 && target_y >= g_aim.move_max_y - margin) ||
                     (dy < -1e-6 && target_y <= g_aim.move_min_y + margin);
        if (near_x || near_y) {
            pthread_mutex_unlock(&g_touch_lock);
            mach_wait_until(mach_absolute_time() + move_up_gap_ticks);

            pthread_mutex_lock(&g_touch_lock);
            if (!g_aim.enabled || !g_aim.active) {
                pthread_mutex_unlock(&g_touch_lock);
                continue;
            }
            double saved_x = g_aim.aim_x;
            double saved_y = g_aim.aim_y;
            lift_ondevice_aim_locked();
            pthread_mutex_unlock(&g_touch_lock);

            mach_wait_until(mach_absolute_time() + up_down_gap_ticks);

            pthread_mutex_lock(&g_touch_lock);
            if (!g_aim.enabled) {
                pthread_mutex_unlock(&g_touch_lock);
                continue;
            }
            double new_x = saved_x;
            double new_y = saved_y;
            double bw = g_aim.box_max_x - g_aim.box_min_x;
            double bh = g_aim.box_max_y - g_aim.box_min_y;
            if (g_aim.directional_recenter) {
                if (near_x) {
                    new_x = (dx > 0.0) ? (g_aim.box_min_x + bw * 0.06) : (g_aim.box_max_x - bw * 0.06);
                }
                if (near_y) {
                    new_y = (dy > 0.0) ? (g_aim.box_min_y + bh * 0.06) : (g_aim.box_max_y - bh * 0.06);
                }
            } else {
                new_x = g_aim.anchor_x;
                new_y = g_aim.anchor_y;
            }
            if (new_x < g_aim.box_min_x) new_x = g_aim.box_min_x;
            if (new_x > g_aim.box_max_x) new_x = g_aim.box_max_x;
            if (new_y < g_aim.box_min_y) new_y = g_aim.box_min_y;
            if (new_y > g_aim.box_max_y) new_y = g_aim.box_max_y;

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
    pong[2] = (uint8_t)(((g_vsync_callbacks > 0) ? 0x01 : 0x00) | (g_mach_rt_ok ? 0x02 : 0x00));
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
    g_aim.vsync_phase_ms = -2.0;

    if (load_iokit_symbols() != 0) {
        return 1;
    }

    int srv_tcp = socket(AF_INET, SOCK_STREAM, 0);
    if (srv_tcp < 0) {
        perror("[duonglinkd v1.1.4] socket TCP");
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
        perror("[duonglinkd v1.1.4] bind TCP :19876");
        close(srv_tcp);
        return 1;
    }
    if (listen(srv_tcp, 2) != 0) {
        perror("[duonglinkd v1.1.4] listen TCP");
        close(srv_tcp);
        return 1;
    }

    pthread_t vsync_tid, aim_tid;
    pthread_create(&vsync_tid, NULL, vsync_observer_thread, NULL);
    pthread_detach(vsync_tid);
    pthread_create(&aim_tid, NULL, aim_vsync_thread, NULL);
    pthread_detach(aim_tid);

    printf("[duonglinkd v1.1.4] Sẵn sàng thuần cáp USB (127.0.0.1:%d, VSync +4.0ms, 5-ngón).\n", DUONGLINK_TCP_PORT);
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
                printf("[duonglinkd v1.1.4] Đã kết nối Windows qua cáp USB.\n");
                fflush(stdout);
            }
        }

        if (cli_tcp >= 0 && FD_ISSET(cli_tcp, &rfds)) {
            uint8_t cur_buf[MAX_PAYLOAD];
            uint16_t cur_len = 0;
            if (recv_tcp_frame(cli_tcp, cur_buf, &cur_len) != 0) {
                close_client_and_release(&cli_tcp, &tcp_has_next);
                printf("[duonglinkd v1.1.4] Ngắt cáp USB — đã nhả toàn bộ điểm chạm.\n");
                fflush(stdout);
                continue;
            }

            if (cur_len >= 8 && cur_buf[0] == 0x05) {
                uint8_t pong[12];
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
