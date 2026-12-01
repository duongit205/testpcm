/*
 * duonglinkd v0.8.0 — On-Device VSync-Locked Aim Engine (0x06) + Multi-Touch IOHIDEvent (0x04) + H.264 (:19878)
 * Dành cho iPhone 11 iOS 16.1.1 (Dopamine roothide).
 *
 * Kiến trúc mới v0.8.0:
 *   - Chuyển toàn bộ bộ máy rê tâm 1:1 tuyến tính sang chạy trực tiếp trên iPhone (C/ARM64):
 *       + Windows bắn gói Raw-Delta tích lũy 12 byte (0x06/0x02) qua UDP trực tiếp (:19877) ngay khi chuột nhích.
 *       + Luồng aim_vsync_thread chạy ở QOS_CLASS_USER_INTERACTIVE (PRIO -20), khóa pha vào CADisplayLink VSync
 *         (dự phòng mach_wait_until phần cứng 120 Hz / 8.333 ms chính xác micro-giây).
 *       + Đổi ngón khi chạm mép (UP -> 1.2ms -> DOWN -> 1.5ms -> MOVE + nudge) xử lý hoàn toàn nội bộ trên iPhone,
 *         không còn trễ mạng hay lệch pha khung hình 1-3-1.
 *       + Ghép nhất quán với toàn bộ phím combat (0x04: WASD, LMB, RMB, Space, C, R...) dưới mutex chung.
 *   - Giữ nguyên 100% tương thích ngược gói 0x04, ping 0x05, TCP :19876 và kênh chiếu H.264 :19878.
 */

#import <Foundation/Foundation.h>
#import <objc/message.h>
#import <CoreVideo/CoreVideo.h>
#import <CoreMedia/CoreMedia.h>
#import <VideoToolbox/VideoToolbox.h>
#include <pthread.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <math.h>
#include <mach/mach_time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread/qos.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#define DUONGLINK_TCP_PORT 19876
#define DUONGLINK_UDP_PORT 19877
#define DUONGLINK_VIDEO_PORT 19878
#define CAPTURE_WIDTH 828
#define CAPTURE_HEIGHT 1792
#define DEFAULT_VIDEO_FPS 60
#define DEFAULT_VIDEO_BITRATE_KBPS 6000
#define MAX_CONTACTS 16
#define MAX_PAYLOAD 512
#define UDP_HDR_LEN 8
#define UDP_WATCHDOG_MS 2000.0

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

// Hằng số IOHIDDigitizer chuẩn của Apple IOKit (đã xác minh ổn định)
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

// Trạng thái bộ máy rê tâm trực tiếp trên iPhone (0x06)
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
    uint32_t recenters;
    uint32_t aim_ticks;
    uint32_t delta_pkts;
    int post_recenter_nudge_ticks;
} OnDeviceAimState;

static OnDeviceAimState g_aim;

// Mốc VSync phần cứng từ CADisplayLink (nếu WindowServer phát nhịp)
static volatile uint64_t g_last_vsync_ticks = 0;
static volatile uint32_t g_vsync_callbacks = 0;

// Thống kê độ trễ & khoảng trống nhận gói trên iPhone
static uint32_t g_stat_dispatched = 0;
static uint32_t g_stat_coalesced = 0;
static uint32_t g_stat_dup_drop = 0;
static uint32_t g_stat_spikes_20ms = 0;
static double g_stat_max_rx_gap_ms = 0.0;
static double g_stat_sum_ms = 0.0;
static double g_stat_max_ms = 0.0;
static uint32_t g_ping_max_us = 0;
static uint32_t g_ping_coalesced = 0;
static const char *g_active_mode = "IDLE";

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
        fprintf(stderr, "[duonglinkd] Không nạp được IOKit.framework\n");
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
        fprintf(stderr, "[duonglinkd] Thiếu symbol IOHIDEvent trong IOKit\n");
        return -1;
    }
    g_hid_client = p_ClientCreate(kCFAllocatorDefault);
    if (!g_hid_client) {
        fprintf(stderr, "[duonglinkd] IOHIDEventSystemClientCreate trả về NULL (kiểm tra entitlements)\n");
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

// Bơm snapshot hiện tại của toàn bộ g_contacts[] (+ tùy chọn 1 ngón DOWN hoặc 1 ngón UP)
// Phải giữ g_touch_lock trước khi gọi.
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
    g_stat_dispatched++;
    g_stat_sum_ms += dms;
    if (dms > g_stat_max_ms) g_stat_max_ms = dms;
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
        uint8_t phase = c[1];
        if (phase != 2) return 0;
    }
    return 1;
}

static void dispatch_report(const uint8_t *buf, size_t len) {
    if (len < 4) return;
    uint8_t report_id = buf[0];
    uint8_t flags = buf[1];
    uint8_t count = buf[2];
    if (report_id != 0x04) return;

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

    // Luôn đính kèm ngón rê tâm on-device đang chạm để nút combat không bao giờ làm đứt ngón aim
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
        g_stat_dispatched++;
        g_stat_sum_ms += dms;
        if (dms > g_stat_max_ms) g_stat_max_ms = dms;
        uint32_t dus = (uint32_t)(dms * 1000.0);
        if (dus > g_ping_max_us) g_ping_max_us = dus;
    }
    CFRelease(parent);
    pthread_mutex_unlock(&g_touch_lock);
}

// ============================================================================
// Xử lý gói 0x06 (On-Device VSync-Locked Aim Engine)
//   sub=0x01 (56B): Cấu hình/bật/reset bộ máy rê tâm trên iPhone
//   sub=0x02 (12B): Raw mouse cumulative delta (int32 cum_dx, int32 cum_dy)
//   sub=0x03 (4B) : Nhả ngón aim & tắt bộ máy on-device
// ============================================================================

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
            if (session_changed) {
                printf("[duonglinkd v0.8.0 AIM] Bật On-Device VSync Aim (%s, sid=%u, sens=%.6f/%.6f, bounds=[%.2f..%.2f, %.2f..%.2f])\n",
                       vsync_120 ? "120Hz" : "60Hz", new_sid, sens_x, sens_y, mmin_x, mmax_x, mmin_y, mmax_y);
                fflush(stdout);
            }
        }
    } else if (sub == 0x02 && len >= 12) {
        if (g_aim.enabled) {
            uint8_t sid = buf[2];
            if (sid == g_aim.session_id) {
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
                g_aim.delta_pkts++;
            }
        }
    } else if (sub == 0x03) {
        lift_ondevice_aim_locked();
        g_aim.enabled = 0;
        g_aim.pending_dx = 0;
        g_aim.pending_dy = 0;
        g_aim.has_cum = 0;
    }

    pthread_mutex_unlock(&g_touch_lock);
}

// ============================================================================
// Quan sát nhịp VSync phần cứng qua CADisplayLink (an toàn, tự dự phòng nếu headless)
// ============================================================================

@interface DLVSyncObserver : NSObject
- (void)onVSync:(id)link;
@end

@implementation DLVSyncObserver
- (void)onVSync:(id)link {
    (void)link;
    g_last_vsync_ticks = mach_absolute_time();
    g_vsync_callbacks++;
}
@end

static void *vsync_observer_thread(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    @autoreleasepool {
        dlopen("/System/Library/Frameworks/QuartzCore.framework/QuartzCore", RTLD_LAZY);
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

static void *aim_vsync_thread(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);

    uint64_t next_tick = mach_absolute_time();
    uint64_t up_down_gap_ticks = ns_to_ticks(1200000.0);   // 1.2 ms UP -> DOWN
    uint64_t down_move_gap_ticks = ns_to_ticks(1500000.0); // 1.5 ms DOWN -> MOVE
    uint64_t vsync_phase_offset = ns_to_ticks(400000.0);   // +0.4 ms sau VSync

    while (g_running) {
        double interval_ns = g_aim.vsync_120hz ? 8333333.0 : 16666667.0;
        uint64_t interval_ticks = ns_to_ticks(interval_ns);

        // Khóa pha mềm vào nhịp CADisplayLink VSync nếu đang có tín hiệu tươi (< 40 ms)
        uint64_t vs = g_last_vsync_ticks;
        uint64_t now = mach_absolute_time();
        if (vs != 0 && now >= vs && ticks_to_ms(now - vs) < 40.0) {
            uint64_t anchor = vs + vsync_phase_offset;
            uint64_t k = (now >= anchor) ? ((now - anchor) / interval_ticks + 1) : 0;
            next_tick = anchor + k * interval_ticks;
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
            // Chỉ tự nhả ngón aim khi rảnh >= 400ms, không có phím combat nào và đang sát mép (< 6%)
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

        // Chặn bước vẩy cực đại 1 tick tránh vượt toàn khung hình
        if (dx > 0.16) dx = 0.16; else if (dx < -0.16) dx = -0.16;
        if (dy > 0.16) dy = 0.16; else if (dy < -0.16) dy = -0.16;

        // Nếu ngón aim chưa chạm xuống, đặt DOWN tại anchor_x/y rồi chờ 1.5 ms cục bộ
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
            // Đổi ngón nội bộ ngay trên iPhone (UP -> 1.2ms -> DOWN -> 1.5ms -> MOVE + nudge)
            lift_ondevice_aim_locked();
            g_aim.recenters++;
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
            g_aim.post_recenter_nudge_ticks = 2;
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

        // Bù touch-slop mượt vào nhịp MOVE thứ 2 sau đổi ngón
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
        g_aim.aim_ticks++;
        dispatch_unified_snapshot_locked(0, 0, 0.0, 0.0);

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
    pong[2] = (g_vsync_callbacks > 0) ? 1 : 0; // bit0=1 báo Windows biết CADisplayLink VSync đã khóa
    pong[3] = 0x08; // protocol version 0.8 (hỗ trợ 0x06 On-Device Aim)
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

static void maybe_print_stats(uint64_t *stat_start) {
    uint64_t now = mach_absolute_time();
    if (ticks_to_ms(now - *stat_start) >= 2000.0) {
        if (g_stat_dispatched > 0 || g_stat_coalesced > 0 || g_stat_dup_drop > 0 || g_aim.delta_pkts > 0) {
            double avg = g_stat_dispatched ? (g_stat_sum_ms / g_stat_dispatched) : 0.0;
            const char *vs_str = (g_vsync_callbacks > 0) ? "CADisplayLink" : "Mach120Hz";
            printf("[duonglinkd v0.8.0] 2s (%s|%s): disp=%u aim=%u rec=%u delta_rx=%u coal=%u dup=%u avg=%.2fms max=%.2fms\n",
                   g_active_mode, vs_str, g_stat_dispatched, g_aim.aim_ticks, g_aim.recenters,
                   g_aim.delta_pkts, g_stat_coalesced, g_stat_dup_drop, avg, g_stat_max_ms);
            fflush(stdout);
        }
        g_stat_dispatched = 0;
        g_stat_coalesced = 0;
        g_stat_dup_drop = 0;
        g_stat_spikes_20ms = 0;
        g_stat_max_rx_gap_ms = 0.0;
        g_stat_sum_ms = 0.0;
        g_stat_max_ms = 0.0;
        g_aim.aim_ticks = 0;
        g_aim.delta_pkts = 0;
        *stat_start = now;
    }
}

static int parse_udp_datagram(
    const uint8_t *raw, ssize_t raw_len,
    uint32_t *out_seq, const uint8_t **out_payload, uint16_t *out_plen
) {
    if (raw_len < UDP_HDR_LEN + 4) return 0;
    if (raw[0] != 'D' || raw[1] != 'L') return 0;
    uint32_t seq = (uint32_t)raw[4]
                 | ((uint32_t)raw[5] << 8)
                 | ((uint32_t)raw[6] << 16)
                 | ((uint32_t)raw[7] << 24);
    uint16_t plen = (uint16_t)(raw_len - UDP_HDR_LEN);
    if (plen > MAX_PAYLOAD) return 0;
    *out_seq = seq;
    *out_payload = raw + UDP_HDR_LEN;
    *out_plen = plen;
    return 1;
}


// ============================================================================
// Kênh chiếu màn hình H.264 phần cứng (VideoToolbox + CARenderServerRenderDisplay)
// Chạy trên luồng nền riêng (ưu tiên thấp hơn cảm ứng), lắng nghe TCP :19878.
// Khi không có máy Windows kết nối vào :19878, luồng ngủ trong accept() (0% CPU).
// ============================================================================

typedef void (*fn_CARenderServerRenderDisplay)(
    kern_return_t a, CFStringRef b, IOSurfaceRef surface, int x, int y);

typedef struct {
    int sock;
    volatile int broken;
    uint64_t frames_sent;
    uint64_t bytes_sent;
    uint64_t frames_skipped;
    uint8_t *tx_buf;
    size_t tx_cap;
} VideoClientCtx;

static int send_all_video(int fd, const uint8_t *buf, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(fd, buf + sent, len - sent, 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            return -1;
        }
        sent += (size_t)n;
    }
    return 0;
}

static int tx_ensure_cap(VideoClientCtx *ctx, size_t need) {
    if (need <= ctx->tx_cap) return 0;
    size_t new_cap = ctx->tx_cap ? ctx->tx_cap : 131072;
    while (new_cap < need) new_cap *= 2;
    uint8_t *p = (uint8_t *)realloc(ctx->tx_buf, new_cap);
    if (!p) return -1;
    ctx->tx_buf = p;
    ctx->tx_cap = new_cap;
    return 0;
}

static void vt_h264_output_callback(
    void *outputCallbackRefCon,
    void *sourceFrameRefCon,
    OSStatus status,
    VTEncodeInfoFlags infoFlags,
    CMSampleBufferRef sampleBuffer)
{
    (void)sourceFrameRefCon;
    (void)infoFlags;
    VideoClientCtx *ctx = (VideoClientCtx *)outputCallbackRefCon;
    if (!ctx || ctx->broken || status != noErr || !sampleBuffer) return;
    if (!CMSampleBufferDataIsReady(sampleBuffer)) return;

    static const uint8_t start_code[4] = {0x00, 0x00, 0x00, 0x01};

    // Gom toan bo 1 khung (4B length BE + SPS/PPS + cac NALU) vao 1 bo dem duy nhat -> 1 lan send()
    size_t pos = 4; // danh 4 byte dau ghi do dai payload (big-endian)

    BOOL is_keyframe = YES;
    CFArrayRef attachments = CMSampleBufferGetSampleAttachmentsArray(sampleBuffer, false);
    if (attachments && CFArrayGetCount(attachments) > 0) {
        CFDictionaryRef dict = (CFDictionaryRef)CFArrayGetValueAtIndex(attachments, 0);
        CFBooleanRef not_sync = (CFBooleanRef)CFDictionaryGetValue(dict, kCMSampleAttachmentKey_NotSync);
        if (not_sync && CFBooleanGetValue(not_sync)) {
            is_keyframe = NO;
        }
    }

    if (is_keyframe) {
        CMFormatDescriptionRef fmt = CMSampleBufferGetFormatDescription(sampleBuffer);
        if (fmt) {
            const uint8_t *sps = NULL, *pps = NULL;
            size_t sps_len = 0, pps_len = 0;
            if (CMVideoFormatDescriptionGetH264ParameterSetAtIndex(fmt, 0, &sps, &sps_len, NULL, NULL) == noErr &&
                CMVideoFormatDescriptionGetH264ParameterSetAtIndex(fmt, 1, &pps, &pps_len, NULL, NULL) == noErr) {
                if (tx_ensure_cap(ctx, pos + 8 + sps_len + pps_len) != 0) {
                    ctx->broken = 1;
                    return;
                }
                memcpy(ctx->tx_buf + pos, start_code, 4); pos += 4;
                memcpy(ctx->tx_buf + pos, sps, sps_len); pos += sps_len;
                memcpy(ctx->tx_buf + pos, start_code, 4); pos += 4;
                memcpy(ctx->tx_buf + pos, pps, pps_len); pos += pps_len;
            }
        }
    }

    CMBlockBufferRef block = CMSampleBufferGetDataBuffer(sampleBuffer);
    if (!block) return;

    size_t total_len = 0;
    char *data_ptr = NULL;
    if (CMBlockBufferGetDataPointer(block, 0, NULL, &total_len, &data_ptr) != kCMBlockBufferNoErr || !data_ptr) {
        return;
    }

    if (tx_ensure_cap(ctx, pos + total_len + 64) != 0) {
        ctx->broken = 1;
        return;
    }

    size_t offset = 0;
    while (offset + 4 <= total_len) {
        uint32_t nal_len = 0;
        memcpy(&nal_len, data_ptr + offset, 4);
        nal_len = ntohl(nal_len);
        offset += 4;
        if (nal_len == 0 || offset + nal_len > total_len) break;
        if (tx_ensure_cap(ctx, pos + 4 + nal_len) != 0) {
            ctx->broken = 1;
            return;
        }
        memcpy(ctx->tx_buf + pos, start_code, 4); pos += 4;
        memcpy(ctx->tx_buf + pos, data_ptr + offset, nal_len); pos += nal_len;
        offset += nal_len;
    }

    if (pos <= 4) return;
    uint32_t payload_be = htonl((uint32_t)(pos - 4));
    memcpy(ctx->tx_buf, &payload_be, 4);

    if (send_all_video(ctx->sock, ctx->tx_buf, pos) != 0) {
        ctx->broken = 1;
        return;
    }
    ctx->bytes_sent += pos;
    ctx->frames_sent++;
}

static void read_client_video_config(int cli_fd, int *out_w, int *out_h, int *out_fps, int *out_kbps) {
    *out_w = CAPTURE_WIDTH;
    *out_h = CAPTURE_HEIGHT;
    *out_fps = DEFAULT_VIDEO_FPS;
    *out_kbps = DEFAULT_VIDEO_BITRATE_KBPS;

    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(cli_fd, &rfds);
    struct timeval tv = {0, 250000}; // cho toi da 250 ms goi cau hinh DLVC tu Windows
    if (select(cli_fd + 1, &rfds, NULL, NULL, &tv) <= 0) {
        return;
    }

    uint8_t cfg[16];
    size_t got = 0;
    while (got < sizeof(cfg)) {
        ssize_t n = recv(cli_fd, cfg + got, sizeof(cfg) - got, 0);
        if (n <= 0) return;
        got += (size_t)n;
    }
    if (memcmp(cfg, "DLVC", 4) != 0) {
        return;
    }
    uint16_t w = (uint16_t)((cfg[4] << 8) | cfg[5]);
    uint16_t h = (uint16_t)((cfg[6] << 8) | cfg[7]);
    uint16_t fps = (uint16_t)((cfg[8] << 8) | cfg[9]);
    uint16_t kbps = (uint16_t)((cfg[10] << 8) | cfg[11]);

    if (w >= 240 && w <= 1280 && h >= 480 && h <= 2688) {
        // Dam bao chia het cho 2 cho H.264
        *out_w = (int)(w & ~1u);
        *out_h = (int)(h & ~1u);
    }
    if (fps >= 15 && fps <= 60) {
        *out_fps = (int)fps;
    }
    if (kbps >= 1000 && kbps <= 20000) {
        *out_kbps = (int)kbps;
    }
}

static CVPixelBufferRef create_iosurface_pb(int w, int h, CVReturn *out_err) {
    // Khong ep BytesPerRowAlignment=64 de 828x1792 (828*4=3312) va 1080x2336 khong bi loi -6661 tren iOS 16
    NSDictionary *attrs_list[2] = {
        @{
            (id)kCVPixelBufferIOSurfacePropertiesKey: @{ @"IOSurfaceIsGlobal": @YES },
        },
        @{
            (id)kCVPixelBufferIOSurfacePropertiesKey: @{},
        },
    };
    CVReturn last_r = kCVReturnError;
    for (int a = 0; a < 2; a++) {
        CVPixelBufferRef pb = NULL;
        CVReturn r = CVPixelBufferCreate(
            kCFAllocatorDefault,
            w,
            h,
            kCVPixelFormatType_32BGRA,
            (__bridge CFDictionaryRef)attrs_list[a],
            &pb);
        last_r = r;
        if (r == kCVReturnSuccess && pb && CVPixelBufferGetIOSurface(pb)) {
            if (out_err) *out_err = kCVReturnSuccess;
            return pb;
        }
        if (pb) CVPixelBufferRelease(pb);
    }
    if (out_err) *out_err = last_r;
    return NULL;
}

static void stream_video_to_client(int cli_fd, fn_CARenderServerRenderDisplay p_RenderDisplay) {
    int one = 1;
    setsockopt(cli_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
    setsockopt(cli_fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    int sndbuf = 131072;
    setsockopt(cli_fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    struct timeval tv;
    tv.tv_sec = 2;
    tv.tv_usec = 0;
    setsockopt(cli_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    int out_w = CAPTURE_WIDTH, out_h = CAPTURE_HEIGHT, target_fps = DEFAULT_VIDEO_FPS, bitrate_kbps = DEFAULT_VIDEO_BITRATE_KBPS;
    read_client_video_config(cli_fd, &out_w, &out_h, &target_fps, &bitrate_kbps);

    // 1. Tao cap_pool TRUOC khi gui DLV1; uu tien 828x1792 full-frame, tu du phong 832x1792 hoac 640x1384 neu loi
    int cap_w = CAPTURE_WIDTH, cap_h = CAPTURE_HEIGHT;
    const int cap_candidates[3][2] = {
        {CAPTURE_WIDTH, CAPTURE_HEIGHT},
        {832, 1792},
        {640, 1384},
    };
    CVPixelBufferRef cap_pool[3] = {NULL, NULL, NULL};
    CVPixelBufferRef out_pool[3] = {NULL, NULL, NULL};
    VTPixelTransferSessionRef xfer = NULL;
    CVReturn pb_err = kCVReturnError;
    int cap_ok = 0;

    for (int c = 0; c < 3 && !cap_ok; c++) {
        int cw = cap_candidates[c][0];
        int ch = cap_candidates[c][1];
        int ok = 1;
        for (int i = 0; i < 3; i++) {
            cap_pool[i] = create_iosurface_pb(cw, ch, &pb_err);
            if (!cap_pool[i]) {
                ok = 0;
                break;
            }
        }
        if (ok) {
            cap_w = cw;
            cap_h = ch;
            cap_ok = 1;
        } else {
            printf("[duonglinkd v0.8.0 VIDEO] cap_pool %dx%d that bai (CVReturn=%d), thu muc ke tiep...\n",
                   cw, ch, (int)pb_err);
            fflush(stdout);
            for (int j = 0; j < 3; j++) {
                if (cap_pool[j]) { CVPixelBufferRelease(cap_pool[j]); cap_pool[j] = NULL; }
            }
        }
    }
    if (!cap_ok) {
        printf("[duonglinkd v0.8.0 VIDEO] Loi tao cap_pool o moi muc (CVReturn=%d)\n", (int)pb_err);
        fflush(stdout);
        return;
    }

    int need_scale = (out_w != cap_w || out_h != cap_h);
    if (need_scale) {
        OSStatus xst = VTPixelTransferSessionCreate(kCFAllocatorDefault, &xfer);
        if (xst != noErr || !xfer) {
            printf("[duonglinkd v0.8.0 VIDEO] VTPixelTransferSessionCreate loi (%d) -> encode truc tiep %dx%d\n",
                   (int)xst, cap_w, cap_h);
            fflush(stdout);
            xfer = NULL;
            need_scale = 0;
            out_w = cap_w;
            out_h = cap_h;
        } else {
            VTSessionSetProperty(xfer, kVTPixelTransferPropertyKey_ScalingMode, kVTScalingMode_Normal);
            int out_ok = 1;
            for (int i = 0; i < 3; i++) {
                out_pool[i] = create_iosurface_pb(out_w, out_h, &pb_err);
                if (!out_pool[i]) {
                    out_ok = 0;
                    break;
                }
            }
            if (!out_ok) {
                printf("[duonglinkd v0.8.0 VIDEO] out_pool %dx%d loi (%d) -> encode truc tiep %dx%d\n",
                       out_w, out_h, (int)pb_err, cap_w, cap_h);
                fflush(stdout);
                for (int j = 0; j < 3; j++) {
                    if (out_pool[j]) { CVPixelBufferRelease(out_pool[j]); out_pool[j] = NULL; }
                }
                VTPixelTransferSessionInvalidate(xfer);
                CFRelease(xfer);
                xfer = NULL;
                need_scale = 0;
                out_w = cap_w;
                out_h = cap_h;
            }
        }
    }

    VideoClientCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.sock = cli_fd;

    VTCompressionSessionRef session = NULL;
    OSStatus st = VTCompressionSessionCreate(
        kCFAllocatorDefault,
        out_w,
        out_h,
        kCMVideoCodecType_H264,
        NULL,
        NULL,
        NULL,
        vt_h264_output_callback,
        &ctx,
        &session);
    if (st != noErr || !session) {
        printf("[duonglinkd v0.8.0 VIDEO] Loi tao VTCompressionSession %dx%d: %d\n", out_w, out_h, (int)st);
        fflush(stdout);
        if (xfer) { VTPixelTransferSessionInvalidate(xfer); CFRelease(xfer); }
        for (int j = 0; j < 3; j++) {
            if (cap_pool[j]) CVPixelBufferRelease(cap_pool[j]);
            if (out_pool[j]) CVPixelBufferRelease(out_pool[j]);
        }
        return;
    }

    VTSessionSetProperty(session, kVTCompressionPropertyKey_RealTime, kCFBooleanTrue);
    CFStringRef prof = (out_w >= 800) ? kVTProfileLevel_H264_Main_AutoLevel : kVTProfileLevel_H264_Baseline_AutoLevel;
    if (VTSessionSetProperty(session, kVTCompressionPropertyKey_ProfileLevel, prof) != noErr) {
        VTSessionSetProperty(session, kVTCompressionPropertyKey_ProfileLevel, kVTProfileLevel_H264_Baseline_AutoLevel);
    }
    VTSessionSetProperty(session, kVTCompressionPropertyKey_AllowFrameReordering, kCFBooleanFalse);
    int zero_val = 0;
    int fps_val = target_fps;
    int kf_val = target_fps * 2;
    int br_val = bitrate_kbps * 1000;
    CFNumberRef cf_zero = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &zero_val);
    CFNumberRef cf_fps = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &fps_val);
    CFNumberRef cf_kf = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &kf_val);
    CFNumberRef cf_br = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &br_val);
    VTSessionSetProperty(session, kVTCompressionPropertyKey_MaxFrameDelayCount, cf_zero);
    VTSessionSetProperty(session, kVTCompressionPropertyKey_ExpectedFrameRate, cf_fps);
    VTSessionSetProperty(session, kVTCompressionPropertyKey_MaxKeyFrameInterval, cf_kf);
    VTSessionSetProperty(session, kVTCompressionPropertyKey_AverageBitRate, cf_br);
    CFRelease(cf_zero);
    CFRelease(cf_fps);
    CFRelease(cf_kf);
    CFRelease(cf_br);
    OSStatus prep_st = VTCompressionSessionPrepareToEncodeFrames(session);
    if (prep_st != noErr) {
        printf("[duonglinkd v0.8.0 VIDEO] PrepareToEncodeFrames loi: %d\n", (int)prep_st);
        fflush(stdout);
    }

    // Chi gui header DLV1 SAU KHI cap_pool + VTCompressionSession da san sang 100%
    const uint8_t magic[4] = {'D', 'L', 'V', '1'};
    if (send_all_video(cli_fd, magic, 4) != 0) {
        VTCompressionSessionInvalidate(session);
        CFRelease(session);
        if (xfer) { VTPixelTransferSessionInvalidate(xfer); CFRelease(xfer); }
        for (int j = 0; j < 3; j++) {
            if (cap_pool[j]) CVPixelBufferRelease(cap_pool[j]);
            if (out_pool[j]) CVPixelBufferRelease(out_pool[j]);
        }
        return;
    }

    printf("[duonglinkd v0.8.0 VIDEO] Stream DLV1 full-frame %dx%d -> %dx%d @ %d FPS (%d kbps).\n",
           cap_w, cap_h, out_w, out_h, target_fps, bitrate_kbps);
    fflush(stdout);

    int64_t frame_idx = 0;
    uint64_t stat_t0 = mach_absolute_time();
    uint64_t stat_frames0 = 0;
    uint64_t stat_bytes0 = 0;
    uint64_t stat_skip0 = 0;

    const double interval_ns = 1e9 / (double)target_fps;
    const uint64_t interval_ticks = (uint64_t)(interval_ns * (double)g_timebase.denom / (double)g_timebase.numer);
    uint64_t next_deadline = mach_absolute_time();

    while (g_running && !ctx.broken) {
#ifdef SO_NWRITE
        int unsent = 0;
        socklen_t ulen = sizeof(unsent);
        if (getsockopt(cli_fd, SOL_SOCKET, SO_NWRITE, &unsent, &ulen) == 0 && unsent > 65536) {
            ctx.frames_skipped++;
            usleep(2000);
            next_deadline = mach_absolute_time();
            continue;
        }
#endif

        int slot = (int)(frame_idx % 3);
        CVPixelBufferRef cap_pb = cap_pool[slot];
        IOSurfaceRef cap_surf = CVPixelBufferGetIOSurface(cap_pb);
        p_RenderDisplay(0, CFSTR("LCD"), cap_surf, 0, 0);

        CVPixelBufferRef enc_pb = cap_pb;
        if (need_scale) {
            enc_pb = out_pool[slot];
            if (VTPixelTransferSessionTransferImage(xfer, cap_pb, enc_pb) != noErr) {
                ctx.broken = 1;
                break;
            }
        }

        CMTime pts = CMTimeMake(frame_idx, target_fps);
        CMTime dur = CMTimeMake(1, target_fps);
        VTEncodeInfoFlags flags = 0;
        OSStatus enc_st = VTCompressionSessionEncodeFrame(session, enc_pb, pts, dur, NULL, NULL, &flags);
        if (enc_st != noErr) {
            ctx.broken = 1;
            break;
        }
        frame_idx++;

        uint64_t now = mach_absolute_time();
        double stat_elapsed = ticks_to_ms(now - stat_t0);
        if (stat_elapsed >= 5000.0) {
            double fps = (double)(ctx.frames_sent - stat_frames0) * 1000.0 / stat_elapsed;
            double mbps = (double)(ctx.bytes_sent - stat_bytes0) * 8.0 / (stat_elapsed * 1000.0);
            uint64_t skips = ctx.frames_skipped - stat_skip0;
            printf("[duonglinkd v0.8.0 VIDEO] %.1f FPS | %.2f Mbps | skip=%llu\n",
                   fps, mbps, (unsigned long long)skips);
            fflush(stdout);
            stat_t0 = now;
            stat_frames0 = ctx.frames_sent;
            stat_bytes0 = ctx.bytes_sent;
            stat_skip0 = ctx.frames_skipped;
        }

        next_deadline += interval_ticks;
        if (now < next_deadline) {
            double wait_ms = ticks_to_ms(next_deadline - now);
            if (wait_ms > 1.5) {
                usleep((useconds_t)((wait_ms - 1.0) * 1000.0));
            }
            while (g_running && !ctx.broken && mach_absolute_time() < next_deadline) {
                usleep(200);
            }
        } else if (ticks_to_ms(now - next_deadline) > 50.0) {
            next_deadline = now;
        }
    }

    VTCompressionSessionCompleteFrames(session, kCMTimeInvalid);
    VTCompressionSessionInvalidate(session);
    CFRelease(session);
    if (xfer) {
        VTPixelTransferSessionInvalidate(xfer);
        CFRelease(xfer);
    }
    for (int i = 0; i < 3; i++) {
        if (cap_pool[i]) CVPixelBufferRelease(cap_pool[i]);
        if (out_pool[i]) CVPixelBufferRelease(out_pool[i]);
    }
    free(ctx.tx_buf);
    printf("[duonglinkd v0.8.0 VIDEO] Da dong phien chieu H.264.\n");
    fflush(stdout);
}

static void *video_server_thread(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_DEFAULT, 0);

    void *qc = dlopen("/System/Library/Frameworks/QuartzCore.framework/QuartzCore", RTLD_LAZY);
    fn_CARenderServerRenderDisplay p_RenderDisplay =
        qc ? (fn_CARenderServerRenderDisplay)dlsym(qc, "CARenderServerRenderDisplay") : NULL;
    if (!p_RenderDisplay) {
        printf("[duonglinkd v0.8.0 VIDEO] CANH BAO: Khong tim thay CARenderServerRenderDisplay.\n");
        fflush(stdout);
        return NULL;
    }

    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) return NULL;
    int yes = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(DUONGLINK_VIDEO_PORT);
    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(srv, 2) != 0) {
        printf("[duonglinkd v0.8.0 VIDEO] Loi mo cong TCP :%d (%s).\n", DUONGLINK_VIDEO_PORT, strerror(errno));
        fflush(stdout);
        close(srv);
        return NULL;
    }

    printf("[duonglinkd v0.8.0 VIDEO] San sang chieu H.264 phan cung tai TCP 0.0.0.0:%d\n", DUONGLINK_VIDEO_PORT);
    fflush(stdout);

    while (g_running) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(srv, &rfds);
        struct timeval tv = {0, 250000};
        int sel = select(srv + 1, &rfds, NULL, NULL, &tv);
        if (sel <= 0) continue;
        int cli = accept(srv, NULL, NULL);
        if (cli < 0) continue;
        @autoreleasepool {
            stream_video_to_client(cli, p_RenderDisplay);
        }
        close(cli);
    }

    close(srv);
    return NULL;
}


int main(void) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);
    mach_timebase_info(&g_timebase);
    memset(g_contacts, 0, sizeof(g_contacts));
    memset(&g_aim, 0, sizeof(g_aim));
    g_aim.vsync_120hz = 1;

    setpriority(PRIO_PROCESS, 0, -20);
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);

    if (load_iokit_symbols() != 0) {
        return 1;
    }

    pthread_t video_tid, vsync_tid, aim_tid;
    if (pthread_create(&video_tid, NULL, video_server_thread, NULL) == 0) {
        pthread_detach(video_tid);
    }
    if (pthread_create(&vsync_tid, NULL, vsync_observer_thread, NULL) == 0) {
        pthread_detach(vsync_tid);
    }
    if (pthread_create(&aim_tid, NULL, aim_vsync_thread, NULL) == 0) {
        pthread_detach(aim_tid);
    }

    int yes = 1;

    // 1. Socket TCP 127.0.0.1:19876 (usbmux-direct dự phòng)
    int srv_tcp = socket(AF_INET, SOCK_STREAM, 0);
    if (srv_tcp < 0) {
        perror("socket(tcp)");
        return 1;
    }
    setsockopt(srv_tcp, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in tcp_addr;
    memset(&tcp_addr, 0, sizeof(tcp_addr));
    tcp_addr.sin_family = AF_INET;
    tcp_addr.sin_port = htons(DUONGLINK_TCP_PORT);
    tcp_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    if (bind(srv_tcp, (struct sockaddr *)&tcp_addr, sizeof(tcp_addr)) != 0 || listen(srv_tcp, 4) != 0) {
        perror("bind/listen(tcp)");
        close(srv_tcp);
        return 1;
    }

    // 2. Socket UDP 0.0.0.0:19877 (trực tiếp qua USB-Ethernet 172.20.10.1 hoặc Wi-Fi 5 GHz)
    int udp_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_sock < 0) {
        perror("socket(udp)");
        close(srv_tcp);
        return 1;
    }
    setsockopt(udp_sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    int udp_rcvbuf = 65536;
    setsockopt(udp_sock, SOL_SOCKET, SO_RCVBUF, &udp_rcvbuf, sizeof(udp_rcvbuf));

    struct sockaddr_in udp_addr;
    memset(&udp_addr, 0, sizeof(udp_addr));
    udp_addr.sin_family = AF_INET;
    udp_addr.sin_port = htons(DUONGLINK_UDP_PORT);
    udp_addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(udp_sock, (struct sockaddr *)&udp_addr, sizeof(udp_addr)) != 0) {
        perror("bind(udp)");
        close(udp_sock);
        close(srv_tcp);
        return 1;
    }

    printf("[duonglinkd v0.8.0] Sẵn sàng: On-Device VSync Aim (0x06) + UDP 0.0.0.0:%d + TCP 127.0.0.1:%d + H.264 :%d\n",
           DUONGLINK_UDP_PORT, DUONGLINK_TCP_PORT, DUONGLINK_VIDEO_PORT);
    fflush(stdout);

    int cli_tcp = -1;
    uint32_t udp_last_seq = 0;
    uint32_t udp_aim_last_seq = 0;
    int udp_session_active = 0;
    uint64_t udp_last_rx_ticks = 0;
    uint64_t last_move_rx_ticks = 0;
    uint64_t stat_start = mach_absolute_time();

    uint8_t tcp_next_buf[MAX_PAYLOAD];
    uint16_t tcp_next_len = 0;
    int tcp_has_next = 0;

    while (g_running) {
        if (cli_tcp >= 0 && tcp_has_next) {
            uint8_t cur_buf[MAX_PAYLOAD];
            uint16_t cur_len = tcp_next_len;
            memcpy(cur_buf, tcp_next_buf, cur_len);
            tcp_has_next = 0;
            last_move_rx_ticks = 0;
            g_active_mode = "TCP";
            if (cur_len >= 4 && cur_buf[0] == 0x06) {
                handle_ondevice_aim_packet(cur_buf, cur_len);
            } else {
                dispatch_report(cur_buf, cur_len);
            }
            maybe_print_stats(&stat_start);
            continue;
        }

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(srv_tcp, &rfds);
        FD_SET(udp_sock, &rfds);
        int maxfd = (srv_tcp > udp_sock) ? srv_tcp : udp_sock;
        if (cli_tcp >= 0) {
            FD_SET(cli_tcp, &rfds);
            if (cli_tcp > maxfd) maxfd = cli_tcp;
        }

        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 250000;

        int sel = select(maxfd + 1, &rfds, NULL, NULL, &tv);
        if (sel < 0) {
            if (errno == EINTR) continue;
            break;
        }

        if (udp_session_active) {
            uint64_t now = mach_absolute_time();
            if (ticks_to_ms(now - udp_last_rx_ticks) >= UDP_WATCHDOG_MS) {
                pthread_mutex_lock(&g_touch_lock);
                g_aim.enabled = 0;
                dispatch_release_all_locked();
                pthread_mutex_unlock(&g_touch_lock);
                udp_session_active = 0;
                udp_last_seq = 0;
                udp_aim_last_seq = 0;
                last_move_rx_ticks = 0;
                printf("[duonglinkd v0.8.0] UDP watchdog: mất tín hiệu > 2s — đã nhả toàn bộ điểm chạm.\n");
                fflush(stdout);
            }
        }

        // 1. Ưu tiên xử lý UDP trực tiếp (:19877)
        if (sel > 0 && FD_ISSET(udp_sock, &rfds)) {
            uint8_t raw[UDP_HDR_LEN + MAX_PAYLOAD];
            struct sockaddr_in peer;
            socklen_t peer_len = sizeof(peer);
            ssize_t rlen = recvfrom(udp_sock, raw, sizeof(raw), 0, (struct sockaddr *)&peer, &peer_len);
            if (rlen > 0) {
                uint32_t seq = 0;
                const uint8_t *payload = NULL;
                uint16_t plen = 0;
                if (parse_udp_datagram(raw, rlen, &seq, &payload, &plen)) {
                    uint64_t rx_now = mach_absolute_time();
                    udp_last_rx_ticks = rx_now;

                    if (plen >= 8 && payload[0] == 0x05) {
                        uint8_t pong[12];
                        build_pong_bytes(payload, pong);
                        (void)sendto(udp_sock, pong, sizeof(pong), 0, (struct sockaddr *)&peer, peer_len);
                        if (!udp_session_active) {
                            char ipbuf[INET_ADDRSTRLEN];
                            inet_ntop(AF_INET, &peer.sin_addr, ipbuf, sizeof(ipbuf));
                            printf("[duonglinkd v0.8.0] Kết nối UDP trực tiếp từ %s:%u.\n",
                                   ipbuf, ntohs(peer.sin_port));
                            fflush(stdout);
                        }
                        udp_session_active = 1;
                        g_active_mode = "UDP";
                    } else if (plen >= 4 && payload[0] == 0x06) {
                        g_active_mode = "UDP";
                        udp_session_active = 1;
                        uint8_t sub = payload[1];
                        if (sub == 0x01 || sub == 0x03) {
                            udp_aim_last_seq = 0;
                            handle_ondevice_aim_packet(payload, plen);
                        } else if (sub == 0x02) {
                            int is_new_aim = (udp_aim_last_seq == 0)
                                || (seq > udp_aim_last_seq)
                                || (seq <= 4 && udp_aim_last_seq > 100);
                            if (is_new_aim) {
                                udp_aim_last_seq = seq;
                                handle_ondevice_aim_packet(payload, plen);
                            } else {
                                g_stat_dup_drop++;
                            }
                        }
                    } else if (payload[0] == 0x04) {
                        g_active_mode = "UDP";
                        int is_panic = ((payload[1] & 0x01) != 0);
                        if (is_panic) {
                            udp_last_seq = 0;
                            udp_aim_last_seq = 0;
                            udp_session_active = 0;
                            last_move_rx_ticks = 0;
                            pthread_mutex_lock(&g_touch_lock);
                            g_aim.enabled = 0;
                            dispatch_release_all_locked();
                            pthread_mutex_unlock(&g_touch_lock);
                        } else {
                            int is_new_seq = (udp_last_seq == 0)
                                || (seq > udp_last_seq)
                                || (seq <= 4 && udp_last_seq > 100);
                            if (!is_new_seq) {
                                g_stat_dup_drop++;
                            } else {
                                udp_last_seq = seq;
                                udp_session_active = 1;

                                if (is_pure_move_payload(payload, plen)) {
                                    if (last_move_rx_ticks != 0) {
                                        double gap_ms = ticks_to_ms(rx_now - last_move_rx_ticks);
                                        if (gap_ms < 150.0) {
                                            if (gap_ms > g_stat_max_rx_gap_ms) g_stat_max_rx_gap_ms = gap_ms;
                                            if (gap_ms >= 20.0) g_stat_spikes_20ms++;
                                        }
                                    }
                                    last_move_rx_ticks = rx_now;

                                    uint8_t best_buf[MAX_PAYLOAD];
                                    uint16_t best_len = plen;
                                    memcpy(best_buf, payload, plen);

                                    uint8_t after_buf[MAX_PAYLOAD];
                                    uint16_t after_len = 0;
                                    int has_after = 0;

                                    while (socket_has_data(udp_sock)) {
                                        uint8_t p_raw[UDP_HDR_LEN + MAX_PAYLOAD];
                                        struct sockaddr_in p_peer;
                                        socklen_t p_peer_len = sizeof(p_peer);
                                        ssize_t pr = recvfrom(udp_sock, p_raw, sizeof(p_raw), 0,
                                                              (struct sockaddr *)&p_peer, &p_peer_len);
                                        if (pr <= 0) break;
                                        uint32_t p_seq = 0;
                                        const uint8_t *p_pay = NULL;
                                        uint16_t p_len = 0;
                                        if (!parse_udp_datagram(p_raw, pr, &p_seq, &p_pay, &p_len)) continue;
                                        udp_last_rx_ticks = mach_absolute_time();

                                        if (p_len >= 8 && p_pay[0] == 0x05) {
                                            uint8_t pong[12];
                                            build_pong_bytes(p_pay, pong);
                                            (void)sendto(udp_sock, pong, sizeof(pong), 0,
                                                         (struct sockaddr *)&p_peer, p_peer_len);
                                            continue;
                                        }
                                        if (p_len >= 4 && p_pay[0] == 0x06) {
                                            if (p_pay[1] == 0x01 || p_pay[1] == 0x03) {
                                                udp_aim_last_seq = 0;
                                                handle_ondevice_aim_packet(p_pay, p_len);
                                            } else if (p_pay[1] == 0x02) {
                                                if (udp_aim_last_seq == 0 || p_seq > udp_aim_last_seq || (p_seq <= 4 && udp_aim_last_seq > 100)) {
                                                    udp_aim_last_seq = p_seq;
                                                    handle_ondevice_aim_packet(p_pay, p_len);
                                                }
                                            }
                                            continue;
                                        }
                                        if (p_pay[0] == 0x04) {
                                            int p_panic = ((p_pay[1] & 0x01) != 0);
                                            if (!p_panic && p_seq <= udp_last_seq && !(p_seq <= 4 && udp_last_seq > 100)) {
                                                g_stat_dup_drop++;
                                                continue;
                                            }
                                            if (!p_panic) udp_last_seq = p_seq;
                                            if (!p_panic && is_pure_move_payload(p_pay, p_len)) {
                                                memcpy(best_buf, p_pay, p_len);
                                                best_len = p_len;
                                                g_stat_coalesced++;
                                                g_ping_coalesced++;
                                            } else {
                                                memcpy(after_buf, p_pay, p_len);
                                                after_len = p_len;
                                                has_after = 1;
                                                break;
                                            }
                                        }
                                    }

                                    dispatch_report(best_buf, best_len);
                                    if (has_after) {
                                        last_move_rx_ticks = 0;
                                        if ((after_buf[1] & 0x01) != 0) {
                                            udp_last_seq = 0;
                                            udp_aim_last_seq = 0;
                                            udp_session_active = 0;
                                            pthread_mutex_lock(&g_touch_lock);
                                            g_aim.enabled = 0;
                                            dispatch_release_all_locked();
                                            pthread_mutex_unlock(&g_touch_lock);
                                        } else {
                                            dispatch_report(after_buf, after_len);
                                        }
                                    }
                                } else {
                                    last_move_rx_ticks = 0;
                                    dispatch_report(payload, plen);
                                }
                            }
                        }
                    }
                }
            }
        }

        // 2. Chấp nhận kết nối TCP mới (usbmux-direct dự phòng)
        if (sel > 0 && FD_ISSET(srv_tcp, &rfds)) {
            int new_cli = accept(srv_tcp, NULL, NULL);
            if (new_cli >= 0) {
                if (cli_tcp >= 0) {
                    dispatch_release_all();
                    close(cli_tcp);
                }
                cli_tcp = new_cli;
                tcp_has_next = 0;
                last_move_rx_ticks = 0;
                setsockopt(cli_tcp, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
                int rcvbuf = 16384;
                setsockopt(cli_tcp, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
                g_active_mode = "TCP";
                printf("[duonglinkd v0.8.0] DuongLink Windows đã kết nối qua TCP (:19876).\n");
                fflush(stdout);
            }
        }

        // 3. Đọc dữ liệu TCP (usbmux-direct dự phòng)
        if (sel > 0 && cli_tcp >= 0 && FD_ISSET(cli_tcp, &rfds)) {
            uint8_t cur_buf[MAX_PAYLOAD];
            uint16_t cur_len = 0;
            if (recv_tcp_frame(cli_tcp, cur_buf, &cur_len) != 0) {
                pthread_mutex_lock(&g_touch_lock);
                g_aim.enabled = 0;
                dispatch_release_all_locked();
                pthread_mutex_unlock(&g_touch_lock);
                close(cli_tcp);
                cli_tcp = -1;
                tcp_has_next = 0;
                last_move_rx_ticks = 0;
                printf("[duonglinkd v0.8.0] Ngắt kết nối TCP — đã nhả toàn bộ điểm chạm.\n");
                fflush(stdout);
            } else if (cur_len >= 8 && cur_buf[0] == 0x05) {
                uint8_t pong[12];
                build_pong_bytes(cur_buf, pong);
                (void)send(cli_tcp, pong, sizeof(pong), 0);
            } else if (cur_len >= 4 && cur_buf[0] == 0x06) {
                g_active_mode = "TCP";
                handle_ondevice_aim_packet(cur_buf, cur_len);
            } else if (is_pure_move_payload(cur_buf, cur_len)) {
                g_active_mode = "TCP";
                uint64_t rx_now = mach_absolute_time();
                if (last_move_rx_ticks != 0) {
                    double gap_ms = ticks_to_ms(rx_now - last_move_rx_ticks);
                    if (gap_ms < 150.0) {
                        if (gap_ms > g_stat_max_rx_gap_ms) g_stat_max_rx_gap_ms = gap_ms;
                        if (gap_ms >= 20.0) g_stat_spikes_20ms++;
                    }
                }
                last_move_rx_ticks = rx_now;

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
                        continue;
                    }
                    if (peek_len >= 4 && peek_buf[0] == 0x06) {
                        handle_ondevice_aim_packet(peek_buf, peek_len);
                        continue;
                    }
                    if (is_pure_move_payload(peek_buf, peek_len)) {
                        memcpy(cur_buf, peek_buf, peek_len);
                        cur_len = peek_len;
                        g_stat_coalesced++;
                        g_ping_coalesced++;
                    } else {
                        memcpy(tcp_next_buf, peek_buf, peek_len);
                        tcp_next_len = peek_len;
                        tcp_has_next = 1;
                        break;
                    }
                }
                if (read_err) {
                    pthread_mutex_lock(&g_touch_lock);
                    g_aim.enabled = 0;
                    dispatch_release_all_locked();
                    pthread_mutex_unlock(&g_touch_lock);
                    close(cli_tcp);
                    cli_tcp = -1;
                    tcp_has_next = 0;
                } else {
                    dispatch_report(cur_buf, cur_len);
                }
            } else {
                g_active_mode = "TCP";
                last_move_rx_ticks = 0;
                dispatch_report(cur_buf, cur_len);
            }
        }

        maybe_print_stats(&stat_start);
    }

    dispatch_release_all();
    if (cli_tcp >= 0) close(cli_tcp);
    close(udp_sock);
    close(srv_tcp);
    return 0;
}
