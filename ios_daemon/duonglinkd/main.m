/*
 * duonglinkd v0.5.0 — Daemon đa chạm IOHIDEvent đồng bộ VSync 60 Hz (Zero Beat-Judder)
 * Dành cho iPhone iOS 16.1.1 (Dopamine roothide), giao tiếp qua usbmux-direct (:19876).
 *
 * Cải tiến cốt lõi so với v0.4.9:
 *   - Tách 2 luồng (net_thread + vsync_thread, đều ở QOS_CLASS_USER_INTERACTIVE):
 *     1. net_thread đọc gói TCP tức thì, trả lời Pong đo RTT (0x05) ngay lập tức,
 *        đẩy các sự kiện nhấn/nhả nút (DOWN/UP/PANIC) đi NGAY KHÔNG CHỜ VSync (~1.5 ms).
 *     2. Với các gói pure-MOVE xoay tâm, net_thread chỉ giữ tọa độ MỚI NHẤT (tuyệt đối,
 *        0% mất khoảng cách di chuyển), còn vsync_thread đồng bộ chính xác 1 lần/khung hình
 *        60 Hz (tự động dùng CADisplayLink phần cứng, fallback mach_wait_until 60.00 Hz nếu
 *        môi trường CLI daemon không kích hoạt CADisplayLink).
 *     -> Xóa hoàn toàn hiện tượng 1 khung nhận 3 gói / khung sau nhận 1 gói (beat judder 3:1)
 *        và giảm một nửa tải IPC lên backboardd.
 *   - Giữ nguyên 100% cấu trúc IOHIDEvent chuẩn đã chứng minh ổn định từ v0.4.9
 *     (không dùng cờ 0x000B000B hay mask=0, không bao giờ kẹt WASD hay khóa cảm ứng).
 */

#import <Foundation/Foundation.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <mach/mach_time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <pthread/qos.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <unistd.h>

#define DUONGLINK_PORT 19876
#define MAX_CONTACTS 16
#define MAX_PAYLOAD 512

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
typedef void (*fn_IOHIDEventSetSenderID)(IOHIDEventRef event, uint64_t senderID);
typedef void (*fn_IOHIDEventSystemClientDispatchEvent)(IOHIDEventSystemClientRef client, IOHIDEventRef event);

static fn_IOHIDEventSystemClientCreate p_ClientCreate = NULL;
static fn_IOHIDEventCreateDigitizerEvent p_CreateDigitizer = NULL;
static fn_IOHIDEventCreateDigitizerFingerEvent p_CreateFinger = NULL;
static fn_IOHIDEventAppendEvent p_AppendEvent = NULL;
static fn_IOHIDEventSetIntegerValue p_SetIntValue = NULL;
static fn_IOHIDEventSetSenderID p_SetSenderID = NULL;
static fn_IOHIDEventSystemClientDispatchEvent p_DispatchEvent = NULL;

static IOHIDEventSystemClientRef g_hid_client = NULL;
static volatile sig_atomic_t g_running = 1;
static mach_timebase_info_data_t g_timebase = {1, 1};

// Hằng số IOHIDDigitizer chuẩn của Apple IOKit (đã xác minh ổn định ở v0.4.9)
static const uint32_t kTransducerHand = 3;
static const uint32_t kEventMaskRange = (1u << 0);
static const uint32_t kEventMaskTouch = (1u << 1);
static const uint32_t kEventMaskPosition = (1u << 2);
static const uint32_t kFieldIsDisplayIntegrated = 0x000B0019;
static const uint64_t kDuongLinkSenderID = 0x8000000817319372ULL;

typedef struct {
    uint8_t active;
    uint8_t contact_id;
    double x;
    double y;
} TrackedContact;

static TrackedContact g_contacts[MAX_CONTACTS];

// Trạng thái dùng chung giữa net_thread và vsync_thread
static pthread_mutex_t g_state_lock = PTHREAD_MUTEX_INITIALIZER;
static uint8_t g_pending_move[MAX_PAYLOAD];
static uint16_t g_pending_move_len = 0;
static int g_has_pending_move = 0;
static volatile int g_client_connected = 0;
static volatile uint32_t g_vsync_ticks = 0;
static int g_using_displaylink = 0;

// Thống kê độ trễ & đồng bộ (bảo vệ bởi g_state_lock)
static uint32_t g_stat_dispatched = 0;
static uint32_t g_stat_coalesced = 0;
static double g_stat_sum_ms = 0.0;
static double g_stat_max_ms = 0.0;
static uint32_t g_ping_max_us = 0;
static uint32_t g_ping_coalesced = 0;

static double ticks_to_ms(uint64_t dt) {
    return ((double)dt * (double)g_timebase.numer / (double)g_timebase.denom) / 1e6;
}

static uint64_t ns_to_ticks(uint64_t ns) {
    return (ns * (uint64_t)g_timebase.denom) / (uint64_t)g_timebase.numer;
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

// PHẢI gọi khi đang giữ g_state_lock
static void dispatch_release_all_locked(void) {
    if (!g_hid_client) return;
    g_has_pending_move = 0;
    g_pending_move_len = 0;

    int any = 0;
    for (int i = 0; i < MAX_CONTACTS; i++) {
        if (g_contacts[i].active) {
            any = 1;
            break;
        }
    }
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

// PHẢI gọi khi đang giữ g_state_lock
static void dispatch_report_locked(const uint8_t *buf, size_t len) {
    if (len < 4) return;
    uint8_t report_id = buf[0];
    uint8_t flags = buf[1];
    uint8_t count = buf[2];
    if (report_id != 0x04) return;

    if ((flags & 0x01) != 0) {
        dispatch_release_all_locked();
        return;
    }
    if (count == 0 || len < (size_t)(4 + count * 8)) return;
    if (count > MAX_CONTACTS) count = MAX_CONTACTS;

    uint64_t t0 = mach_absolute_time();
    uint64_t ts = t0;
    Boolean any_touch = false;
    uint32_t parent_mask = 0;

    for (uint8_t i = 0; i < count; i++) {
        const uint8_t *c = buf + 4 + i * 8;
        uint8_t phase = c[1];
        uint8_t tip = c[2];
        if (tip && (phase == 1 || phase == 2)) any_touch = true;
        if (phase == 1 || phase == 3 || phase == 4) parent_mask |= (kEventMaskRange | kEventMaskTouch);
        if (phase == 2) parent_mask |= kEventMaskPosition;
    }
    if (parent_mask == 0) parent_mask = kEventMaskPosition;

    IOHIDEventRef parent = p_CreateDigitizer(
        kCFAllocatorDefault, ts, kTransducerHand, 0, 0,
        parent_mask, 0, 0.0, 0.0, 0.0, 0.0, 0.0,
        any_touch, any_touch, 0);
    if (!parent) return;

    if (p_SetIntValue) p_SetIntValue(parent, kFieldIsDisplayIntegrated, 1);
    if (p_SetSenderID) p_SetSenderID(parent, kDuongLinkSenderID);

    for (uint8_t i = 0; i < count; i++) {
        const uint8_t *c = buf + 4 + i * 8;
        uint8_t cid = c[0];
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

// Xả đúng 1 gói pure-MOVE mới nhất trên mỗi nhịp VSync 60 Hz
static void vsync_flush_pending_move(void) {
    g_vsync_ticks++;
    if (!g_client_connected) return;

    pthread_mutex_lock(&g_state_lock);
    if (g_has_pending_move && g_pending_move_len > 0) {
        uint8_t local_buf[MAX_PAYLOAD];
        uint16_t local_len = g_pending_move_len;
        memcpy(local_buf, g_pending_move, local_len);
        g_has_pending_move = 0;
        g_pending_move_len = 0;
        dispatch_report_locked(local_buf, local_len);
    }
    pthread_mutex_unlock(&g_state_lock);
}

@interface DLVSyncTarget : NSObject
- (void)onVsync:(id)sender;
@end

@implementation DLVSyncTarget
- (void)onVsync:(id)sender {
    (void)sender;
    vsync_flush_pending_move();
}
@end

static void *vsync_thread_main(void *arg) {
    (void)arg;
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);

    @autoreleasepool {
        // Thử nạp CADisplayLink động (không cần sửa Makefile)
        void *qc = dlopen("/System/Library/Frameworks/QuartzCore.framework/QuartzCore", RTLD_LAZY);
        Class dlCls = qc ? NSClassFromString(@"CADisplayLink") : Nil;
        id link = nil;
        DLVSyncTarget *target = nil;

        if (dlCls) {
            target = [[DLVSyncTarget alloc] init];
            typedef id (*fn_dl_create)(id, SEL, id, SEL);
            typedef void (*fn_dl_add)(id, SEL, id, id);
            typedef void (*fn_dl_set_fps)(id, SEL, NSInteger);
            typedef void (*fn_dl_invalidate)(id, SEL);

            SEL selCreate = sel_registerName("displayLinkWithTarget:selector:");
            SEL selAdd = sel_registerName("addToRunLoop:forMode:");
            SEL selSetFps = sel_registerName("setPreferredFramesPerSecond:");
            SEL selInv = sel_registerName("invalidate");

            if ([dlCls respondsToSelector:selCreate]) {
                link = ((fn_dl_create)objc_msgSend)(dlCls, selCreate, target, @selector(onVsync:));
                if (link) {
                    if ([link respondsToSelector:selSetFps]) {
                        ((fn_dl_set_fps)objc_msgSend)(link, selSetFps, 60);
                    }
                    NSRunLoop *rl = [NSRunLoop currentRunLoop];
                    ((fn_dl_add)objc_msgSend)(link, selAdd, rl, NSRunLoopCommonModes);

                    // Kiểm tra trong 250 ms xem CADisplayLink có thực sự chạy trên CLI daemon không
                    uint32_t before = g_vsync_ticks;
                    NSDate *probeUntil = [NSDate dateWithTimeIntervalSinceNow:0.25];
                    while (g_running && [probeUntil timeIntervalSinceNow] > 0) {
                        [rl runMode:NSDefaultRunLoopMode beforeDate:[NSDate dateWithTimeIntervalSinceNow:0.05]];
                        if (g_vsync_ticks - before >= 4) break;
                    }

                    if (g_vsync_ticks - before >= 4) {
                        g_using_displaylink = 1;
                        printf("[duonglinkd v0.5.0] VSync mode: CADisplayLink (60 Hz hardware lock)\n");
                        fflush(stdout);
                        while (g_running) {
                            @autoreleasepool {
                                [rl runMode:NSDefaultRunLoopMode beforeDate:[NSDate dateWithTimeIntervalSinceNow:0.25]];
                            }
                        }
                        ((fn_dl_invalidate)objc_msgSend)(link, selInv);
                        return NULL;
                    } else {
                        ((fn_dl_invalidate)objc_msgSend)(link, selInv);
                        link = nil;
                    }
                }
            }
        }
    }

    // Fallback tự động: đồng hồ mach_wait_until chuẩn 60.00 Hz (16.666667 ms) ngay trên iPhone,
    // loại bỏ hoàn toàn rung trễ USB/usbmuxd và hiện tượng 3:1 gói mỗi khung hình.
    g_using_displaylink = 0;
    printf("[duonglinkd v0.5.0] VSync mode: mach_wait_until (60.00 Hz precision pacer)\n");
    fflush(stdout);

    const uint64_t period_ticks = ns_to_ticks(16666667ULL);
    uint64_t next_tick = mach_absolute_time() + period_ticks;

    while (g_running) {
        mach_wait_until(next_tick);
        vsync_flush_pending_move();
        uint64_t now = mach_absolute_time();
        next_tick += period_ticks;
        if (next_tick <= now) {
            next_tick = now + period_ticks;
        }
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

int main(void) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);
    mach_timebase_info(&g_timebase);
    memset(g_contacts, 0, sizeof(g_contacts));

    setpriority(PRIO_PROCESS, 0, -20);
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);

    if (load_iokit_symbols() != 0) {
        return 1;
    }

    pthread_t vsync_tid;
    if (pthread_create(&vsync_tid, NULL, vsync_thread_main, NULL) != 0) {
        perror("pthread_create(vsync)");
        return 1;
    }

    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) {
        perror("socket");
        return 1;
    }

    int yes = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(DUONGLINK_PORT);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        perror("bind");
        close(srv);
        return 1;
    }
    if (listen(srv, 4) != 0) {
        perror("listen");
        close(srv);
        return 1;
    }

    printf("[duonglinkd v0.5.0] Sẵn sàng trên 127.0.0.1:%d (VSync 60 Hz pacing + instant lifecycle)\n", DUONGLINK_PORT);
    fflush(stdout);

    while (g_running) {
        int cli = accept(srv, NULL, NULL);
        if (cli < 0) continue;
        setsockopt(cli, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
        int rcvbuf = 16384;
        setsockopt(cli, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

        pthread_mutex_lock(&g_state_lock);
        g_has_pending_move = 0;
        g_pending_move_len = 0;
        g_stat_dispatched = 0;
        g_stat_coalesced = 0;
        g_stat_sum_ms = 0.0;
        g_stat_max_ms = 0.0;
        g_ping_max_us = 0;
        g_ping_coalesced = 0;
        g_client_connected = 1;
        pthread_mutex_unlock(&g_state_lock);

        printf("[duonglinkd v0.5.0] DuongLink Windows đã kết nối.\n");
        fflush(stdout);

        uint8_t cur_buf[MAX_PAYLOAD];
        uint16_t cur_len = 0;
        uint64_t stat_start = mach_absolute_time();

        while (g_running) {
            uint8_t hdr[2];
            if (recv_exact(cli, hdr, 2) != 0) break;
            cur_len = (uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8);
            if (cur_len == 0 || cur_len > MAX_PAYLOAD) break;
            if (recv_exact(cli, cur_buf, cur_len) != 0) break;

            // Gói đo RTT (0x05): phản hồi ngay không bị chặn bởi VSync
            if (cur_len >= 8 && cur_buf[0] == 0x05) {
                uint8_t pong[12];
                pong[0] = 0x05;
                pong[1] = 0x01;
                pong[2] = 0;
                pong[3] = 0;
                memcpy(pong + 4, cur_buf + 4, 4);

                pthread_mutex_lock(&g_state_lock);
                uint16_t max_us16 = (g_ping_max_us > 65535u) ? 65535u : (uint16_t)g_ping_max_us;
                uint16_t coal16 = (g_ping_coalesced > 65535u) ? 65535u : (uint16_t)g_ping_coalesced;
                g_ping_max_us = 0;
                g_ping_coalesced = 0;
                pthread_mutex_unlock(&g_state_lock);

                pong[8] = (uint8_t)(max_us16 & 0xFF);
                pong[9] = (uint8_t)((max_us16 >> 8) & 0xFF);
                pong[10] = (uint8_t)(coal16 & 0xFF);
                pong[11] = (uint8_t)((coal16 >> 8) & 0xFF);
                (void)send(cli, pong, sizeof(pong), 0);
                continue;
            }

            if (is_pure_move_payload(cur_buf, cur_len)) {
                // Giữ tọa độ tuyệt đối MỚI NHẤT cho nhịp VSync 60 Hz kế tiếp (0% mất khoảng cách)
                pthread_mutex_lock(&g_state_lock);
                if (g_has_pending_move) {
                    g_stat_coalesced++;
                    g_ping_coalesced++;
                }
                memcpy(g_pending_move, cur_buf, cur_len);
                g_pending_move_len = cur_len;
                g_has_pending_move = 1;
                pthread_mutex_unlock(&g_state_lock);
            } else {
                // Sự kiện nhấn/nhả nút (DOWN/UP/PANIC): xả MOVE tồn trước (nếu có) rồi gửi NGAY!
                pthread_mutex_lock(&g_state_lock);
                if (g_has_pending_move && g_pending_move_len > 0) {
                    dispatch_report_locked(g_pending_move, g_pending_move_len);
                    g_has_pending_move = 0;
                    g_pending_move_len = 0;
                }
                dispatch_report_locked(cur_buf, cur_len);
                pthread_mutex_unlock(&g_state_lock);
            }

            uint64_t now = mach_absolute_time();
            if (ticks_to_ms(now - stat_start) >= 2000.0) {
                pthread_mutex_lock(&g_state_lock);
                uint32_t d = g_stat_dispatched;
                uint32_t c = g_stat_coalesced;
                double avg = d ? (g_stat_sum_ms / d) : 0.0;
                double mx = g_stat_max_ms;
                g_stat_dispatched = 0;
                g_stat_coalesced = 0;
                g_stat_sum_ms = 0.0;
                g_stat_max_ms = 0.0;
                pthread_mutex_unlock(&g_state_lock);

                printf("[duonglinkd v0.5.0] 2s (%s): dispatched=%u coalesced_vsync=%u avg_ms=%.2f max_ms=%.2f\n",
                       g_using_displaylink ? "CADisplayLink" : "mach60",
                       d, c, avg, mx);
                fflush(stdout);
                stat_start = now;
            }
        }

        pthread_mutex_lock(&g_state_lock);
        g_client_connected = 0;
        dispatch_release_all_locked();
        pthread_mutex_unlock(&g_state_lock);
        close(cli);
        printf("[duonglinkd v0.5.0] Ngắt kết nối — đã nhả toàn bộ điểm chạm.\n");
        fflush(stdout);
    }

    pthread_join(vsync_tid, NULL);
    pthread_mutex_lock(&g_state_lock);
    dispatch_release_all_locked();
    pthread_mutex_unlock(&g_state_lock);
    close(srv);
    return 0;
}
