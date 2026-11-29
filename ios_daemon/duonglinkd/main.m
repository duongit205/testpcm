/*
 * duonglinkd v0.5.1 — Daemon đa chạm IOHIDEvent nội suy vi bước 240 Hz (Zero Dead-Frame)
 * Dành cho iPhone iOS 16.1.1 (Dopamine roothide), giao tiếp qua usbmux-direct (:19876).
 *
 * Cải tiến cốt lõi so với v0.5.0:
 *   - Loại bỏ hoàn toàn cơ chế nén 60 Hz (mach_wait_until 16.67 ms) vì đồng hồ 60 Hz
 *     không khóa pha với VSync phần cứng màn hình gây ra các khung hình 0 gói (khựng đứng)
 *     xen kẽ khung 2 gói (giật gấp đôi).
 *   - Chuyển sang kiến trúc đơn luồng select() không khóa mutex (zero lock contention):
 *     1. Giữ đường truyền USB từ Windows ở mức 120 Hz gọn nhẹ (không nghẽn usbmuxd).
 *     2. Ngay tại iPhone, mỗi gói pure-MOVE xoay tâm (8.33 ms) được tách thành 2 vi bước
 *        bằng nhau ở tần số 240 Hz (4.167 ms/bước):
 *        - Tại t = 0 ms: gửi ngay trung điểm (prev + target) / 2 -> 0 ms độ trễ cộng thêm.
 *        - Tại t = +4.167 ms: gửi đích chính xác (target) -> 100% chính xác quãng đường 1:1.
 *        -> Mỗi khung hình 60 Hz trên iPhone luôn nhận đều 4 vi bước (xấu nhất 3..5),
 *           xóa bỏ hoàn toàn khung 0 gói (dead-frame) và giảm dao động tốc độ từ 300%/∞%
 *           xuống chỉ còn ±25%.
 *     3. Gói đo RTT (0x05) phản hồi tức thì (< 0.05 ms), các sự kiện nhấn/nhả nút
 *        (DOWN/UP/PANIC) xả đích tồn (nếu có) rồi gửi ngay không chờ hẹn giờ.
 *   - Giữ nguyên 100% cấu trúc IOHIDEvent chuẩn đã xác minh ổn định từ v0.4.9
 *     (không dùng cờ 0x000B000B hay mask=0, không kẹt phím hay khóa cảm ứng).
 */

#import <Foundation/Foundation.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <mach/mach_time.h>
#include <math.h>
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

#define DUONGLINK_PORT 19876
#define MAX_CONTACTS 16
#define MAX_PAYLOAD 512

// 4.166667 ms = 240 Hz (đúng nửa chu kỳ 120 Hz từ Windows)
#define SUBSTEP_DELAY_NS 4166667ULL
#define SUBSTEP_MIN_DELTA 0.00015
#define SUBSTEP_MAX_DELTA 0.35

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

// Hàng chờ vi bước nửa sau (chỉ tối đa 1 gói đích chính xác, bắn sau 4.167 ms)
static uint8_t g_half_buf[MAX_PAYLOAD];
static uint16_t g_half_len = 0;
static int g_has_half_step = 0;
static uint64_t g_half_due_ticks = 0;

// Thống kê độ trễ & vi bước (đơn luồng, không cần mutex)
static uint32_t g_stat_dispatched = 0;
static uint32_t g_stat_coalesced = 0;
static uint32_t g_stat_substeps = 0;
static double g_stat_sum_ms = 0.0;
static double g_stat_max_ms = 0.0;
static uint32_t g_ping_max_us = 0;
static uint32_t g_ping_coalesced = 0;

static double ticks_to_ms(uint64_t dt) {
    return ((double)dt * (double)g_timebase.numer / (double)g_timebase.denom) / 1e6;
}

static uint64_t ticks_to_us(uint64_t dt) {
    return (dt * (uint64_t)g_timebase.numer) / ((uint64_t)g_timebase.denom * 1000ULL);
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

static void dispatch_release_all(void) {
    if (!g_hid_client) return;
    g_has_half_step = 0;
    g_half_len = 0;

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

static void dispatch_report(const uint8_t *buf, size_t len) {
    if (len < 4) return;
    uint8_t report_id = buf[0];
    uint8_t flags = buf[1];
    uint8_t count = buf[2];
    if (report_id != 0x04) return;

    if ((flags & 0x01) != 0) {
        dispatch_release_all();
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

// Tạo gói trung điểm (prev + target) * 0.5 cho vi bước 240 Hz.
// Trả về 1 nếu hợp lệ để tách 2 bước, 0 nếu nên gửi thẳng gói gốc.
static int build_midpoint_payload(const uint8_t *target_buf, uint16_t len, uint8_t *mid_out) {
    if (!is_pure_move_payload(target_buf, len)) return 0;
    uint8_t count = target_buf[2];
    if (count == 0 || count > MAX_CONTACTS) return 0;

    memcpy(mid_out, target_buf, len);
    int any_moved = 0;

    for (uint8_t i = 0; i < count; i++) {
        uint8_t *c = mid_out + 4 + i * 8;
        uint8_t cid = c[0];
        if (cid >= MAX_CONTACTS || !g_contacts[cid].active) {
            return 0;
        }
        uint16_t tx_u16 = (uint16_t)c[4] | ((uint16_t)c[5] << 8);
        uint16_t ty_u16 = (uint16_t)c[6] | ((uint16_t)c[7] << 8);
        double tx = (double)tx_u16 / 65535.0;
        double ty = (double)ty_u16 / 65535.0;
        double dx = tx - g_contacts[cid].x;
        double dy = ty - g_contacts[cid].y;
        double dist = fabs(dx) + fabs(dy);

        if (dist > SUBSTEP_MAX_DELTA) {
            return 0;
        }
        if (dist > SUBSTEP_MIN_DELTA) {
            any_moved = 1;
        }

        double mx = 0.5 * (g_contacts[cid].x + tx);
        double my = 0.5 * (g_contacts[cid].y + ty);
        if (mx < 0.0) mx = 0.0;
        if (mx > 1.0) mx = 1.0;
        if (my < 0.0) my = 0.0;
        if (my > 1.0) my = 1.0;

        uint16_t mx_u16 = (uint16_t)llround(mx * 65535.0);
        uint16_t my_u16 = (uint16_t)llround(my * 65535.0);
        c[4] = (uint8_t)(mx_u16 & 0xFF);
        c[5] = (uint8_t)((mx_u16 >> 8) & 0xFF);
        c[6] = (uint8_t)(my_u16 & 0xFF);
        c[7] = (uint8_t)((my_u16 >> 8) & 0xFF);
    }

    return any_moved;
}

static void flush_half_step_if_pending(void) {
    if (g_has_half_step && g_half_len > 0) {
        g_has_half_step = 0;
        dispatch_report(g_half_buf, g_half_len);
        g_half_len = 0;
    }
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

static int recv_frame(int fd, uint8_t *dst, uint16_t *out_len) {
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

static void reply_ping(int cli, const uint8_t *buf) {
    uint8_t pong[12];
    pong[0] = 0x05;
    pong[1] = 0x01;
    pong[2] = 0;
    pong[3] = 0;
    memcpy(pong + 4, buf + 4, 4);

    uint16_t max_us16 = (g_ping_max_us > 65535u) ? 65535u : (uint16_t)g_ping_max_us;
    uint16_t coal16 = (g_ping_coalesced > 65535u) ? 65535u : (uint16_t)g_ping_coalesced;
    g_ping_max_us = 0;
    g_ping_coalesced = 0;

    pong[8] = (uint8_t)(max_us16 & 0xFF);
    pong[9] = (uint8_t)((max_us16 >> 8) & 0xFF);
    pong[10] = (uint8_t)(coal16 & 0xFF);
    pong[11] = (uint8_t)((coal16 >> 8) & 0xFF);
    (void)send(cli, pong, sizeof(pong), 0);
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

    const uint64_t substep_ticks = ns_to_ticks(SUBSTEP_DELAY_NS);

    printf("[duonglinkd v0.5.1] Sẵn sàng trên 127.0.0.1:%d (240 Hz local micro-substep + zero-lock)\n", DUONGLINK_PORT);
    fflush(stdout);

    while (g_running) {
        int cli = accept(srv, NULL, NULL);
        if (cli < 0) continue;
        setsockopt(cli, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
        int rcvbuf = 16384;
        setsockopt(cli, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

        g_has_half_step = 0;
        g_half_len = 0;
        g_stat_dispatched = 0;
        g_stat_coalesced = 0;
        g_stat_substeps = 0;
        g_stat_sum_ms = 0.0;
        g_stat_max_ms = 0.0;
        g_ping_max_us = 0;
        g_ping_coalesced = 0;

        printf("[duonglinkd v0.5.1] DuongLink Windows đã kết nối.\n");
        fflush(stdout);

        uint8_t cur_buf[MAX_PAYLOAD];
        uint16_t cur_len = 0;
        uint8_t next_buf[MAX_PAYLOAD];
        uint16_t next_len = 0;
        int has_next = 0;
        uint8_t mid_buf[MAX_PAYLOAD];
        uint64_t stat_start = mach_absolute_time();

        while (g_running) {
            if (!has_next) {
                // Nếu đang có vi bước nửa sau chờ bắn ở +4.167 ms, chờ bằng select() có timeout chính xác
                if (g_has_half_step) {
                    uint64_t now = mach_absolute_time();
                    if (now >= g_half_due_ticks) {
                        flush_half_step_if_pending();
                        continue;
                    }
                    uint64_t rem_us = ticks_to_us(g_half_due_ticks - now);
                    if (rem_us == 0) rem_us = 1;
                    if (rem_us > 5000ULL) rem_us = 5000ULL;

                    fd_set rfds;
                    FD_ZERO(&rfds);
                    FD_SET(cli, &rfds);
                    struct timeval tv;
                    tv.tv_sec = 0;
                    tv.tv_usec = (suseconds_t)rem_us;

                    int sel = select(cli + 1, &rfds, NULL, NULL, &tv);
                    if (sel < 0) {
                        if (errno == EINTR) continue;
                        break;
                    }
                    if (sel == 0) {
                        // Đã tới đúng mốc +4.167 ms -> xả tọa độ đích chính xác!
                        flush_half_step_if_pending();
                        continue;
                    }
                }

                if (recv_frame(cli, cur_buf, &cur_len) != 0) break;
            } else {
                memcpy(cur_buf, next_buf, next_len);
                cur_len = next_len;
                has_next = 0;
            }

            // Gói đo RTT (0x05): phản hồi ngay không ảnh hưởng vi bước đang hẹn giờ
            if (cur_len >= 8 && cur_buf[0] == 0x05) {
                reply_ping(cli, cur_buf);
                continue;
            }

            if (is_pure_move_payload(cur_buf, cur_len)) {
                // Nếu trong bộ đệm TCP còn gói pure-MOVE mới hơn, gom về gói mới nhất để chống dồn USB
                int read_err = 0;
                while (socket_has_data(cli)) {
                    uint8_t peek_buf[MAX_PAYLOAD];
                    uint16_t peek_len = 0;
                    if (recv_frame(cli, peek_buf, &peek_len) != 0) {
                        read_err = 1;
                        break;
                    }
                    if (peek_len >= 8 && peek_buf[0] == 0x05) {
                        reply_ping(cli, peek_buf);
                        continue;
                    }
                    if (is_pure_move_payload(peek_buf, peek_len)) {
                        memcpy(cur_buf, peek_buf, peek_len);
                        cur_len = peek_len;
                        g_stat_coalesced++;
                        g_ping_coalesced++;
                    } else {
                        memcpy(next_buf, peek_buf, peek_len);
                        next_len = peek_len;
                        has_next = 1;
                        break;
                    }
                }
                if (read_err) break;

                // Nếu ngay phía sau có gói nhấn/nhả nút (has_next), gửi thẳng tọa độ cuối rồi xử lý nút ngay
                if (!has_next && build_midpoint_payload(cur_buf, cur_len, mid_buf)) {
                    // Bước 1/2 (t = 0 ms): đẩy trung điểm ngay lập tức -> 0 ms độ trễ cộng thêm
                    dispatch_report(mid_buf, cur_len);
                    // Bước 2/2 (t = +4.167 ms): hẹn đích chính xác 100%
                    memcpy(g_half_buf, cur_buf, cur_len);
                    g_half_len = cur_len;
                    g_has_half_step = 1;
                    g_half_due_ticks = mach_absolute_time() + substep_ticks;
                    g_stat_substeps++;
                } else {
                    g_has_half_step = 0;
                    g_half_len = 0;
                    dispatch_report(cur_buf, cur_len);
                }
            } else {
                // Sự kiện nhấn/nhả nút (DOWN/UP/PANIC): xả vi bước nửa sau (nếu có) rồi gửi NGAY!
                flush_half_step_if_pending();
                dispatch_report(cur_buf, cur_len);
            }

            uint64_t now = mach_absolute_time();
            if (ticks_to_ms(now - stat_start) >= 2000.0) {
                double avg = g_stat_dispatched ? (g_stat_sum_ms / g_stat_dispatched) : 0.0;
                printf("[duonglinkd v0.5.1] 2s: dispatched=%u substeps=%u coalesced_usb=%u avg_ms=%.2f max_ms=%.2f\n",
                       g_stat_dispatched, g_stat_substeps, g_stat_coalesced, avg, g_stat_max_ms);
                fflush(stdout);
                g_stat_dispatched = 0;
                g_stat_substeps = 0;
                g_stat_coalesced = 0;
                g_stat_sum_ms = 0.0;
                g_stat_max_ms = 0.0;
                stat_start = now;
            }
        }

        dispatch_release_all();
        close(cli);
        printf("[duonglinkd v0.5.1] Ngắt kết nối — đã nhả toàn bộ điểm chạm.\n");
        fflush(stdout);
    }

    dispatch_release_all();
    close(srv);
    return 0;
}
