/*
 * duonglinkd v0.4.6 — Daemon đa chạm IOHIDEvent chuẩn Apple IOKit cho DuongLink
 * Dành cho iPhone iOS 16.1.1 (Dopamine roothide), giao tiếp trực tiếp qua usbmuxd
 * TCP localhost:19876.
 *
 * Cải tiến quan trọng ở v0.4.6 (sửa khựng & delay nút bấm đa chạm trên iOS 16):
 *   1. Đặt kIOHIDEventFieldDigitizerCollection = 1 trên sự kiện cha (parent) và
 *      kIOHIDEventFieldDigitizerIsDisplayIntegrated = 1 trên cả cha lẫn con.
 *   2. Gán tọa độ (x, y) của parent theo ngón đang chạm đầu tiên (không để 0.0, 0.0).
 *   3. Tách chuẩn eventMask từng pha:
 *      - DOWN:   kEventMaskRange | kEventMaskTouch (0x03)
 *      - MOVE:   kEventMaskPosition (0x04) CHỈ khi tọa độ ngón thực sự đổi;
 *                ngón đang đứng yên (như nút WASD/Bắn đang giữ) dùng mask = 0
 *                để không phát xung nhiễu lên các nút khác.
 *      - UP/CANCEL: kEventMaskRange | kEventMaskTouch (0x03, KHÔNG gắn Position).
 */

#import <Foundation/Foundation.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <mach/mach_time.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define DUONGLINK_PORT 19876
#define MAX_CONTACTS 16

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

// Hằng số IOHIDDigitizer chuẩn của Apple IOKit
static const uint32_t kTransducerHand = 3;
static const uint32_t kEventMaskRange = (1u << 0);
static const uint32_t kEventMaskTouch = (1u << 1);
static const uint32_t kEventMaskPosition = (1u << 2);
static const uint32_t kFieldDigitizerCollection = 0x000B000B;
static const uint32_t kFieldIsDisplayIntegrated = 0x000B0019;
static const uint64_t kDuongLinkSenderID = 0x8000000817319372ULL;

typedef struct {
    uint8_t active;
    uint8_t contact_id;
    double x;
    double y;
} TrackedContact;

static TrackedContact g_contacts[MAX_CONTACTS];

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
    int any = 0;
    double px = 0.0, py = 0.0;
    for (int i = 0; i < MAX_CONTACTS; i++) {
        if (g_contacts[i].active) {
            if (!any) {
                px = g_contacts[i].x;
                py = g_contacts[i].y;
            }
            any = 1;
        }
    }
    if (!any) return;

    uint64_t ts = mach_absolute_time();
    IOHIDEventRef parent = p_CreateDigitizer(
        kCFAllocatorDefault, ts, kTransducerHand, 0, 0,
        kEventMaskRange | kEventMaskTouch, 0,
        px, py, 0.0, 0.0, 0.0, false, false, 0);
    if (!parent) return;

    if (p_SetIntValue) {
        p_SetIntValue(parent, kFieldIsDisplayIntegrated, 1);
        p_SetIntValue(parent, kFieldDigitizerCollection, 1);
    }
    if (p_SetSenderID) p_SetSenderID(parent, kDuongLinkSenderID);

    for (int i = 0; i < MAX_CONTACTS; i++) {
        if (!g_contacts[i].active) continue;
        IOHIDEventRef child = p_CreateFinger(
            kCFAllocatorDefault, ts, g_contacts[i].contact_id, g_contacts[i].contact_id,
            kEventMaskRange | kEventMaskTouch,
            g_contacts[i].x, g_contacts[i].y, 0.0, 0.0, 0.0,
            false, false, 0);
        if (child) {
            if (p_SetIntValue) p_SetIntValue(child, kFieldIsDisplayIntegrated, 1);
            p_AppendEvent(parent, child, 0);
            CFRelease(child);
        }
        g_contacts[i].active = 0;
    }

    p_DispatchEvent(g_hid_client, parent);
    CFRelease(parent);
}

static void handle_report_payload(const uint8_t *buf, size_t len) {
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

    uint64_t ts = mach_absolute_time();
    Boolean any_touch = false;
    uint32_t parent_mask = 0;
    double parent_x = 0.0, parent_y = 0.0;
    int has_parent_pos = 0;

    uint32_t child_masks[MAX_CONTACTS];
    if (count > MAX_CONTACTS) count = MAX_CONTACTS;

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
        if (in_contact) {
            any_touch = true;
            if (!has_parent_pos) {
                parent_x = nx;
                parent_y = ny;
                has_parent_pos = 1;
            }
        } else if (!has_parent_pos) {
            parent_x = nx;
            parent_y = ny;
        }

        uint32_t cmask = 0;
        if (phase == 1) {
            // DOWN: chỉ bật Range | Touch (chạm xuống tại vị trí mới)
            cmask = kEventMaskRange | kEventMaskTouch;
        } else if (phase == 2) {
            // MOVE: chỉ bật Position nếu tọa độ thực sự thay đổi so với lần trước
            int moved = 1;
            if (cid < MAX_CONTACTS && g_contacts[cid].active) {
                if (fabs(g_contacts[cid].x - nx) < 1e-6 && fabs(g_contacts[cid].y - ny) < 1e-6) {
                    moved = 0;
                }
            }
            cmask = moved ? kEventMaskPosition : 0;
        } else {
            // UP / CANCEL: chỉ bật Range | Touch (KHÔNG gắn Position)
            cmask = kEventMaskRange | kEventMaskTouch;
        }
        child_masks[i] = cmask;
        parent_mask |= cmask;
    }
    if (parent_mask == 0) return;

    IOHIDEventRef parent = p_CreateDigitizer(
        kCFAllocatorDefault, ts, kTransducerHand, 0, 0,
        parent_mask, 0, parent_x, parent_y, 0.0, 0.0, 0.0,
        any_touch, any_touch, 0);
    if (!parent) return;

    if (p_SetIntValue) {
        p_SetIntValue(parent, kFieldIsDisplayIntegrated, 1);
        p_SetIntValue(parent, kFieldDigitizerCollection, 1);
    }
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

        if (cid < MAX_CONTACTS) {
            g_contacts[cid].active = in_contact ? 1 : 0;
            g_contacts[cid].contact_id = cid;
            g_contacts[cid].x = nx;
            g_contacts[cid].y = ny;
        }

        IOHIDEventRef child = p_CreateFinger(
            kCFAllocatorDefault, ts, cid, cid, child_masks[i],
            nx, ny, 0.0, in_contact ? 1.0 : 0.0, 0.0,
            in_contact, in_contact, 0);
        if (child) {
            if (p_SetIntValue) p_SetIntValue(child, kFieldIsDisplayIntegrated, 1);
            p_AppendEvent(parent, child, 0);
            CFRelease(child);
        }
    }

    p_DispatchEvent(g_hid_client, parent);
    CFRelease(parent);
}

static int recv_exact(int fd, uint8_t *dst, size_t n) {
    size_t got = 0;
    while (got < n) {
        ssize_t r = recv(fd, dst + got, n - got, 0);
        if (r <= 0) return -1;
        got += (size_t)r;
    }
    return 0;
}

int main(void) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);
    memset(g_contacts, 0, sizeof(g_contacts));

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

    printf("[duonglinkd v0.4.6] Sẵn sàng lắng nghe trên 127.0.0.1:%d (usbmux-direct)\n", DUONGLINK_PORT);
    fflush(stdout);

    while (g_running) {
        int cli = accept(srv, NULL, NULL);
        if (cli < 0) continue;
        setsockopt(cli, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
        printf("[duonglinkd v0.4.6] DuongLink Windows đã kết nối.\n");
        fflush(stdout);

        uint8_t hdr[2];
        uint8_t payload[512];
        while (g_running) {
            if (recv_exact(cli, hdr, 2) != 0) break;
            uint16_t plen = (uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8);
            if (plen == 0 || plen > sizeof(payload)) break;
            if (recv_exact(cli, payload, plen) != 0) break;
            handle_report_payload(payload, plen);
        }

        dispatch_release_all();
        close(cli);
        printf("[duonglinkd v0.4.6] Ngắt kết nối — đã nhả toàn bộ điểm chạm.\n");
        fflush(stdout);
    }

    dispatch_release_all();
    close(srv);
    return 0;
}
