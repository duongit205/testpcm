# Hướng dẫn biên dịch & chạy `duonglinkd` trên iPhone 11 iOS 16.1.1 (Dopamine roothide)

`duonglinkd` là daemon đa chạm `IOHIDEvent` riêng của **DuongLink 0.4**, giao tiếp trực tiếp qua cáp Lightning USB (`usbmux forward 19876`) với độ trễ thấp, giữ nguyên `contact_id` xuyên suốt `W → W+D → D` và tự nhả toàn bộ điểm chạm khi nhấn `Esc` hoặc rút cáp.

## Cách 1: Tự biên dịch `.deb` miễn phí bằng GitHub Actions (không cần máy Mac)
1. Tạo một repository mới trên GitHub và đẩy toàn bộ thư mục `DuongLink_0.4` lên.
2. Vào tab **Actions** → chọn workflow **Build duonglinkd (iOS 16.1.1 roothide)** → bấm **Run workflow**.
3. Sau ~2 phút, tải về tệp artifact `duonglinkd-roothide-deb` (chứa file `.deb` chuẩn `roothide`).
4. Chép tệp `.deb` sang iPhone 11 (iOS 16.1.1 Dopamine roothide), cài qua **Sileo / Zebra** hoặc terminal (`dpkg -i`).

## Cách 2: Biên dịch cục bộ (nếu bạn có WSL/Linux hoặc macOS đã cài Theos)
```bash
cd ios_daemon/duonglinkd
make package FINALPACKAGE=1 THEOS_PACKAGE_SCHEME=roothide
```

## Chạy `duonglinkd` và kết nối với DuongLink 0.4 trên Windows
1. Trên iPhone 11 (mở NewTerm / SSH):
   ```bash
   sudo duonglinkd
   ```
   Khi thấy dòng `[duonglinkd] Sẵn sàng lắng nghe trên 127.0.0.1:19876` là đã sẵn sàng.
2. Cắm cáp Lightning vào PC Windows, mở `run_duonglink.bat`, bấm **Dò iPhone USB**, rồi bấm **Kết nối duonglinkd (:19876)**.
3. Nhấn **F2** để khóa chuột ngắm và thử di chuyển `W → W+D → D` + rê chuột + bắn; nhấn **Esc** để nhả toàn bộ điểm chạm.
