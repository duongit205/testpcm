# DuongLink 0.4 (Bản thử Windows — USB không jailbreak)

Ứng dụng Windows viết bằng Python + PySide6 native dành cho iPhone kết nối qua cáp USB, thay thế kiến trúc WDA HTTP cũ (gây trễ và khựng WASD).

## Kiến trúc đã triển khai

1. **Giao diện PySide6 native (`duonglink/ui/`)**
   - `VideoViewportWidget` hiển thị trực tiếp khung hình RGB24 bằng `QImage` zero-copy buffer kèm HUD hiển thị FPS thực đo, độ trễ giải mã (ms) và các điểm chạm đang giữ.
   - `RawInputEventFilter(QAbstractNativeEventFilter)` gắn thẳng vào vòng lặp thông điệp Win32.
2. **Chuột Windows Raw Input (`duonglink/input/raw_input.py`)**
   - Gọi trực tiếp `RegisterRawInputDevices` và `GetRawInputData` (`WM_INPUT`) qua `ctypes.windll.user32`, lấy delta tương đối `lLastX`/`lLastY` không qua gia tốc chuột Windows và tách riêng `RawInputParser` để kiểm thử tự động.
3. **Động cơ đa chạm giữ nguyên ID (`duonglink/input/touch_engine.py`)**
   - Cấp phát khe cố định: `ID 1` (WASD), `ID 2` (rê chuột camera), `ID 3` (bắn), `ID 4..10` (phím hành động).
   - Khi chuyển `W → W+D → D` (và mọi tổ hợp 8 hướng WASD), luôn giữ nguyên `contact_id = 1` và chỉ gửi `UP` khi nhả hết cả 4 phím WASD.
   - Hỗ trợ đồng thời di chuyển + rê chuột + bắn trong cùng một `MultiTouchFrame` nguyên tử; tự động re-center khe ngắm khi chạm biên mà không làm gián đoạn WASD hay nút bắn.
   - Nhả toàn bộ điểm chạm ngay lập tức (`panic_release`) khi nhấn `Esc`, mất focus cửa sổ hoặc mất kết nối USB.
4. **USB HID qua `pymobiledevice3` (`duonglink/hid/pymobiledevice3_hid.py`)**
   - Mở userspace tunnel qua `CoreDeviceProxy` trên iOS 17.4+ không cần quyền Admin trên Windows ([pymobiledevice3 iOS 17+ tunnels](https://github.com/doronz88/pymobiledevice3/blob/master/docs/guides/ios17-tunnels.md)).
   - Tự động kiểm tra dịch vụ `com.apple.coredevice.hid.universalhidservice` (`dtuhidd`, kèm khoảng chờ xác thực `0.5s` theo [Issue #2036](https://github.com/doronz88/pymobiledevice3/issues/2036)).
5. **Video USB giải mã native (`duonglink/video/`)**
   - `NativeVideoDecoder` giải mã H.264 Annex-B độ trễ thấp trực tiếp bằng **PyAV (FFmpeg C binding)**.
   - `QuickTimePipeVideoSource` đọc luồng H.264 Annex-B qua pipe từ cầu nối QuickTime USB ([quicktime_video_hack](https://github.com/danielpaulus/quicktime_video_hack)) cho iOS 17.4.1, kèm `SyntheticH264VideoSource` để chạy kiểm thử Loopback không cần iPhone.

## Lưu ý tương thích quan trọng trên iOS 17.4.1 (không jailbreak)

- Theo tài liệu và issue chính thức của `pymobiledevice3`, hai dịch vụ CoreDevice mới gồm `com.apple.coredevice.hid.universalhidservice` (`dtuhidd`) và `com.apple.coredevice.screencaptureservice` (`dtremotedisplayd`) đi kèm DeveloperDiskImage thế hệ Xcode 27 / iOS 27+ ([Issue #2197](https://github.com/doronz88/pymobiledevice3/issues/2197), [Issue #2151](https://github.com/doronz88/pymobiledevice3/issues/2151)).
- Khi chạy trên iPhone iOS 17.4.1, lệnh **Dò iPhone USB** (`python -m duonglink --probe`) sẽ kiểm tra trực tiếp danh sách dịch vụ RSD trên máy thật và thông báo chính xác dịch vụ nào sẵn có.
- **Mục tiêu 60 FPS**: chưa xác nhận đạt 60 FPS thực tế trên iPhone iOS 17.4.1 cho tới khi đo trực tiếp trên Windows có cáp USB nối máy thật (xem thêm `scripts/benchmark_local.py` cho số đo cục bộ của riêng pipeline giải mã H.264 + `TouchEngine`).

## Cài đặt và đóng gói bản thử trên Windows 10/11

1. Cài Python 3.11+ và Apple Mobile Device Support (iTunes bản tải từ apple.com hoặc Apple Devices).
2. Giải nén gói `DuongLink_0.4_trial.zip`, mở Command Prompt trong thư mục vừa giải nén và chạy:
   ```bat
   build_windows.bat
   ```
3. Kiểm tra nhanh kết nối iPhone USB:
   ```bat
   run_duonglink.bat --probe
   ```
4. Khởi chạy giao diện chính:
   ```bat
   run_duonglink.bat
   ```
   - Nhấn **F2** để khóa chuột ngắm, **Esc** để nhả toàn bộ điểm chạm và mở khóa chuột ngay lập tức.
