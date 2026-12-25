# Scara34 — Điều khiển servo Fastech cho SCARA 3-4 trục

Bản tách ra từ `Source/` để hỗ trợ `AXIS_3` và `AXIS_4`, chạy trên **laptop** giao tiếp driver servo qua USB-RS485 (SDK Fastech Plus-R, Linux x86_64).

## Nội dung
- `lib/`: header SDK + thư viện `libEziMOTIONPlusR.so*` (amd64 Linux, dùng cho laptop/WSL).
- `source/axis_controller.*`: quản lý đa trục, record/go, position table (đã thêm `AXIS_3`, `AXIS_4`).
- `source/DriverConnection.*`: kết nối/bật-tắt servo Fastech.
- `source/tc_6axis.cpp`: CLI chính.
- `source/serial_controller.*`: lớp serial termios (tiện ích, chưa nối vào CLI).
- `Makefile`: build CLI.

Không mang theo GUI/Qt/camera (phục vụ hàn cũ) và `lib_rasp` (chạy trên laptop không cần Raspberry).

## Build & chạy
```bash
cd Scara34
make AXIS=AXIS_4    # hoặc AXIS=AXIS_3 (mặc định AXIS_4)
./test
```
Clean:
```bash
make clean
```

## Cấu hình kết nối mặc định
Trong `axis_controller.cpp`:
- Cổng: `/dev/ttyUSB0`, baud `115200`
- Nhiều slave trên cùng cổng, slave ID `0..AXIS_COUNT-1`

Nếu Linux không cho mở cổng serial, thêm user vào group `dialout` (hoặc dùng udev rule cho USB-RS485).

## Lệnh CLI
`on`, `off`, `home`, `record`, `save pos`, `mode` / `mode record` / `mode save`,
`stop`, `clear`, `getpos`, `go`, `movepos`, `go pos`, `postable`, `print table`,
`setpos`, `q`.

## Ghi chú
- `home` hiện là move tuyệt đối về pulse `0`, không phải homing theo cảm biến home.
- Đây mới là tầng điều khiển trục (pulse); chưa có động học SCARA, I/O pick-place, vision/AI phân loại đồng xu.
