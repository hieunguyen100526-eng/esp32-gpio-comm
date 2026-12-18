# Giao Diện Truyền Thông Thích Nghi Qua 02 Dây GPIO (ESP32-WROOM-32) — Bản Gọn Dễ Hiểu

Dự án thiết kế giao thức truyền thông giữa **`Tx Task` (Core 1)** và **`Rx Task` (Core 0)** trên cùng 01 bo **ESP32-WROOM-32** qua **02 dây dẫn vật lý**, không dùng ngoại vi truyền thông chuyên dụng (không UART, SPI, I2C, I2S) và không dùng linh kiện ngoài.

---

## 1. Sơ Đồ Đấu Dây (02 Dây Cắm Jumper)

| Dây vật lý | Phía Phát (`Tx` - Core 1) | Phía Thu (`Rx` - Core 0) | Chức năng |
| :---: | :---: | :---: | :--- |
| **Dây 1 (`CLK`)** | **`GPIO 18`** | **`GPIO 19`** *(Pull-down nội)* | Cấp xung nhịp đồng bộ **DDR** (2 bit / 1 chu kỳ xung), bắt tay `RTS` và xung đồng bộ lại `SYNC_BREAK`. |
| **Dây 2 (`DATA`)** | **`GPIO 21`** *(Pull-up nội)* | **`GPIO 22`** *(Pull-up nội)* | Bán song công (2 chiều): trả lời `CTS`, truyền khung dữ liệu `Header + Payload + CRC32` và gửi ngược `1-Byte ACK`. |

---

## 2. Cấu Trúc Code Cực Gọn (Chỉ 4 File Trong `main/`)

Toàn bộ dự án chỉ gồm **4 file ngắn gọn (~750 dòng tổng cộng)**, dùng các cấu trúc C cơ bản dễ đọc nhất (`for`, `if/else`, `FreeRTOS Queue`):

```text
C:\esp32_gpio_comm\
├── CMakeLists.txt
├── sdkconfig.defaults        # Chạy CPU 240 MHz, tối ưu -O2, FreeRTOS 1000 Hz
├── README.md
└── main/
    ├── CMakeLists.txt
    ├── gpio_comm.h           # (~115 dòng) Cấu hình chân, 5 mức tốc độ P0..P4, cấu trúc khung 8B
    ├── gpio_phy.c            # (~240 dòng) Tầng Vật lý: ghi/đọc thanh ghi GPIO DDR, lọc nhiễu 3 mẫu, ACK 1-byte
    ├── gpio_link.c           # (~250 dòng) Tầng Liên kết: Tx Task (Core 1), Rx Task (Core 0), đo dây & tự thích nghi
    └── main.c                # (~185 dòng) Menu điều khiển 4 phím, kiểm chứng dữ liệu & đo tốc độ Goodput
```

---

## 3. Lệnh Build, Nạp Code & Mở Màn Hình Điều Khiển

```powershell
. "C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1"
cd C:\esp32_gpio_comm
idf.py build
idf.py -p COMx flash monitor
```
*(Thay `COMx` bằng cổng COM của bo ESP32, ví dụ `COM3`. Nhấn `Ctrl + ]` để thoát monitor).*

---

## 4. Phím Điều Khiển Trực Tiếp Khi Demo Bảo Vệ

- **`1`**: Bật / Tạm dừng truyền liên tục (**Live Demo** — dùng để rút dây / cắm lại dây dài hoặc ngắn trực tiếp trước giảng viên).
- **`2`**: Đo lại chất lượng đường dây (**Link Training**) và in bảng 5 mức tốc độ `P0..P4`.
- **`3`**: Chạy **Benchmark Báo Cáo Thực Nghiệm** (đo tốc độ Goodput từ gói `4 B` đến `4096 B` và kiểm chứng đúng 100% dữ liệu nhị phân).
- **`4`**: Truyền thử từ **`"hust"`** và **gõ chuỗi bất kỳ từ bàn phím** để truyền qua 2 dây GPIO.
- **`a` / `p`**: Bật Tự động thích nghi (`a`) hoặc Khóa cứng thử một mức tốc độ (`p`) để đối chứng.
