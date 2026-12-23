# Giao Diện Truyền Thông Thích Nghi Qua 02 Dây GPIO (ESP32-WROOM-32)

Dự án thiết kế giao thức truyền thông tốc độ cao, tự thích nghi giữa **`Tx Task` (Core 1)** và **`Rx Task` (Core 0)** trên cùng 01 bo **ESP32-WROOM-32** qua **02 dây dẫn vật lý**, không sử dụng ngoại vi truyền thông chuyên dụng (không UART, SPI, I2C, I2S) và không dùng linh kiện ngoài.

Mã nguồn được tổ chức tinh gọn theo mô hình **OOP trong C (Đóng gói đối tượng `struct`)** kết hợp **Cấu trúc dữ liệu & Giải thuật (DSA)** tối ưu.

---

## 1. Sơ Đồ Đấu Dây (02 Dây Cắm Jumper)

| Dây vật lý | Phía Phát (`s_tx_port` - Core 1) | Phía Thu (`s_rx_port` - Core 0) | Chức năng |
| :---: | :---: | :---: | :--- |
| **Dây 1 (`CLK`)** | **`GPIO 18`** | **`GPIO 19`** *(Pull-down nội)* | Cấp xung nhịp đồng bộ **DDR** (2 bit / 1 chu kỳ xung), bắt tay `RTS` và xung khôi phục `SYNC_BREAK`. |
| **Dây 2 (`DATA`)** | **`GPIO 21`** *(Pull-up nội)* | **`GPIO 22`** *(Pull-up nội)* | Bán song công (2 chiều): trả lời `CTS`, truyền khung `8B Header + Payload + 4B CRC32` và gửi ngược `1-Byte ACK`. |

---

## 2. Kiến Trúc Mã Nguồn Tinh Gọn (4 File OOP + DSA Trong `main/`)

```text
C:\esp32_gpio_comm\
├── CMakeLists.txt
├── sdkconfig.defaults        # Chạy CPU 240 MHz, tối ưu -O2, FreeRTOS 1000 Hz
├── README.md
├── main/
│   ├── CMakeLists.txt
│   ├── gpio_comm.h           # Giao diện chung, bảng 5 mức tốc độ P0..P4, cấu trúc khung 8B
│   ├── gpio_phy.c            # Đối tượng Cổng Vật Lý (phy_port_t): thanh ghi DDR, lọc dội sóng 3 mẫu
│   ├── gpio_link.c           # Đối tượng TxNode & RxNode: Binary Search O(log N) + Cửa sổ trượt Bitwise O(1)
│   └── main.c                # Đối tượng AppCtrl & Bảng điều phối lệnh (Command Dispatch Table)
└── docs/
    ├── DESIGN_AND_PROTOCOL.md             # Tài liệu thiết kế giao thức & thuật toán thích nghi
    ├── EXPERIMENTAL_REPORT_GUIDE.md       # Hướng dẫn đo đạc & mẫu báo cáo kết quả thực nghiệm
    └── DEFENSE_QA_AND_CODE_WALKTHROUGH.md # Giải thích code OOP/DSA & 10 câu hỏi ôn tập bảo vệ
```

---

## 3. Lệnh Build, Nạp Code & Mở Màn Hình Điều Khiển

```powershell
. "C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1"
cd C:\esp32_gpio_comm
idf.py build
idf.py -p COMx flash monitor
```
*(Thay `COMx` bằng cổng COM thực tế của bo ESP32, ví dụ `COM3`. Nhấn `Ctrl + ]` để thoát monitor).*

---

## 4. Các Phím Điều Khiển Trực Tiếp Khi Demo

- **`1`**: Bật / Tạm dừng truyền liên tục (**Live Demo** — rút dây / thay dây dài ngắn trực tiếp mà không làm treo bàn phím).
- **`2`**: Quét đầy đủ bảng 5 mức tốc độ `P0..P4` để lấy số liệu báo cáo.
- **`3`**: Chạy **Benchmark Báo Cáo Thực Nghiệm** (đo song song `Wall Goodput` & `PHY Goodput` từ gói `4 B` đến `4096 B` và kiểm chứng chính xác 100%).
- **`4`**: Truyền thử từ **`"hust"`** và **gõ chuỗi bất kỳ từ bàn phím** truyền qua 2 dây GPIO.
- **`a` / `p` / `h`**: Bật Tự thích nghi (`a`), Khóa cứng Profile để đối chứng (`p`), Hiển thị lại Menu (`h`).
