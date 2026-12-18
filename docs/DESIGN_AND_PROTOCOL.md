# Tài Liệu Mô Tả Thiết Kế Giao Thức & Cơ Chế Thích Nghi Kênh Truyền

## 1. Kiến Trúc Tổng Thể Hệ Thống

Hệ thống truyền thông hoạt động giữa 2 tiến trình FreeRTOS chạy độc lập trên 2 nhân CPU (240 MHz) của cùng một bo mạch **ESP32-WROOM-32**:
- **`Tx Task` (`Core 1 - APP_CPU`)**: Chỉ điều khiển `TX_CLK (GPIO 18)` và `TX_DATA (GPIO 21)`.
- **`Rx Task` (`Core 0 - PRO_CPU`)**: Chỉ điều khiển `RX_CLK (GPIO 19)` và `RX_DATA (GPIO 22)`.

```mermaid
flowchart LR
    subgraph ESP32["Bo mạch ESP32-WROOM-32 (240 MHz)"]
        subgraph C1["CPU Core 1"]
            APP1["Ứng dụng gửi"] --> Q_TX["Tx Queue"] --> TX_TASK["Tx Task (gpio_link.c)"] --> TX_PHY["Tx PHY (gpio_phy.c)"]
        end
        subgraph C0["CPU Core 0"]
            RX_PHY["Rx PHY (gpio_phy.c)"] --> RX_TASK["Rx Task (gpio_link.c)"] --> Q_RX["Rx Queue"] --> APP2["Ứng dụng nhận"]
        end
    end

    TX_PHY -- "Dây 1 (CLK / RTS / SYNC_BREAK): GPIO 18 ===> GPIO 19" --> RX_PHY
    TX_PHY <-- "Dây 2 (Half-Duplex DATA / CTS / 1-Byte ACK): GPIO 21 <===> GPIO 22" --> RX_PHY
```

Hai tiến trình **cô lập bộ nhớ giao thức 100%**: mọi dữ liệu, lệnh đồng bộ cấu hình (`SET_PROFILE`) và phản hồi lỗi (`ACK`) đều đi qua 02 sợi dây dẫn vật lý bên ngoài.

---

## 2. Thiết Kế Tầng Vật Lý (PHY — `gpio_phy.c`)

### 2.1. Biểu diễn dữ liệu & Đồng bộ xung nhịp DDR (Double Data Rate)
- **Dây 1 (`CLK`)**: Đơn hướng do `Tx` cấp xung, trạng thái nghỉ ở mức `0` (`RX_CLK` bật `Pull-down` nội để khi tuột dây tự rơi về `0`).
- **Dây 2 (`DATA`)**: Bán song công (Half-Duplex), mặc định cả 2 đầu đều ở chế độ **Input (`Hi-Z`)** có `Pull-up` nội giữ dây ở mức `1` để tránh xung đột dòng điện.
- **Mã hóa DDR (2 bit / 1 chu kỳ xung nhịp)**:
  - **Bit chẵn (`0, 2, 4, 6`)**: `Tx` đặt bit lên `DATA`, đợi `setup_cycles`, kéo `CLK` từ `0 -> 1` (sườn lên), giữ trong `hold_cycles`.
  - **Bit lẻ (`1, 3, 5, 7`)**: `Tx` đặt bit lên `DATA`, đợi `setup_cycles`, hạ `CLK` từ `1 -> 0` (sườn xuống), giữ trong `hold_cycles`.
  - So với truyền đơn sườn (SDR), DDR **tăng gấp đôi tốc độ truyền** trên cùng một tần số đóng cắt của dây dẫn.

### 2.2. Quy trình Bắt tay `RTS/CTS` & Đảo chiều `1-Byte ACK`
Trước và sau mỗi khung tin, 2 dây thực hiện bắt tay chặt chẽ để triệt tiêu độ trễ ngắt hệ điều hành (jitter):
1. **`RTS (Request To Send)`**: `Tx` kéo `CLK = 1` và đợi `Rx` kéo `DATA = 0` (tối đa `3 ms`). Nếu tuột 1 trong 2 dây, bước này hết giờ ngay mà không gây treo.
2. **`CTS (Clear To Send)`**: `Rx` thấy `CLK == 1`, tạm che ngắt cục bộ (`portENTER_CRITICAL`), kéo `DATA = 0` báo sẵn sàng. `Tx` thấy `DATA == 0` cũng che ngắt cục bộ, hạ `CLK = 0`, đợi `2 µs` cho `Rx` nhả dây về Input rồi bắt đầu bắn khung dữ liệu ở tốc độ cao từ bộ nhớ `IRAM_ATTR`.
3. **Đảo chiều `1-Byte ACK`**: Phát xong khung, `Tx` chuyển `DATA` về Input. `Rx` kiểm tra mã `CRC-32`, kéo `DATA = 0` báo sẵn sàng rồi dịch 1 byte mã phản hồi theo 4 xung `CLK` của `Tx`:
   - `0x5A` (`01011010`): `ACK_CODE_OK` — Nhận đúng 100%.
   - `0xA5` (`10100101`): `ACK_CODE_CRC_ERROR` — Lỗi CRC, yêu cầu gửi lại.
   - `0x3C` (`00111100`): `ACK_CODE_BUSY` — Hàng đợi bên thu đang đầy tạm thời.
4. **`SYNC_BREAK (350 µs)`**: Khi cần khôi phục đồng bộ sau sự cố đứt/cắm lại dây, `Tx` giữ `CLK = 1` liên tục `350 µs` (> ngưỡng `150 µs` của `CTS`), ép `Rx` hủy khung dở và trở về cấu hình an toàn `P0`.

---

## 3. Cấu Trúc Khung Tin & Toàn Vẹn Dữ Liệu Nhị Phân

Mỗi khung truyền trên dây gồm **8 Byte Header + Payload (0..512 Bytes) + CRC-32 (0 hoặc 4 Bytes)**:

| Byte | Tên trường | Ý nghĩa |
| :---: | :--- | :--- |
| `0` | `magic` | Hằng số `0xA5` nhận diện đầu khung. |
| `1` | `frame_type` | `DATA (1)`, `PING (2)`, `TRAIN (3)`, `SET_PROFILE (4)`. |
| `2` | `flags` | Cờ cắt/ghép bản tin lớn: `FLAG_FIRST_PART (0x01)`, `FLAG_LAST_PART (0x02)`. |
| `3` | `seq_num` | Số thứ tự khung (`0..255`) phục vụ **Stop-and-Wait ARQ** và lọc khung trùng lặp. |
| `4..5`| `payload_len`| Độ dài thực tế của dữ liệu nhị phân đi kèm (`0..512` bytes). |
| `6` | `param` | Mã cấu hình tốc độ cần đồng bộ trong khung `SET_PROFILE`. |
| `7` | `header_crc8`| Mã `CRC-8` (tính qua Mask ROM) bảo vệ tính chính xác của 7 byte Header trên. |
| `8..N`| `payload` + `crc32` | Dữ liệu nhị phân tùy ý + 4 byte `CRC-32` chuẩn IEEE 802.3 (Mask ROM). |

Nhờ định khung theo trường độ dài `payload_len` (được bảo vệ riêng bởi `CRC-8`), giao thức truyền được **mọi dữ liệu nhị phân bất kỳ** (kể cả chứa `0x00`, `0xFF`, `0xA5`) đảm bảo đúng nội dung, kích thước và thứ tự.

---

## 4. Cơ Chế Tự Động Thích Nghi Kênh Truyền (`gpio_link.c`)

Hệ thống định nghĩa **5 mức cấu hình (`P0` $\rightarrow$ `P4`)** điều chỉnh đồng bộ 4 tham số vật lý theo chiều dài dây:

| Mức | Tên cấu hình | `setup / hold` (chu kỳ) | Lọc nhiễu 3 mẫu | Trở kháng lái GPIO | Khung `MTU` | Phạm vi dây phù hợp |
| :-: | :--- | :---: | :---: | :---: | :---: | :--- |
| **P0** | `P0_SAFE_200K` | `450 / 500` | **Bật** | `CAP_1` (~70 Ω chống dội sóng) | `64 B` | Khởi tạo, dây rất dài (5–10m), nhiễu nặng |
| **P1** | `P1_LONG_550K` | `180 / 220` | **Bật** | `CAP_1` (~70 Ω chống dội sóng) | `128 B` | Dây dài (3–5m) |
| **P2** | `P2_MED_1.1M` | `80 / 110` | **Bật** | `CAP_1` (~70 Ω chống dội sóng) | `256 B` | Dây trung bình - dài (1.5–3m) |
| **P3** | `P3_FAST_2.1M` | `35 / 65` | Tắt | `CAP_2` (Chuẩn tốc độ cao) | `512 B` | Dây vừa (0.5–1.5m) |
| **P4** | `P4_TURBO_3.3M` | `15 / 45` | Tắt | `CAP_2` (Chuẩn tốc độ cao) | `512 B` | Dây jumper ngắn (10–40 cm) |

### Quy trình thích nghi tự động 2 pha:
1. **Pha 1 — Đo dây tự động (`Link Training`)**: Tự động chạy khi bật mạch hoặc ngay khi cắm dây lại. `Tx` thử lần lượt từ `P0` lên `P4` với mẫu xung kiểm tra khắc nghiệt (`0xAA, 0x55, 0x01, 0xFE`) và tự khóa vào mức nhanh nhất đạt `100%` không lỗi CRC.
2. **Pha 2 — Điều chỉnh trực tuyến khi đang truyền (`Online Adaptation`)**:
   - Gặp **2 khung lỗi liên tiếp**: Tự động hạ ngay 1 bậc tốc độ để giữ kết nối ổn định.
   - Truyền tốt **120 khung liên tiếp không lỗi**: Tự động nâng thử 1 bậc tốc độ (tối đa tới trần sạch của dây).
   - Khi rút dây: Tự động chuyển sang trạng thái chờ, phát xung thăm dò mỗi `80 ms`, ngay khi cắm dây mới vào sẽ tự đo lại dây và truyền nối tiếp gói tin đang dở mà không mất byte nào.
