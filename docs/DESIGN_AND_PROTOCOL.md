# Tài Liệu Mô Tả Thiết Kế Giao Thức & Cơ Chế Thích Nghi Kênh Truyền

## 1. Kiến Trúc Tổng Thể & Mô Hình Đóng Gói Hướng Đối Tượng (OOP trong C)

Hệ thống truyền thông hoạt động giữa 2 tiến trình FreeRTOS chạy độc lập trên 2 nhân CPU (240 MHz) của cùng một bo mạch **ESP32-WROOM-32**. Toàn bộ phần cứng và trạng thái giao thức được đóng gói chặt chẽ thành các đối tượng độc lập (không sử dụng biến toàn cục rời rạc):

- **Phía Phát (`Core 1 - APP_CPU`)**: Đối tượng trạm phát `tx_node_t s_tx` điều khiển đối tượng cổng vật lý `phy_port_t s_tx_port` (`GPIO 18` cho `CLK`, `GPIO 21` cho `DATA`).
- **Phía Thu (`Core 0 - PRO_CPU`)**: Đối tượng trạm thu `rx_node_t s_rx` điều khiển đối tượng cổng vật lý `phy_port_t s_rx_port` (`GPIO 19` cho `CLK`, `GPIO 22` cho `DATA`).

```mermaid
flowchart LR
    subgraph ESP32["Bo mạch ESP32-WROOM-32 (240 MHz)"]
        subgraph C1["CPU Core 1 (APP_CPU)"]
            APP1["AppCtrl (main.c)"] --> Q_TX["s_tx.queue"] --> TX_NODE["TxNode (gpio_link.c)"] --> TX_PORT["s_tx_port (GPIO 18, 21)"]
        end
        subgraph C0["CPU Core 0 (PRO_CPU)"]
            RX_PORT["s_rx_port (GPIO 19, 22)"] --> RX_NODE["RxNode (gpio_link.c)"] --> Q_RX["s_rx.queue"] --> APP2["AppCtrl (main.c)"]
        end
    end

    TX_PORT -- "Dây 1 (CLK / RTS / SYNC_BREAK): GPIO 18 ===> GPIO 19" --> RX_PORT
    TX_PORT <-- "Dây 2 (Half-Duplex DATA / CTS / 1-Byte ACK): GPIO 21 <===> GPIO 22" --> RX_PORT
```

Hai đối tượng `s_tx` và `s_rx` **cô lập bộ nhớ giao thức 100%**: mọi dữ liệu, lệnh đồng bộ cấu hình (`SET_PROFILE`), khung đo dây (`TRAIN`) và phản hồi lỗi (`ACK`) đều đi qua 02 sợi dây dẫn vật lý bên ngoài.

---

## 2. Thiết Kế Tầng Vật Lý (PHY — `gpio_phy.c`)

### 2.1. Biểu diễn dữ liệu & Đồng bộ xung nhịp DDR (Double Data Rate)
- **Dây 1 (`CLK`)**: Đơn hướng do `s_tx_port` cấp xung, trạng thái nghỉ mức `0` (`s_rx_port` bật `Pull-down` nội để khi tuột dây tự rơi sạch về `0`).
- **Dây 2 (`DATA`)**: Bán song công (Half-Duplex), mặc định cả 2 cổng đều ở chế độ **Input (`Hi-Z`)** có `Pull-up` nội giữ dây ở mức `1` (kèm xung nạp tụ nhanh 6 chu kỳ trước khi nhả Hi-Z) chống xung đột dòng điện.
- **Mã hóa DDR (2 bit / 1 chu kỳ xung nhịp)**:
  - **Bit chẵn (`0, 2, 4, 6`)**: Chốt ở sườn lên của `CLK` (`0 -> 1`).
  - **Bit lẻ (`1, 3, 5, 7`)**: Chốt ở sườn xuống của `CLK` (`1 -> 0`).
  - Giúp **nhân đôi tốc độ truyền** trên cùng tần số đóng cắt vật lý của dây dẫn.

### 2.2. Bộ Lọc Nhiễu Dội Sóng (Ringing) & Biểu Quyết Đa Số 3 Mẫu Cho Dây Dài
Khi cờ `filter_noise = true` được bật ở các cấu hình dây dài (`P0, P1, P2`), tầng PHY kích hoạt lọc số trên cả hai dây:
- **Lọc sườn xung `CLK` (`port_wait_clk`)**: Khi thấy cạnh xung mục tiêu, chờ `16 chu kỳ (~67 ns)` cho qua vùng dao động dội sóng đầu sườn, sau đó lấy **3 mẫu cách nhau `20 chu kỳ (~83 ns)`** biểu quyết đa số (`sum >= 2` mới công nhận cạnh xung thật).
- **Lọc mức dữ liệu `DATA` (`pin_read_majority3`)**: Lấy 3 mẫu cách nhau `20 chu kỳ` bầu chọn đa số `>= 2/3`, áp dụng cho cả chiều nhận dữ liệu lẫn chiều đọc byte phản hồi `ACK`.

### 2.3. Bắt tay `RTS/CTS`, Đảo chiều `1-Byte ACK` Thích Nghi & Chống Xung Đột Bus
1. **`RTS / CTS`**: `Tx` kéo `CLK = 1` chờ `Rx` kéo `DATA = 0` (tối đa `3 ms`). Ngay khi bắt tay xong, mỗi nhân khóa ngắt cục bộ ngắn hạn trên spinlock riêng (`p->mux`) để truyền khung từ `IRAM_ATTR` với độ trễ jitter bằng 0.
2. **Chống xung đột khi lỗi Header (`port_wait_bus_idle`)**: Nếu 8 byte Header sai `CRC-8`, `Rx` giữ chặt `DATA` ở Input và đợi dây `CLK` lặng hoàn toàn ở mức `0` đủ `180 µs` (hoặc sang `RTS` mới giữ mức `1` trên `40 µs`), đảm bảo `Tx` đã phát xong Payload trước khi `Rx` lắng nghe khung mới.
3. **Đảo chiều `1-Byte ACK` co giãn theo Profile**: Chu kỳ xung đọc `ACK` bằng `setup_cycles + hold_cycles` (tự giãn tới `~4 µs` ở `P0` cho dây rất dài). Mã phản hồi gồm: `0x5A` (`ACK_CODE_OK`), `0xA5` (`ACK_CODE_CRC_ERROR`), `0x3C` (`ACK_CODE_BUSY`).
4. **`SYNC_BREAK (350 µs)`**: `Tx` giữ `CLK = 1` liên tục `350 µs` (> ngưỡng `150 µs` của `CTS`) để ép `Rx` reset về cấu hình an toàn `P0` sau sự cố đứt/cắm lại dây.

---

## 3. Cấu Trúc Khung Tin & Toàn Vẹn Dữ Liệu Nhị Phân

Mỗi khung truyền trên dây gồm **8 Byte Header + Payload (0..512 Bytes) + CRC-32 (0 hoặc 4 Bytes)**:

| Byte | Tên trường | Ý nghĩa |
| :---: | :--- | :--- |
| `0` | `magic` | Hằng số `0xA5` (`10100101b`) nhận diện đầu khung. |
| `1` | `frame_type` | `DATA (1)`, `PING (2)`, `TRAIN (3)`, `SET_PROFILE (4)`. |
| `2` | `flags` | Cờ phân mảnh bản tin lớn: `FLAG_FIRST_PART (0x01)`, `FLAG_LAST_PART (0x02)`. |
| `3` | `seq_num` | Số thứ tự khung (`0..255`). Tách riêng `tx->data_seq` (chỉ tăng trên khung `DATA`) và `tx->ctrl_seq` (cho `PING/TRAIN`) chống trùng số hiệu khi quay vòng 256. |
| `4..5`| `payload_len`| Độ dài thực tế của dữ liệu nhị phân đi kèm (`0..512` bytes). |
| `6` | `param` | Mã cấu hình tốc độ cần đồng bộ trong khung `SET_PROFILE`. |
| `7` | `header_crc8`| Mã `CRC-8` (Mask ROM) bảo vệ 7 byte Header trên. |
| `8..N`| `payload` + `crc32` | Dữ liệu nhị phân tùy ý + 4 byte `CRC-32` chuẩn IEEE 802.3 (Mask ROM). |

---

## 4. Thuật Toán Tự Động Thích Nghi Kênh Truyền (DSA — `gpio_link.c`)

Hệ thống định nghĩa bảng **5 mức cấu hình sắp xếp tăng dần (`P0` $\rightarrow$ `P4`)**:

| Mức | Tên cấu hình | `setup / hold` (chu kỳ) | Lọc nhiễu 3 mẫu (`CLK` + `DATA` + `ACK`) | Trở kháng lái GPIO | Khung `MTU` | Phạm vi dây phù hợp |
| :-: | :--- | :---: | :---: | :---: | :---: | :--- |
| **P0** | `P0_SAFE_200K` | `450 / 500` | **Bật** | `CAP_1` (~70 Ω chống dội sóng) | `64 B` | Khởi tạo, dây rất dài (5–10m), nhiễu nặng |
| **P1** | `P1_LONG_550K` | `180 / 220` | **Bật** | `CAP_1` (~70 Ω chống dội sóng) | `128 B` | Dây dài (3–5m) |
| **P2** | `P2_MED_1.1M` | `90 / 130` | **Bật** | `CAP_1` (~70 Ω chống dội sóng) | `256 B` | Dây trung bình - dài (1.5–3m) |
| **P3** | `P3_FAST_2.1M` | `35 / 65` | Tắt | `CAP_2` (Chuẩn tốc độ cao) | `512 B` | Dây vừa (0.5–1.5m) |
| **P4** | `P4_TURBO_3.3M` | `15 / 45` | Tắt | `CAP_2` (Chuẩn tốc độ cao) | `512 B` | Dây jumper ngắn (10–40 cm) |

### Hai Giải Thuật Thích Nghi Tối Ưu:
1. **Pha 1 — Tìm kiếm nhị phân `Binary Search O(log N)` trong Link Training (`tx_train_channel`)**:
   - Do khả năng thông qua của kênh truyền có **tính đơn điệu** theo tốc độ (`PASS` ở các mức thấp và `FAIL` khi vượt ngưỡng vật lý của dây dài), khi tự động khôi phục kết nối, `TxNode` kiểm tra mốc nền `P0` rồi thực hiện **Tìm kiếm nhị phân trên đoạn `[P1..P4]`**.
   - Giải thuật tìm ra cấu hình sạch tối đa chỉ sau `2–3` phép thử thay vì quét tuần tự `O(N)`, giảm một nửa thời gian khôi phục đường truyền khi thay dây. *(Khi người dùng nhấn phím `[2]` phục vụ đo báo cáo, hệ thống hỗ trợ chế độ `full_scan` quét đủ cả 5 hàng).*
2. **Pha 2 — Cửa sổ trượt nhị phân `Bitwise Sliding Window O(1)` khi đang truyền (`tx_adapt_online`)**:
   - Lịch sử 16 khung truyền gần nhất được nén vào một thanh ghi trượt 16-bit `tx->err_window` (`bit 1 = lỗi`, `bit 0 = thành công`):
     ```c
     tx->err_window = (uint16_t)((tx->err_window << 1) | (frame_ok ? 0U : 1U));
     ```
   - **Hạ tốc độ tức thì trong `O(1)`**: Bắt được cả **lỗi cụm liên tiếp** (`(tx->err_window & 0x03) == 0x03`) lẫn **nhiễu rải rác chập chờn** (`__builtin_popcount(tx->err_window) >= 3`, tương đương tỷ lệ lỗi khung `FER >= 18.75%` trong 16 khung gần nhất).
   - **Tăng tốc độ thận trọng**: Khi đạt chuỗi `120` khung liên tiếp hoàn toàn sạch (`tx->err_window == 0`), hệ thống tự động nâng thử +1 bậc tốc độ lên tới trần sạch của dây.
