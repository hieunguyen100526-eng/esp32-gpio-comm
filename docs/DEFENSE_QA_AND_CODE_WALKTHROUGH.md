# Cẩm Nang Ôn Tập Bảo Vệ: Giải Thích Code OOP + DSA & 10 Câu Hỏi Vấn Đáp

Tài liệu này khớp **100% với bản code tối ưu theo hướng OOP + DSA** trong `C:\esp32_gpio_comm\main`, giúp cả nhóm nắm chắc từng dòng code và điểm nhấn giải thuật khi bảo vệ trực tiếp.

---

## Phần 1: Tổng Quan 4 Đối Tượng OOP & 3 Giải Thuật DSA Trong Code

### A. 4 Đối Tượng Đóng Gói (`struct` + con trỏ `->`, không có biến toàn cục rời rạc)
1. **`phy_port_t`** (`s_tx_port` và `s_rx_port` trong `gpio_phy.c`): Đóng gói cặp chân `clk_pin`, `data_pin`, `clk_mask`, `data_mask` và spinlock `mux` riêng của từng phía.
2. **`tx_node_t`** (`s_tx` trong `gpio_link.c` — chạy trên **Core 1**): Đóng gói hàng đợi gửi `queue`, thống kê `stats`, số thứ tự `data_seq / ctrl_seq`, và thanh ghi cửa sổ trượt `err_window`.
3. **`rx_node_t`** (`s_rx` trong `gpio_link.c` — chạy trên **Core 0**): Đóng gói hàng đợi nhận `queue`, cấu hình `profile`, lọc trùng `last_seq` và trạng thái ghép mảnh `reasm_total`.
4. **`app_ctrl_t`** (`s_app` trong `main.c`): Đóng gói trạng thái giao diện Demo và bộ đệm kiểm chứng dữ liệu.

---

### B. Giải Phẫu 4 Đoạn Code Đắt Giá Nhất Khi Giảng Viên Hỏi Vào Code

#### 1. Thao tác thanh ghi trực tiếp & Lọc đa số 3 mẫu trên đối tượng `phy_port_t` (`gpio_phy.c`)
```c
static inline int  pin_read(uint32_t mask)           { return (GPIO.in & mask) ? 1 : 0; }
static inline void pin_write(uint32_t mask, int val) { if (val) GPIO.out_w1ts = mask; else GPIO.out_w1tc = mask; }
static inline void data_dir_out(const phy_port_t *p) { GPIO.enable_w1ts = p->data_mask; }
static inline void data_dir_in(const phy_port_t *p)  { GPIO.out_w1ts = p->data_mask; delay_cycles(6); GPIO.enable_w1tc = p->data_mask; }

static inline int pin_read_majority3(uint32_t mask) {
    int sum = pin_read(mask); delay_cycles(20);
    sum    += pin_read(mask); delay_cycles(20);
    sum    += pin_read(mask);
    return (sum >= 2) ? 1 : 0;
}
```
- **Giải thích**: Ghi thẳng thanh ghi `GPIO.out_w1ts` / `GPIO.out_w1tc` chỉ mất ~2 chu kỳ CPU (nhanh gấp ~8–10 lần `gpio_set_level()`). Khi `filter_noise = true` trên dây dài (`P0..P2`), cả dây `CLK`, dây `DATA` và byte phản hồi `ACK` đều lấy 3 mẫu cách nhau `20 chu kỳ (~83 ns)` lấy đa số `>= 2/3` để triệt tiêu gai dội sóng (ringing).

#### 2. Truyền DDR 2 bit trên mỗi chu kỳ xung nhịp (`port_send_ddr` trong `gpio_phy.c`)
```c
for (int bit = 0; bit < 8; bit += 2) {
    pin_write(p->data_mask, (b >> bit) & 1);       delay_cycles(sc);
    pin_write(p->clk_mask, 1);                     delay_cycles(hc); // Sườn lên: chốt bit chẵn
    pin_write(p->data_mask, (b >> (bit + 1)) & 1); delay_cycles(sc);
    pin_write(p->clk_mask, 0);                     delay_cycles(hc); // Sườn xuống: chốt bit lẻ
}
```
- **Giải thích**: Chuẩn **DDR (Double Data Rate)** gửi bit chẵn ở sườn lên và bit lẻ ở sườn xuống của `CLK` $\rightarrow$ 1 byte (8 bit) chỉ tốn đúng 4 chu kỳ xung `CLK`, giúp nhân đôi tốc độ truyền trên cùng băng thông dây dẫn (~3.2 Mbps ở `P4`).

#### 3. Giải thuật DSA #1: Tìm kiếm nhị phân `Binary Search O(log N)` khi dò dây (`tx_train_channel` trong `gpio_link.c`)
```c
int low = 1, high = (int)NUM_PROFILES - 1;
while (low <= high) {
    uint8_t mid = (uint8_t)((low + high) / 2);
    if (tx_probe_profile(tx, mid, test_buf, &kbps[mid])) {
        res[mid] = PROBE_PASS; best = mid; low = (int)mid + 1; // Đạt -> tìm nửa nhanh hơn
    } else {
        res[mid] = PROBE_FAIL; high = (int)mid - 1;            // Lỗi -> lùi về nửa chậm hơn
    }
}
```
- **Giải thích**: Vì 5 mức `P0..P4` xếp tăng dần theo tốc độ, khả năng truyền của sợi dây có tính chất **đơn điệu** (`PASS, PASS, FAIL, FAIL...`). Khi cắm dây lại, dùng **Binary Search** giúp cắt bỏ ngay nửa cấu hình quá cao bị lỗi mà không phải chờ timeout tuần tự từng mức, rút ngắn ~50% thời gian tự khôi phục!

#### 4. Giải thuật DSA #2: Cửa sổ trượt nhị phân `O(1)` (`tx_adapt_online` trong `gpio_link.c`)
```c
tx->err_window = (uint16_t)((tx->err_window << 1) | (frame_ok ? 0U : 1U));
bool two_in_row  = ((tx->err_window & 0x03U) == 0x03U);
bool high_win_er = (__builtin_popcount(tx->err_window) >= 3);
```
- **Giải thích**: Dùng đúng 1 biến 16-bit làm hàng đợi trượt lưu kết quả 16 khung gần nhất (`1 = lỗi, 0 = sạch`). Không tốn vòng lặp `for`: phép `& 0x03` bắt ngay **2 lỗi liên tiếp**, còn `__builtin_popcount` đếm tổng bit `1` trong **1 chu kỳ lệnh CPU (`O(1)`)** để bắt cả trường hợp **nhiễu chập chờn xen kẽ** (`>= 3` lỗi trong 16 khung) và tự động hạ tốc độ ngay lập tức!

---

## Phần 2: 10 Câu Hỏi Vấn Đáp Trọng Tâm Khi Bảo Vệ

1. **Làm sao chứng minh dữ liệu đi qua 2 dây GPIO thật chứ không đi qua RAM chung giữa 2 Task?**
   - Rút 1 trong 2 dây khi đang chạy Live Demo $\rightarrow$ hệ thống báo `MAT_DAY!` và dừng nhận ngay; cắm lại $\rightarrow$ tự đo dây bằng Binary Search và chạy tiếp. Trong code, `s_tx` (`s_tx_port`: chân 18, 21) và `s_rx` (`s_rx_port`: chân 19, 22) là hai đối tượng tách biệt truyền qua 2 Queue độc lập.
2. **Tại sao không bị ngắt hệ điều hành FreeRTOS làm lỡ cạnh xung nhịp ở tốc độ > 3 Mbps?**
   - Nhờ bắt tay `RTS (CLK=1) -> CTS (DATA=0)` trước mỗi khung. Ngay sau bắt tay, mỗi nhân gọi `portENTER_CRITICAL(&p->mux)` khóa ngắt cục bộ trong vài trăm µs để truyền khung từ `IRAM_ATTR`, xong mở ngắt ngay và nhường CPU `vTaskDelay(1)` mỗi 40 khung để nuôi Task Watchdog.
3. **Nếu rút dây đúng lúc đang truyền giữa khung thì vòng lặp chờ xung có bị treo chết không?**
   - Không! Mọi vòng chờ trong `gpio_phy.c` đều có bộ đếm giới hạn (`lim = 25000` hoặc `esp_cpu_get_cycle_count()`). Quá ~100–140 µs không có xung là tự thoát, mở ngắt và chuyển sang dò dây cắm lại.
4. **Nếu 8 byte Header bị nhiễu sai CRC-8 thì bên `Rx` xử lý thế nào để không xung đột điện với `Tx` đang phát Payload?**
   - `Rx` gọi `port_wait_bus_idle(p)`: giữ chân `DATA` ở chế độ **Input** và đợi tới khi dây `CLK` nằm yên ở mức `0` đủ `180 µs` (hoặc sang xung `RTS` mới giữ mức `1` trên `40 µs`), đảm bảo 100% `Tx` đã phát xong phần Payload còn lại rồi mới quay lại chờ khung mới.
5. **Truyền dữ liệu nhị phân có byte trùng với `FRAME_MAGIC_BYTE (0xA5)` hoặc `0x00`, `0xFF` có bị nhầm không?**
   - Không! Ranh giới khung được xác định bằng trường độ dài `payload_len` trong Header (được bảo vệ riêng bằng `CRC-8`), hoàn toàn trong suốt với mọi giá trị byte `0x00..0xFF`.
6. **Tại sao dây dài lại gây lỗi ở tốc độ cao và hệ thống thích nghi bằng những tham số nào?**
   - Dây dài có tụ ký sinh lớn (làm tù sườn xung RC) và phản xạ sóng ở đầu hở (gây rung cạnh xung ringing). Hệ thống thích nghi đồng bộ **4 chiều**: (1) Giãn `setup/hold` (và giãn luôn chu kỳ xung đọc `ACK`), (2) Bật lọc bầu chọn đa số 3 mẫu `pin_read_majority3` trên cả `CLK`, `DATA` và `ACK`, (3) Hạ dòng lái xuống `GPIO_DRIVE_CAP_1` (~70 Ω phối hợp trở kháng nguồn chống dội sóng), (4) Thu nhỏ `MTU` xuống `64–128 B`.
7. **Tại sao dùng `Binary Search` và `Bitwise Sliding Window` tốt hơn cách đếm tuần tự thông thường?**
   - `Binary Search O(log N)` giúp khi thay dây dài không phải thử tuần tự qua mọi mức tốc độ cao bị lỗi, giảm một nửa thời gian khôi phục. `Bitwise Sliding Window O(1)` bắt được cả lỗi rải rác xen kẽ (ví dụ cứ 1 khung được lại 1 khung lỗi) mà biến đếm lỗi liên tiếp đơn thuần không bắt được.
8. **Tại sao tách riêng `tx->data_seq` và `tx->ctrl_seq`?**
   - Để khi mạch rỗi gửi hàng trăm khung `PING` kiểm tra dây, số thứ tự `data_seq` không bị tăng và tràn vòng 256 trùng với `rx->last_seq`, tránh lỗi bỏ sót gói dữ liệu mới.
9. **Sự khác nhau giữa `Wall Goodput` và `PHY Goodput` trong bảng Benchmark phím `[3]` là gì?**
   - `PHY Goodput` đo tốc độ dữ liệu hữu ích chia cho tổng thời gian đường dây vật lý bận (gồm cả `RTS/CTS`, truyền khung, `ACK` và các lần `Retry`). `Wall Goodput` đo tổng thời gian thực toàn hệ thống từ lúc ứng dụng gửi qua `FreeRTOS Queue` đến khi `memcmp()` xong ở đầu thu.
10. **Làm sao kiểm chứng không vi phạm quy định cấm UART, SPI, I2C, I2S?**
    - Trong `main/CMakeLists.txt`, dự án chỉ liên kết `esp_driver_gpio`, `esp_timer`, `esp_hw_support`, `soc`, `hal`, `esp_rom` — hoàn toàn không liên kết bất kỳ thư viện ngoại vi truyền thông chuyên dụng nào.
