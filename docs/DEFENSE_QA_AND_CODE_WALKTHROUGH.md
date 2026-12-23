# Cẩm Nang Ôn Tập Bảo Vệ: Giải Thích Chi Tiết 4 File Code & Câu Hỏi Vấn Đáp

Tài liệu này khớp **100% với bản code rút gọn 4 file** trong `C:\esp32_gpio_comm\main`, giúp nhóm nắm chắc từng dòng code khi bảo vệ trực tiếp.

---

## Phần 1: Giải Thích Nhanh 4 File Code Cốt Lõi

Toàn bộ dự án chỉ có **4 file**, phân vai cực kỳ rõ ràng:

1. **`main/gpio_comm.h`**: Khai báo 4 chân GPIO (`18->19` cho `CLK`, `21<->22` cho `DATA`), bảng 5 mức tốc độ `P0..P4`, và khuôn mẫu khung Header 8 byte (`frame_header_t`).
2. **`main/gpio_phy.c`**: Tầng Vật lý — đọc/ghi trực tiếp thanh ghi `GPIO.out_w1ts`, `GPIO.out_w1tc`, `GPIO.in`, gửi/nhận từng byte theo chuẩn **DDR** (2 bit / 1 chu kỳ xung nhịp), bắt tay `RTS/CTS` và gửi/đọc `1-Byte ACK`.
3. **`main/gpio_link.c`**: Tầng Liên kết & Thích nghi — tạo `rx_task` (Core 0) và `tx_task` (Core 1) truyền dữ liệu qua `FreeRTOS Queue`, hàm `tx_run_link_training()` tự đo dây chọn tốc độ `P0..P4`, tự gửi lại khi lỗi (**Stop-and-Wait ARQ**) và tự khôi phục khi rút/cắm dây.
4. **`main/main.c`**: Giao diện Menu 4 phím bấm để Demo trực tiếp và xuất bảng đo **Goodput** làm báo cáo.

---

### Giải Phẫu 4 Đoạn Code Quan Trọng Nhất Khi Giảng Viên Hỏi Vào Code

#### 1. Thao tác thanh ghi trực tiếp siêu gọn (`gpio_phy.c`)
```c
static inline void tx_set_clk(int level)  { if (level) GPIO.out_w1ts = TX_CLK_MASK;  else GPIO.out_w1tc = TX_CLK_MASK; }
static inline void tx_set_data(int level) { if (level) GPIO.out_w1ts = TX_DATA_MASK; else GPIO.out_w1tc = TX_DATA_MASK; }
static inline int  rx_get_clk(void)       { return (GPIO.in & RX_CLK_MASK) ? 1 : 0; }
static inline int  rx_get_data(void)      { return (GPIO.in & RX_DATA_MASK) ? 1 : 0; }
```
- **Giải thích**: Ghi bit `1` vào `GPIO.out_w1ts` (*Write 1 To Set*) bật chân lên `3.3V` ngay trong ~2 chu kỳ CPU; ghi vào `GPIO.out_w1tc` (*Write 1 To Clear*) hạ chân xuống `0V`. Nhanh gấp ~8–10 lần gọi hàm `gpio_set_level()`.
- Đổi chiều dây `DATA` giữa Phát và Thu chỉ tốn 1 lệnh: `GPIO.enable_w1ts = MASK` (bật Output) và `GPIO.enable_w1tc = MASK` (tắt Output về Input `Hi-Z` an toàn điện).

#### 2. Vòng lặp truyền 1 Byte bằng DDR (`send_bytes_ddr` trong `gpio_phy.c`)
```c
for (int bit = 0; bit < 8; bit += 2) {
    /* Gửi bit chẵn (0, 2, 4, 6) ở sườn lên CLK = 1 */
    tx_set_data((b >> bit) & 1);
    delay_cycles(setup_cyc);
    tx_set_clk(1);
    delay_cycles(hold_cyc);

    /* Gửi bit lẻ (1, 3, 5, 7) ở sườn xuống CLK = 0 */
    tx_set_data((b >> (bit + 1)) & 1);
    delay_cycles(setup_cyc);
    tx_set_clk(0);
    delay_cycles(hold_cyc);
}
```
- **Giải thích**: Mỗi vòng lặp đi bước nhảy `bit += 2`, truyền được **2 bit chỉ với 1 lần lên và 1 lần xuống của dây `CLK`** (**Double Data Rate - DDR**). Nhờ đó 1 byte (8 bit) chỉ tốn đúng **4 xung `CLK`**, tăng gấp đôi tốc độ truyền trên cùng một sợi dây.

#### 3. Lọc nhiễu đa số 3 mẫu trên cả `CLK` và `DATA` cho dây dài (`gpio_phy.c`)
```c
/* Lọc DATA: Lấy 3 mẫu cách nhau 20 chu kỳ (~83 ns) bầu chọn đa số >= 2/3 */
int d0 = rx_get_data(); delay_cycles(20);
int d1 = rx_get_data(); delay_cycles(20);
int d2 = rx_get_data();
return (d0 + d1 + d2 >= 2) ? 1 : 0;

/* Lọc sườn CLK trong rx_wait_clk(): Chờ 16 chu kỳ qua vùng dội sóng (ringing) rồi lấy 3 mẫu đa số */
delay_cycles(16);
int c0 = (rx_get_clk() == target_level); delay_cycles(12);
int c1 = (rx_get_clk() == target_level); delay_cycles(12);
int c2 = (rx_get_clk() == target_level);
if (c0 + c1 + c2 >= 2) return true;
```
- **Giải thích**: Ở các mức cấu hình dây dài (`P0, P1, P2`), `filter_noise = true` được áp dụng đồng bộ cho **cả khung dữ liệu lẫn byte phản hồi `ACK`** (và tốc độ xung `ACK` cũng tự giãn chậm theo `setup + hold` của Profile). Nếu có gai nhiễu dội sóng ngắn trên dây dài, bộ biểu quyết đa số 3 mẫu lọc sạch hoàn toàn. Ở dây ngắn (`P3, P4`), `filter_noise = false` nên chỉ đọc 1 lần để đạt tốc độ cao **~2.5 – 3.3 Mbps**.

#### 4. Tự động đo dây & thích nghi (`tx_run_link_training` & `tx_task` trong `gpio_link.c`)
- **Khi mới bật nguồn hoặc vừa cắm dây lại**: `tx_run_link_training()` thử lần lượt từ `P0` (chậm nhất ~200 kbps) lên `P4` (nhanh nhất ~3.3 Mbps), mỗi mức bắn thử 4 khung mẫu `0xAA, 0x55, 0x01, 0xFE`. Mức cao nhất đạt **4/4 khung đúng CRC-32** sẽ được chọn làm tốc độ chạy chính thức.
- **Khi đang truyền dữ liệu**:
  - Nếu bị nhiễu gây **2 lỗi liên tiếp** (`consecutive_errors >= 2`): Tự động **lùi 1 bậc tốc độ** (`current_profile - 1`).
  - Nếu đường dây tốt **120 khung liên tiếp không lỗi** (`consecutive_ok >= 120`): Tự động **tăng lại 1 bậc tốc độ**.

---

## Phần 2: 10 Câu Hỏi Phản Biện Trọng Tâm Khi Bảo Vệ

1. **Làm sao chứng minh dữ liệu đi qua 2 dây GPIO thật chứ không đi qua RAM chung giữa 2 Task?**
   - Rút 1 trong 2 dây khi đang chạy Live Demo $\rightarrow$ hệ thống báo `MAT_DAY!` và dừng truyền ngay; cắm lại $\rightarrow$ tự đo dây và truyền tiếp. Trong code, `s_tx_queue` chỉ nối `App -> Tx Task (Core 1)` và `s_rx_queue` chỉ nối `Rx Task (Core 0) -> App`, hai Task hoàn toàn không đọc chung biến dữ liệu nào.
2. **Tại sao không bị ngắt hệ điều hành FreeRTOS làm trễ nhịp xung khi chạy ở tốc độ vài Mbps?**
   - Trước mỗi khung tin có bước bắt tay `RTS (CLK=1) -> CTS (DATA=0)`. Ngay khi bắt tay xong, cả 2 nhân gọi `portENTER_CRITICAL` che ngắt cục bộ trong vài trăm micro-giây để bắn trọn khung tin trong `IRAM_ATTR` với độ trễ bằng 0, gửi xong mở ngắt ngay và nhường CPU (`vTaskDelay(1)`) mỗi 40 khung để không bao giờ bị lỗi Watchdog.
3. **Nếu rút dây đúng lúc đang truyền dở khung tin thì vòng lặp `while` chờ xung có bị treo chết không?**
   - Không! Mọi vòng lặp chờ trong `gpio_phy.c` đều có biến đếm giới hạn (`if (--limit == 0) return false;` hoặc kiểm tra `esp_cpu_get_cycle_count()`). Mất xung quá ~100 µs là tự thoát an toàn, mở ngắt và chuyển sang chế độ dò dây cắm lại.
4. **Dây `DATA` truyền 2 chiều không có điện trở bảo vệ ngoài, làm sao tránh chập mạch khi 2 đầu cùng phát?**
   - Trạng thái mặc định của cả `GPIO 21` và `GPIO 22` đều là **Input (`enable_w1tc`)** có `Pull-up` nội. Chỉ đúng 1 bên được bật Output tại một thời điểm theo trình tự bắt tay chặt chẽ và có khoảng nghỉ bảo vệ `2 µs` trước khi đổi chiều.
5. **Truyền dữ liệu nhị phân có byte trùng với `FRAME_MAGIC_BYTE (0xA5)` hoặc `0x00`, `0xFF` có bị nhầm không?**
   - Không! Vì giao thức đóng khung theo **số lượng byte chính xác (`payload_len`)** nằm trong Header (được bảo vệ riêng bằng `CRC-8`), không dùng ký tự kết thúc chuỗi, nên truyền được mọi dữ liệu nhị phân bất kỳ.
6. **Tại sao dây dài lại gây lỗi ở tốc độ cao và hệ thống thích nghi bằng những tham số nào?**
   - Dây dài có tụ ký sinh lớn (làm tù sườn xung RC) và phản xạ sóng ở đầu dây hở (gây rung cạnh xung `CLK`). Hệ thống thích nghi đồng thời **4 tham số**: (1) Tăng chu kỳ `setup/hold`, (2) Bật lọc nhiễu 3 mẫu `filter_noise`, (3) Giảm dòng lái xuống `GPIO_DRIVE_CAP_1` (~70 Ω đóng vai trò điện trở phối hợp nguồn chống dội sóng), và (4) Giảm kích thước khung `mtu_bytes` từ `512 B` xuống `64–128 B`.
7. **Tại sao mã phản hồi ACK lại chọn giá trị `0x5A` và `0xA5` thay vì `0x00` hay `0xFF`?**
   - Khi dây `DATA` bị đứt, điện trở `Pull-up` kéo dây lên toàn bit 1 (`0xFF`); khi dây chạm đất sẽ đọc ra toàn bit 0 (`0x00`). Chọn `ACK_CODE_OK = 0x5A` (`01011010`) có các bit `0` và `1` xen kẽ giúp không bao giờ nhận nhầm dây đứt thành báo nhận thành công!
8. **Nếu gói ACK bị nhiễu làm `Tx` tưởng lỗi nên gửi lại khung cũ, bên `Rx` có bị nhận trùng 2 lần không?**
   - Không! Mỗi khung có số thứ tự `seq_num`. Bên `Rx` lưu `s_rx_last_seq`; nếu thấy `hdr.seq_num == s_rx_last_seq` thì vẫn gửi trả `ACK_OK` cho `Tx` yên tâm nhưng tự bỏ qua không đẩy trùng vào hàng đợi ứng dụng.
9. **Goodput được tính trong code như thế nào?**
   - Chỉ tính trên **số bit dữ liệu hữu ích thực chất của người dùng đã truyền thành công** (không tính 8 byte Header, 4 byte CRC-32, byte ACK hay các khung gửi lại) chia cho thời gian truyền thực tế.
10. **Làm sao kiểm chứng không vi phạm quy định cấm UART, SPI, I2C, I2S?**
    - Kiểm tra `main/CMakeLists.txt`: dự án chỉ liên kết `esp_driver_gpio`, `esp_timer`, `esp_hw_support`, `soc`, `hal`, `esp_rom` — hoàn toàn không có bất kỳ thư viện ngoại vi truyền thông nào.
