#include "gpio_comm.h"
#include "freertos/FreeRTOS.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_rom_crc.h"
#include "soc/gpio_struct.h"

/* Bảng 5 mức tốc độ từ Chậm-An Toàn (dây rất dài) đến Nhanh (dây ngắn) */
const DRAM_ATTR speed_profile_t g_profiles[NUM_PROFILES] = {
    /* ID, Tên,          Setup, Hold, LọcNhiễu, DòngLái,          MTU  */
    { 0, "P0_SAFE_200K",  450,   500, true,     GPIO_DRIVE_CAP_1,  64 },
    { 1, "P1_LONG_550K",  180,   220, true,     GPIO_DRIVE_CAP_1, 128 },
    { 2, "P2_MED_1.1M",    80,   110, true,     GPIO_DRIVE_CAP_1, 256 },
    { 3, "P3_FAST_2.1M",   35,    65, false,    GPIO_DRIVE_CAP_2, 512 },
    { 4, "P4_TURBO_3.3M",  15,    45, false,    GPIO_DRIVE_CAP_2, 512 }
};

static portMUX_TYPE s_tx_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_rx_mux = portMUX_INITIALIZER_UNLOCKED;

/* ============================================================================
 * 1. CÁC HÀM ĐỌC / GHI THANH GHI GPIO NGẮN GỌN, DỄ HIỂU
 * ============================================================================ */
static inline void delay_cycles(uint32_t cycles)
{
    uint32_t start = esp_cpu_get_cycle_count();
    while ((uint32_t)(esp_cpu_get_cycle_count() - start) < cycles) { }
}

/* Thao tác chân bên Phát (Tx: GPIO 18 & 21) */
static inline void tx_set_clk(int level)      { if (level) GPIO.out_w1ts = TX_CLK_MASK;  else GPIO.out_w1tc = TX_CLK_MASK; }
static inline void tx_set_data(int level)     { if (level) GPIO.out_w1ts = TX_DATA_MASK; else GPIO.out_w1tc = TX_DATA_MASK; }
static inline int  tx_get_data(void)          { return (GPIO.in & TX_DATA_MASK) ? 1 : 0; }
static inline void tx_data_mode_output(void)  { GPIO.enable_w1ts = TX_DATA_MASK; }
static inline void tx_data_mode_input(void)   { GPIO.out_w1ts = TX_DATA_MASK; delay_cycles(6); GPIO.enable_w1tc = TX_DATA_MASK; }

/* Thao tác chân bên Thu (Rx: GPIO 19 & 22) */
static inline int  rx_get_clk(void)           { return (GPIO.in & RX_CLK_MASK) ? 1 : 0; }
static inline int  rx_get_data(void)          { return (GPIO.in & RX_DATA_MASK) ? 1 : 0; }
static inline void rx_set_data(int level)     { if (level) GPIO.out_w1ts = RX_DATA_MASK; else GPIO.out_w1tc = RX_DATA_MASK; }
static inline void rx_data_mode_output(void)  { GPIO.enable_w1ts = RX_DATA_MASK; }
static inline void rx_data_mode_input(void)   { GPIO.out_w1ts = RX_DATA_MASK; delay_cycles(6); GPIO.enable_w1tc = RX_DATA_MASK; }

/* Đọc dây DATA 3 lần lấy đa số (2/3) để lọc nhiễu cho dây dài */
static inline int rx_get_data_filtered(void)
{
    int d0 = rx_get_data();
    delay_cycles(10);
    int d1 = rx_get_data();
    delay_cycles(10);
    int d2 = rx_get_data();
    return (d0 + d1 + d2 >= 2) ? 1 : 0;
}

/* Chờ dây CLK đạt mức 0 hoặc 1 (có đếm giới hạn chống treo khi tuột dây) */
static inline bool rx_wait_clk(int target_level, bool filter_noise)
{
    uint32_t limit = 15000U;
    while (rx_get_clk() != target_level) {
        if (--limit == 0) return false;
    }
    if (filter_noise) {
        while (rx_get_clk() != target_level) {
            if (--limit == 0) return false;
        }
    }
    return true;
}

/* ============================================================================
 * 2. KHỞI TẠO CHÂN GPIO CHO TX VÀ RX
 * ============================================================================ */
void phy_tx_init(void)
{
    gpio_config_t clk_cfg = {
        .pin_bit_mask = (1ULL << TX_CLK_PIN),
        .mode = GPIO_MODE_OUTPUT
    };
    gpio_config(&clk_cfg);
    tx_set_clk(0);

    gpio_config_t data_cfg = {
        .pin_bit_mask = (1ULL << TX_DATA_PIN),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE
    };
    gpio_config(&data_cfg);
    tx_data_mode_input();
    phy_tx_set_drive(PROFILE_SAFE);
}

void phy_rx_init(void)
{
    gpio_config_t clk_cfg = {
        .pin_bit_mask = (1ULL << RX_CLK_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE
    };
    gpio_config(&clk_cfg);

    gpio_config_t data_cfg = {
        .pin_bit_mask = (1ULL << RX_DATA_PIN),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE
    };
    gpio_config(&data_cfg);
    rx_data_mode_input();
    gpio_set_drive_capability((gpio_num_t)RX_DATA_PIN, GPIO_DRIVE_CAP_1);
}

void phy_tx_set_drive(uint8_t profile_id)
{
    gpio_drive_cap_t cap = g_profiles[profile_id].drive_cap;
    gpio_set_drive_capability((gpio_num_t)TX_CLK_PIN, cap);
    gpio_set_drive_capability((gpio_num_t)TX_DATA_PIN, cap);
}

/* Giữ CLK = 1 trong 350 us để báo hiệu Rx reset đồng bộ sau khi đứt/cắm lại dây */
void phy_tx_send_sync_break(void)
{
    tx_data_mode_input();
    tx_set_clk(1);
    delay_cycles(US_TO_CYCLES(350));
    tx_set_clk(0);
    delay_cycles(US_TO_CYCLES(100));
}

/* ============================================================================
 * 3. TRUYỀN / NHẬN MẢNG BYTE BẰNG DDR (2 BIT TRÊN MỖI CHU KỲ XUNG CLK)
 * ============================================================================ */
static void IRAM_ATTR send_bytes_ddr(const uint8_t *buf, size_t len, uint32_t setup_cyc, uint32_t hold_cyc)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t b = buf[i];
        for (int bit = 0; bit < 8; bit += 2) {
            /* Gửi bit chẵn ở sườn lên CLK = 1 */
            tx_set_data((b >> bit) & 1);
            delay_cycles(setup_cyc);
            tx_set_clk(1);
            delay_cycles(hold_cyc);

            /* Gửi bit lẻ ở sườn xuống CLK = 0 */
            tx_set_data((b >> (bit + 1)) & 1);
            delay_cycles(setup_cyc);
            tx_set_clk(0);
            delay_cycles(hold_cyc);
        }
    }
}

static bool IRAM_ATTR recv_bytes_ddr(uint8_t *buf, size_t len, bool filter_noise)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t b = 0;
        for (int bit = 0; bit < 8; bit += 2) {
            if (!rx_wait_clk(1, filter_noise)) return false;
            int bit_even = filter_noise ? rx_get_data_filtered() : rx_get_data();
            b |= (uint8_t)(bit_even << bit);

            if (!rx_wait_clk(0, filter_noise)) return false;
            int bit_odd = filter_noise ? rx_get_data_filtered() : rx_get_data();
            b |= (uint8_t)(bit_odd << (bit + 1));
        }
        buf[i] = b;
    }
    return true;
}

/* ============================================================================
 * 4. GỬI 1 KHUNG TIN HOÀN CHỈNH TỪ TX (BẮT TAY -> GỬI KHUNG -> ĐỌC 1-BYTE ACK)
 * ============================================================================ */
phy_status_t IRAM_ATTR phy_tx_send_frame(uint8_t profile_id,
                                         const frame_header_t *header,
                                         const uint8_t *payload,
                                         uint8_t *out_ack_code,
                                         uint32_t *out_duration_us)
{
    const speed_profile_t *prof = &g_profiles[profile_id];
    uint32_t crc32 = (header->payload_len > 0) ? esp_rom_crc32_le(0, payload, header->payload_len) : 0;

    /* Bước 1: Bắt tay RTS/CTS (Tx kéo CLK=1 hỏi, đợi Rx kéo DATA=0 trả lời) */
    tx_data_mode_input();
    tx_set_clk(1);
    uint32_t t_wait = esp_cpu_get_cycle_count();
    while (tx_get_data() != 0) {
        if ((uint32_t)(esp_cpu_get_cycle_count() - t_wait) > US_TO_CYCLES(3000)) {
            tx_set_clk(0);
            delay_cycles(US_TO_CYCLES(20));
            return PHY_TIMEOUT;
        }
    }

    /* Bước 2: Rx đã sẵn sàng -> Khóa ngắt ngắn hạn và phát dữ liệu DDR */
    portENTER_CRITICAL(&s_tx_mux);
    uint32_t t_start = esp_cpu_get_cycle_count();

    tx_set_clk(0);
    delay_cycles(US_TO_CYCLES(2)); /* Đợi Rx nhả dây DATA về Input */
    tx_set_data(1);
    tx_data_mode_output();

    send_bytes_ddr((const uint8_t *)header, sizeof(frame_header_t), prof->setup_cycles, prof->hold_cycles);
    if (header->payload_len > 0) {
        delay_cycles(US_TO_CYCLES(2)); /* Chừa 2 us để Rx kiểm tra CRC-8 của Header */
        send_bytes_ddr(payload, header->payload_len, prof->setup_cycles, prof->hold_cycles);
        send_bytes_ddr((const uint8_t *)&crc32, sizeof(crc32), prof->setup_cycles, prof->hold_cycles);
    }

    /* Bước 3: Nhả dây DATA sang Input để đọc 1 byte ACK từ Rx */
    tx_data_mode_input();
    uint32_t t_ack = esp_cpu_get_cycle_count();
    while (tx_get_data() != 0) {
        if ((uint32_t)(esp_cpu_get_cycle_count() - t_ack) > US_TO_CYCLES(80)) {
            portEXIT_CRITICAL(&s_tx_mux);
            return PHY_TIMEOUT;
        }
    }

    uint8_t ack = 0;
    delay_cycles(120);
    for (int bit = 0; bit < 8; bit += 2) {
        tx_set_clk(1); delay_cycles(120); ack |= (uint8_t)(tx_get_data() << bit);
        tx_set_clk(0); delay_cycles(120); ack |= (uint8_t)(tx_get_data() << (bit + 1));
    }
    tx_set_clk(1); delay_cycles(120); tx_set_clk(0);

    *out_duration_us = (uint32_t)(esp_cpu_get_cycle_count() - t_start) / CPU_CYCLES_PER_US;
    portEXIT_CRITICAL(&s_tx_mux);

    *out_ack_code = ack;
    return PHY_OK;
}

/* ============================================================================
 * 5. NHẬN 1 KHUNG TIN HOÀN CHỈNH TẠI RX (CHỜ RTS -> THU KHUNG -> GỬI 1-BYTE ACK)
 * ============================================================================ */
phy_status_t IRAM_ATTR phy_rx_recv_frame(uint8_t rx_profile_id,
                                         uint32_t wait_rts_us,
                                         bool rx_queue_has_space,
                                         frame_header_t *out_header,
                                         uint8_t *out_payload)
{
    bool filter = g_profiles[rx_profile_id].filter_noise;
    rx_data_mode_input();

    /* Bước 1: Chờ Tx kéo CLK=1 (RTS) */
    uint32_t t0 = esp_cpu_get_cycle_count();
    while (rx_get_clk() == 0) {
        if ((uint32_t)(esp_cpu_get_cycle_count() - t0) > US_TO_CYCLES(wait_rts_us)) {
            return PHY_TIMEOUT;
        }
    }

    /* Bước 2: Trả lời CTS (kéo DATA=0) và chờ Tx hạ CLK=0 */
    portENTER_CRITICAL(&s_rx_mux);
    rx_set_data(0);
    rx_data_mode_output();

    uint32_t t_cts = esp_cpu_get_cycle_count();
    while (rx_get_clk() == 1) {
        /* Nếu CLK giữ mức 1 quá 150 us -> Đó là xung SYNC_BREAK (350 us) */
        if ((uint32_t)(esp_cpu_get_cycle_count() - t_cts) > US_TO_CYCLES(150)) {
            rx_data_mode_input();
            portEXIT_CRITICAL(&s_rx_mux);
            while (rx_get_clk() == 1 &&
                   (uint32_t)(esp_cpu_get_cycle_count() - t_cts) < US_TO_CYCLES(2000)) { }
            return PHY_SYNC_BREAK;
        }
    }
    rx_data_mode_input();

    /* Bước 3: Thu 8 byte Header và kiểm tra Magic + CRC-8 */
    if (!recv_bytes_ddr((uint8_t *)out_header, sizeof(frame_header_t), filter)) {
        portEXIT_CRITICAL(&s_rx_mux);
        return PHY_TIMEOUT;
    }

    uint8_t calc_crc8 = esp_rom_crc8_le(0, (const uint8_t *)out_header, 7);
    if (out_header->magic != FRAME_MAGIC_BYTE ||
        out_header->payload_len > MAX_PAYLOAD_BYTES ||
        calc_crc8 != out_header->header_crc8) {
        portEXIT_CRITICAL(&s_rx_mux);
        delay_cycles(US_TO_CYCLES(50));
        return PHY_CRC_ERROR;
    }

    /* Bước 4: Thu Payload và 4 byte CRC-32 (nếu có dữ liệu) */
    uint8_t ack_to_send = ACK_CODE_OK;
    if (out_header->payload_len > 0) {
        uint32_t rx_crc32 = 0;
        if (!recv_bytes_ddr(out_payload, out_header->payload_len, filter) ||
            !recv_bytes_ddr((uint8_t *)&rx_crc32, sizeof(rx_crc32), filter)) {
            portEXIT_CRITICAL(&s_rx_mux);
            return PHY_TIMEOUT;
        }
        uint32_t calc_crc32 = esp_rom_crc32_le(0, out_payload, out_header->payload_len);
        if (calc_crc32 != rx_crc32) {
            ack_to_send = ACK_CODE_CRC_ERROR;
        } else if (out_header->frame_type == FRAME_TYPE_DATA && !rx_queue_has_space) {
            ack_to_send = ACK_CODE_BUSY;
        }
    }

    /* Bước 5: Đảo chiều dây DATA gửi 1 byte ACK về cho Tx */
    delay_cycles(US_TO_CYCLES(2));
    rx_set_data(0);
    rx_data_mode_output();

    for (int bit = 0; bit < 8; bit += 2) {
        if (!rx_wait_clk(1, false)) break;
        rx_set_data((ack_to_send >> bit) & 1);
        if (!rx_wait_clk(0, false)) break;
        rx_set_data((ack_to_send >> (bit + 1)) & 1);
    }
    if (rx_wait_clk(1, false)) {
        rx_data_mode_input();
        rx_wait_clk(0, false);
    } else {
        rx_data_mode_input();
    }

    portEXIT_CRITICAL(&s_rx_mux);
    return (ack_to_send == ACK_CODE_CRC_ERROR) ? PHY_CRC_ERROR : PHY_OK;
}
