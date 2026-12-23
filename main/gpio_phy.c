#include "gpio_comm.h"
#include "freertos/FreeRTOS.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_rom_crc.h"
#include "soc/gpio_struct.h"

const DRAM_ATTR speed_profile_t g_profiles[NUM_PROFILES] = {
    /* ID, Tên cấu hình,   Setup, Hold, LọcNhiễu, DòngLái,          MTU  */
    { 0, "P0_SAFE_200K",    450,  500,  true,     GPIO_DRIVE_CAP_1,  64 },
    { 1, "P1_LONG_550K",    180,  220,  true,     GPIO_DRIVE_CAP_1, 128 },
    { 2, "P2_MED_1.1M",      90,  130,  true,     GPIO_DRIVE_CAP_1, 256 },
    { 3, "P3_FAST_2.1M",     35,   65,  false,    GPIO_DRIVE_CAP_2, 512 },
    { 4, "P4_TURBO_3.3M",    15,   45,  false,    GPIO_DRIVE_CAP_2, 512 }
};

/* ============================================================================
 * 1. OOP: ĐỐI TƯỢNG CỔNG VẬT LÝ (phy_port_t) ĐÓNG GÓI CHÂN CLK, DATA & SPINLOCK
 * ============================================================================ */
typedef struct {
    uint8_t      clk_pin;
    uint8_t      data_pin;
    uint32_t     clk_mask;
    uint32_t     data_mask;
    portMUX_TYPE mux;
} phy_port_t;

static phy_port_t s_tx_port = {
    .clk_pin   = TX_CLK_PIN,
    .data_pin  = TX_DATA_PIN,
    .clk_mask  = (1UL << TX_CLK_PIN),
    .data_mask = (1UL << TX_DATA_PIN),
    .mux       = portMUX_INITIALIZER_UNLOCKED
};

static phy_port_t s_rx_port = {
    .clk_pin   = RX_CLK_PIN,
    .data_pin  = RX_DATA_PIN,
    .clk_mask  = (1UL << RX_CLK_PIN),
    .data_mask = (1UL << RX_DATA_PIN),
    .mux       = portMUX_INITIALIZER_UNLOCKED
};

/* ============================================================================
 * 2. CÁC PHƯƠNG THỨC THAO TÁC THANH GHI TRỰC TIẾP & BỘ LỌC ĐA SỐ 3 MẪU
 * ============================================================================ */
static inline void delay_cycles(uint32_t cyc)
{
    uint32_t t0 = esp_cpu_get_cycle_count();
    while ((uint32_t)(esp_cpu_get_cycle_count() - t0) < cyc) {
        /* busy-wait chính xác theo chu kỳ CPU */
    }
}

static inline int pin_read(uint32_t mask)
{
    return (GPIO.in & mask) ? 1 : 0;
}

static inline void pin_write(uint32_t mask, int val)
{
    if (val) {
        GPIO.out_w1ts = mask;
    } else {
        GPIO.out_w1tc = mask;
    }
}

static inline void data_dir_out(const phy_port_t *p)
{
    GPIO.enable_w1ts = p->data_mask;
}

static inline void data_dir_in(const phy_port_t *p)
{
    GPIO.out_w1ts = p->data_mask;
    delay_cycles(6);
    GPIO.enable_w1tc = p->data_mask;
}

/* Đọc 3 mẫu cách nhau 20 chu kỳ (~83 ns) và biểu quyết đa số >= 2/3 */
static inline int pin_read_majority3(uint32_t mask)
{
    int sum = pin_read(mask);
    delay_cycles(20);
    sum += pin_read(mask);
    delay_cycles(20);
    sum += pin_read(mask);

    return (sum >= 2) ? 1 : 0;
}

static inline int port_sample_data(const phy_port_t *p, bool filter)
{
    return filter ? pin_read_majority3(p->data_mask) : pin_read(p->data_mask);
}

static inline bool port_wait_clk(const phy_port_t *p, int level, bool filter)
{
    for (uint32_t lim = 25000; lim > 0; lim--) {
        if (pin_read(p->clk_mask) != level) {
            continue;
        }
        if (!filter) {
            return true;
        }

        /* Bỏ qua vùng dội sóng đầu sườn (ringing) rồi bầu chọn đa số 3 mẫu */
        delay_cycles(16);
        if (pin_read_majority3(p->clk_mask) == level) {
            return true;
        }
    }
    return false;
}

/* Đợi Tx phát nốt phần còn lại của khung lỗi để tránh xung đột 2 đầu cùng xuất DATA */
static void port_wait_bus_idle(const phy_port_t *p)
{
    data_dir_in(p);

    uint32_t t0     = esp_cpu_get_cycle_count();
    uint32_t t_low  = t0;
    uint32_t t_high = t0;

    while ((uint32_t)(esp_cpu_get_cycle_count() - t0) < US_TO_CYCLES(25000)) {
        uint32_t now = esp_cpu_get_cycle_count();

        if (pin_read(p->clk_mask) == 0) {
            t_high = now;
            if ((uint32_t)(now - t_low) >= US_TO_CYCLES(180)) {
                break;
            }
        } else {
            t_low = now;
            if ((uint32_t)(now - t_high) >= US_TO_CYCLES(40)) {
                break;
            }
        }
    }
}

/* ============================================================================
 * 3. KHỞI TẠO PHẦN CỨNG CHO S_TX_PORT VÀ S_RX_PORT
 * ============================================================================ */
void phy_tx_init(void)
{
    gpio_config_t clk_cfg = {
        .pin_bit_mask = (1ULL << s_tx_port.clk_pin),
        .mode         = GPIO_MODE_OUTPUT
    };
    gpio_config(&clk_cfg);
    pin_write(s_tx_port.clk_mask, 0);

    gpio_config_t data_cfg = {
        .pin_bit_mask = (1ULL << s_tx_port.data_pin),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE
    };
    gpio_config(&data_cfg);

    data_dir_in(&s_tx_port);
    phy_tx_set_drive(PROFILE_SAFE);
}

void phy_rx_init(void)
{
    gpio_config_t clk_cfg = {
        .pin_bit_mask = (1ULL << s_rx_port.clk_pin),
        .mode         = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE
    };
    gpio_config(&clk_cfg);

    gpio_config_t data_cfg = {
        .pin_bit_mask = (1ULL << s_rx_port.data_pin),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE
    };
    gpio_config(&data_cfg);

    data_dir_in(&s_rx_port);
    gpio_set_drive_capability((gpio_num_t)s_rx_port.data_pin, GPIO_DRIVE_CAP_1);
}

void phy_tx_set_drive(uint8_t profile_id)
{
    gpio_drive_cap_t cap = g_profiles[profile_id].drive_cap;
    gpio_set_drive_capability((gpio_num_t)s_tx_port.clk_pin, cap);
    gpio_set_drive_capability((gpio_num_t)s_tx_port.data_pin, cap);
}

void phy_tx_send_sync_break(void)
{
    data_dir_in(&s_tx_port);
    pin_write(s_tx_port.clk_mask, 1);
    delay_cycles(US_TO_CYCLES(350));
    pin_write(s_tx_port.clk_mask, 0);
    delay_cycles(US_TO_CYCLES(100));
}

/* ============================================================================
 * 4. TRUYỀN / NHẬN MẢNG BYTE DDR & PHẢN HỒI 1-BYTE ACK
 * ============================================================================ */
static void IRAM_ATTR port_send_ddr(const phy_port_t *p,
                                    const uint8_t *buf,
                                    size_t len,
                                    uint32_t setup_cyc,
                                    uint32_t hold_cyc)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t b = buf[i];

        for (int bit = 0; bit < 8; bit += 2) {
            /* Sườn lên CLK = 1: gửi bit chẵn */
            pin_write(p->data_mask, (b >> bit) & 1);
            delay_cycles(setup_cyc);
            pin_write(p->clk_mask, 1);
            delay_cycles(hold_cyc);

            /* Sườn xuống CLK = 0: gửi bit lẻ */
            pin_write(p->data_mask, (b >> (bit + 1)) & 1);
            delay_cycles(setup_cyc);
            pin_write(p->clk_mask, 0);
            delay_cycles(hold_cyc);
        }
    }
}

static bool IRAM_ATTR port_recv_ddr(const phy_port_t *p, uint8_t *buf, size_t len, bool filter)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t b = 0;

        for (int bit = 0; bit < 8; bit += 2) {
            if (!port_wait_clk(p, 1, filter)) {
                return false;
            }
            b |= (uint8_t)(port_sample_data(p, filter) << bit);

            if (!port_wait_clk(p, 0, filter)) {
                return false;
            }
            b |= (uint8_t)(port_sample_data(p, filter) << (bit + 1));
        }

        buf[i] = b;
    }
    return true;
}

static uint8_t IRAM_ATTR port_tx_read_ack(const phy_port_t *p, const speed_profile_t *prof)
{
    uint32_t ack_cyc = prof->setup_cycles + prof->hold_cycles;
    uint32_t min_cyc = prof->filter_noise ? 260U : 150U;
    if (ack_cyc < min_cyc) {
        ack_cyc = min_cyc;
    }

    uint8_t ack = 0;
    delay_cycles(ack_cyc);

    for (int bit = 0; bit < 8; bit += 2) {
        pin_write(p->clk_mask, 1);
        delay_cycles(ack_cyc);
        ack |= (uint8_t)(port_sample_data(p, prof->filter_noise) << bit);

        pin_write(p->clk_mask, 0);
        delay_cycles(ack_cyc);
        ack |= (uint8_t)(port_sample_data(p, prof->filter_noise) << (bit + 1));
    }

    /* Xung giải phóng cuối cùng để Rx nhả dây DATA về Input */
    pin_write(p->clk_mask, 1);
    delay_cycles(ack_cyc);
    pin_write(p->clk_mask, 0);

    return ack;
}

static void IRAM_ATTR port_rx_write_ack(const phy_port_t *p, uint8_t ack, bool filter)
{
    delay_cycles(US_TO_CYCLES(filter ? 4 : 2));
    pin_write(p->data_mask, 0);
    data_dir_out(p);

    for (int bit = 0; bit < 8; bit += 2) {
        if (!port_wait_clk(p, 1, filter)) {
            break;
        }
        pin_write(p->data_mask, (ack >> bit) & 1);

        if (!port_wait_clk(p, 0, filter)) {
            break;
        }
        pin_write(p->data_mask, (ack >> (bit + 1)) & 1);
    }

    if (port_wait_clk(p, 1, filter)) {
        data_dir_in(p);
        port_wait_clk(p, 0, filter);
    } else {
        data_dir_in(p);
    }
}

/* ============================================================================
 * 5. PHÁT & THU 1 KHUNG TIN HOÀN CHỈNH
 * ============================================================================ */
phy_status_t IRAM_ATTR phy_tx_send_frame(uint8_t profile_id,
                                         const frame_header_t *hdr,
                                         const uint8_t *payload,
                                         uint8_t *out_ack,
                                         uint32_t *out_dur_us)
{
    phy_port_t *p = &s_tx_port;
    const speed_profile_t *prof = &g_profiles[profile_id];

    uint32_t t0  = esp_cpu_get_cycle_count();
    uint32_t crc = (hdr->payload_len > 0) ? esp_rom_crc32_le(0, payload, hdr->payload_len) : 0;

    /* Bước 1: Phát RTS (CLK = 1) và chờ CTS (DATA = 0) từ Rx */
    data_dir_in(p);
    pin_write(p->clk_mask, 1);

    uint32_t tw = esp_cpu_get_cycle_count();
    while (pin_read(p->data_mask) != 0) {
        if ((uint32_t)(esp_cpu_get_cycle_count() - tw) > US_TO_CYCLES(3000)) {
            pin_write(p->clk_mask, 0);
            delay_cycles(US_TO_CYCLES(20));
            *out_dur_us = (uint32_t)(esp_cpu_get_cycle_count() - t0) / CPU_CYCLES_PER_US;
            return PHY_TIMEOUT;
        }
    }

    /* Bước 2: Khóa ngắt cục bộ và truyền DDR */
    portENTER_CRITICAL(&p->mux);

    pin_write(p->clk_mask, 0);
    delay_cycles(US_TO_CYCLES(2));
    pin_write(p->data_mask, 1);
    data_dir_out(p);

    port_send_ddr(p, (const uint8_t *)hdr, sizeof(*hdr), prof->setup_cycles, prof->hold_cycles);
    if (hdr->payload_len > 0) {
        delay_cycles(US_TO_CYCLES(2));
        port_send_ddr(p, payload, hdr->payload_len, prof->setup_cycles, prof->hold_cycles);
        port_send_ddr(p, (const uint8_t *)&crc, sizeof(crc), prof->setup_cycles, prof->hold_cycles);
    }

    /* Bước 3: Chuyển DATA sang Input chờ ACK_READY (DATA = 0) và đọc 1-Byte ACK */
    data_dir_in(p);

    uint32_t ta = esp_cpu_get_cycle_count();
    while (pin_read(p->data_mask) != 0) {
        if ((uint32_t)(esp_cpu_get_cycle_count() - ta) > US_TO_CYCLES(140)) {
            portEXIT_CRITICAL(&p->mux);
            *out_dur_us = (uint32_t)(esp_cpu_get_cycle_count() - t0) / CPU_CYCLES_PER_US;
            return PHY_TIMEOUT;
        }
    }

    *out_ack = port_tx_read_ack(p, prof);

    portEXIT_CRITICAL(&p->mux);
    *out_dur_us = (uint32_t)(esp_cpu_get_cycle_count() - t0) / CPU_CYCLES_PER_US;
    return PHY_OK;
}

phy_status_t IRAM_ATTR phy_rx_recv_frame(uint8_t rx_profile_id,
                                         uint32_t wait_rts_us,
                                         bool has_space,
                                         frame_header_t *out_hdr,
                                         uint8_t *out_payload)
{
    phy_port_t *p = &s_rx_port;
    bool filter   = g_profiles[rx_profile_id].filter_noise;

    data_dir_in(p);

    /* Bước 1: Chờ RTS (CLK = 1) từ Tx */
    uint32_t t0 = esp_cpu_get_cycle_count();
    while (pin_read(p->clk_mask) == 0) {
        if ((uint32_t)(esp_cpu_get_cycle_count() - t0) > US_TO_CYCLES(wait_rts_us)) {
            return PHY_TIMEOUT;
        }
    }

    /* Bước 2: Phát CTS (DATA = 0) và kiểm tra xung SYNC_BREAK (> 150 us) */
    portENTER_CRITICAL(&p->mux);
    pin_write(p->data_mask, 0);
    data_dir_out(p);

    uint32_t tc = esp_cpu_get_cycle_count();
    while (pin_read(p->clk_mask) == 1) {
        if ((uint32_t)(esp_cpu_get_cycle_count() - tc) > US_TO_CYCLES(150)) {
            data_dir_in(p);
            portEXIT_CRITICAL(&p->mux);
            while (pin_read(p->clk_mask) == 1 &&
                   (uint32_t)(esp_cpu_get_cycle_count() - tc) < US_TO_CYCLES(2000)) {
            }
            return PHY_SYNC_BREAK;
        }
    }
    data_dir_in(p);

    /* Bước 3: Thu Header 8 byte và kiểm tra CRC-8 */
    if (!port_recv_ddr(p, (uint8_t *)out_hdr, sizeof(*out_hdr), filter)) {
        portEXIT_CRITICAL(&p->mux);
        port_wait_bus_idle(p);
        return PHY_TIMEOUT;
    }

    if (out_hdr->magic != FRAME_MAGIC_BYTE ||
        out_hdr->payload_len > MAX_PAYLOAD_BYTES ||
        esp_rom_crc8_le(0, (const uint8_t *)out_hdr, 7) != out_hdr->header_crc8) {
        portEXIT_CRITICAL(&p->mux);
        port_wait_bus_idle(p);
        return PHY_CRC_ERROR;
    }

    /* Bước 4: Thu Payload + CRC-32 và kiểm tra toàn vẹn */
    uint8_t ack = ACK_CODE_OK;
    if (out_hdr->payload_len > 0) {
        uint32_t rx_crc = 0;

        if (!port_recv_ddr(p, out_payload, out_hdr->payload_len, filter) ||
            !port_recv_ddr(p, (uint8_t *)&rx_crc, sizeof(rx_crc), filter)) {
            portEXIT_CRITICAL(&p->mux);
            port_wait_bus_idle(p);
            return PHY_TIMEOUT;
        }

        if (esp_rom_crc32_le(0, out_payload, out_hdr->payload_len) != rx_crc) {
            ack = ACK_CODE_CRC_ERROR;
        } else if (out_hdr->frame_type == FRAME_TYPE_DATA && !has_space) {
            ack = ACK_CODE_BUSY;
        }
    }

    /* Bước 5: Đảo chiều gửi 1-Byte ACK về Tx */
    port_rx_write_ack(p, ack, filter);

    portEXIT_CRITICAL(&p->mux);
    return (ack == ACK_CODE_CRC_ERROR) ? PHY_CRC_ERROR : PHY_OK;
}
