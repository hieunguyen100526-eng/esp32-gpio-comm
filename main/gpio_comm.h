#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/gpio.h"

/* ============================================================================
 * 1. SƠ ĐỒ ĐẤU NỐI 02 DÂY VẬT LÝ TRÊN BO ESP32-WROOM-32
 * ============================================================================
 *   - Dây 1 (Xung nhịp CLK) : Nối GPIO 18 (Tx) <---> GPIO 19 (Rx)
 *   - Dây 2 (Dữ liệu DATA)  : Nối GPIO 21 (Tx) <---> GPIO 22 (Rx)
 *   Tx Task chỉ chạm vào chân 18, 21. Rx Task chỉ chạm vào chân 19, 22.
 */
#define TX_CLK_PIN              18
#define RX_CLK_PIN              19
#define TX_DATA_PIN             21
#define RX_DATA_PIN             22

#define TX_CLK_MASK             (1UL << TX_CLK_PIN)
#define RX_CLK_MASK             (1UL << RX_CLK_PIN)
#define TX_DATA_MASK            (1UL << TX_DATA_PIN)
#define RX_DATA_MASK            (1UL << RX_DATA_PIN)

/* Gán từng Task vào 2 nhân CPU độc lập của ESP32 */
#define RX_TASK_CORE            0       /* Core 0 */
#define TX_TASK_CORE            1       /* Core 1 */

/* CPU 240 MHz -> 1 micro-giây = 240 chu kỳ xung nhịp CPU */
#define CPU_CYCLES_PER_US       240UL
#define US_TO_CYCLES(us)        ((uint32_t)((us) * CPU_CYCLES_PER_US))

#define MAX_PAYLOAD_BYTES       512U    /* Tối đa 512 byte dữ liệu mỗi khung */
#define MAX_MESSAGE_BYTES       8192U   /* Hỗ trợ gửi gói dữ liệu lớn tới 8 KB */

/* ============================================================================
 * 2. BẢNG 5 MỨC TỐC ĐỘ THÍCH NGHI (P0 DÂY RẤT DÀI -> P4 DÂY NGẮN TỐC ĐỘ CAO)
 * ============================================================================ */
#define NUM_PROFILES            5U
#define PROFILE_SAFE            0U

typedef struct {
    uint8_t          id;
    const char      *name;
    uint32_t         setup_cycles;  /* Chu kỳ giữ DATA ổn định trước khi gạt CLK */
    uint32_t         hold_cycles;   /* Chu kỳ giữ DATA ổn định sau khi gạt CLK */
    bool             filter_noise;  /* true = bật lọc nhiễu đa mẫu cho dây dài */
    gpio_drive_cap_t drive_cap;     /* Dòng lái chân GPIO (CAP_1 chống dội sóng dây dài) */
    uint16_t         mtu_bytes;     /* Kích thước khung tối ưu theo chất lượng dây */
} speed_profile_t;

extern const speed_profile_t g_profiles[NUM_PROFILES];

/* ============================================================================
 * 3. CẤU TRÚC KHUNG TIN TRÊN DÂY (8 BYTE HEADER + PAYLOAD + 4 BYTE CRC32)
 * ============================================================================ */
#define FRAME_MAGIC_BYTE        0xA5U   /* Nhị phân 10100101 nhận diện đầu khung */

#define FRAME_TYPE_DATA         1U      /* Khung mang dữ liệu người dùng */
#define FRAME_TYPE_PING         2U      /* Khung kiểm tra dây còn cắm hay không */
#define FRAME_TYPE_TRAIN        3U      /* Khung gửi mẫu thử chất lượng dây */
#define FRAME_TYPE_SET_PROFILE  4U      /* Khung báo bên Rx đổi sang Profile mới */

#define FLAG_FIRST_PART         0x01U   /* Mảnh đầu tiên của bản tin */
#define FLAG_LAST_PART          0x02U   /* Mảnh cuối cùng của bản tin */

/* Mã phản hồi 1 Byte từ Rx gửi ngược về Tx sau mỗi khung */
#define ACK_CODE_OK             0x5AU   /* Nhận thành công 100% */
#define ACK_CODE_CRC_ERROR      0xA5U   /* Dữ liệu bị lỗi, yêu cầu gửi lại */
#define ACK_CODE_BUSY           0x3CU   /* Hàng đợi Rx đang đầy tạm thời */
#define ACK_CODE_NONE           0x00U

typedef struct __attribute__((packed)) {
    uint8_t  magic;         /* Byte 0: Luôn bằng 0xA5 */
    uint8_t  frame_type;    /* Byte 1: Loại khung (DATA / PING / TRAIN / SET_PROFILE) */
    uint8_t  flags;         /* Byte 2: Cờ phân mảnh (FLAG_FIRST_PART | FLAG_LAST_PART) */
    uint8_t  seq_num;       /* Byte 3: Số thứ tự khung (0..255) chống mất/trùng gói */
    uint16_t payload_len;   /* Byte 4..5: Số byte dữ liệu đi kèm (0..512) */
    uint8_t  param;         /* Byte 6: Tham số phụ (mã Profile cần chuyển) */
    uint8_t  header_crc8;   /* Byte 7: Mã kiểm lỗi CRC-8 của 7 byte trên */
} frame_header_t;

typedef enum {
    PHY_OK = 0,
    PHY_TIMEOUT,            /* Hết giờ chờ xung / tuột dây */
    PHY_SYNC_BREAK,         /* Nhận xung đồng bộ lại đường truyền */
    PHY_CRC_ERROR           /* Sai mã kiểm lỗi CRC-8 hoặc CRC-32 */
} phy_status_t;

typedef struct {
    bool     link_connected;
    bool     auto_adapt;
    uint8_t  current_profile;
    uint64_t total_payload_bytes;
    uint64_t total_active_time_us;
    uint32_t frames_sent_ok;
    uint32_t frames_retried;
    uint32_t disconnect_count;
    uint32_t reconnect_count;
    uint32_t current_goodput_kbps;
    uint32_t profile_test_kbps[NUM_PROFILES];
    bool     profile_test_pass[NUM_PROFILES];
} comm_stats_t;

/* ============================================================================
 * 4. KHAI BÁO CÁC HÀM GIAO TIẾP
 * ============================================================================ */
void         phy_tx_init(void);
void         phy_rx_init(void);
void         phy_tx_set_drive(uint8_t profile_id);
void         phy_tx_send_sync_break(void);

phy_status_t phy_tx_send_frame(uint8_t profile_id,
                               const frame_header_t *header,
                               const uint8_t *payload,
                               uint8_t *out_ack_code,
                               uint32_t *out_duration_us);

phy_status_t phy_rx_recv_frame(uint8_t rx_profile_id,
                               uint32_t wait_rts_us,
                               bool rx_queue_has_space,
                               frame_header_t *out_header,
                               uint8_t *out_payload);

esp_err_t    comm_start(void);
esp_err_t    comm_send_message(const uint8_t *data, size_t length, uint32_t timeout_ms);
esp_err_t    comm_recv_message(uint8_t *buffer, size_t max_length, size_t *out_length, uint32_t timeout_ms);

void         comm_trigger_retrain(void);
void         comm_set_auto_adapt(bool enable, uint8_t locked_profile);
void         comm_clear_queues(void);
void         comm_reset_stats(void);
void         comm_get_stats(comm_stats_t *out_stats);
