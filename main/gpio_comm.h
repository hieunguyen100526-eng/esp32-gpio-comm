#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/gpio.h"

/* ============================================================================
 * 1. PHẦN CỨNG 02 DÂY VẬT LÝ: [Dây 1 CLK: 18 -> 19] | [Dây 2 DATA: 21 <-> 22]
 * ============================================================================ */
#define TX_CLK_PIN              18
#define RX_CLK_PIN              19
#define TX_DATA_PIN             21
#define RX_DATA_PIN             22

#define RX_TASK_CORE            0
#define TX_TASK_CORE            1

#define CPU_CYCLES_PER_US       240UL
#define US_TO_CYCLES(us)        ((uint32_t)((us) * CPU_CYCLES_PER_US))

#define MAX_PAYLOAD_BYTES       512U
#define MAX_MESSAGE_BYTES       8192U

/* ============================================================================
 * 2. BẢNG 5 CẤU HÌNH TỐC ĐỘ SẮP XẾP TĂNG DẦN (PHỤC VỤ BINARY SEARCH)
 * ============================================================================ */
#define NUM_PROFILES            5U
#define PROFILE_SAFE            0U

typedef enum {
    PROBE_SKIP = 0,     /* Bỏ qua nhờ tìm kiếm nhị phân Binary Search O(log N) */
    PROBE_PASS = 1,
    PROBE_FAIL = 2
} probe_result_t;

typedef struct {
    uint8_t          id;
    const char      *name;
    uint32_t         setup_cycles;
    uint32_t         hold_cycles;
    bool             filter_noise;
    gpio_drive_cap_t drive_cap;
    uint16_t         mtu_bytes;
} speed_profile_t;

extern const speed_profile_t g_profiles[NUM_PROFILES];

/* ============================================================================
 * 3. GIAO THỨC KHUNG TIN (8B HEADER + PAYLOAD + 4B CRC32) & 1-BYTE ACK
 * ============================================================================ */
#define FRAME_MAGIC_BYTE        0xA5U

#define FRAME_TYPE_DATA         1U
#define FRAME_TYPE_PING         2U
#define FRAME_TYPE_TRAIN        3U
#define FRAME_TYPE_SET_PROFILE  4U

#define FLAG_FIRST_PART         0x01U
#define FLAG_LAST_PART          0x02U

#define ACK_CODE_NONE           0x00U
#define ACK_CODE_OK             0x5AU
#define ACK_CODE_CRC_ERROR      0xA5U
#define ACK_CODE_BUSY           0x3CU

typedef struct __attribute__((packed)) {
    uint8_t  magic;
    uint8_t  frame_type;
    uint8_t  flags;
    uint8_t  seq_num;
    uint16_t payload_len;
    uint8_t  param;
    uint8_t  header_crc8;
} frame_header_t;

typedef enum {
    PHY_OK = 0,
    PHY_TIMEOUT,
    PHY_SYNC_BREAK,
    PHY_CRC_ERROR
} phy_status_t;

typedef struct {
    bool           link_connected;
    bool           auto_adapt;
    uint8_t        current_profile;
    uint64_t       total_payload_bytes;
    uint64_t       total_active_time_us;
    uint32_t       frames_sent_ok;
    uint32_t       frames_retried;
    uint32_t       disconnect_count;
    uint32_t       reconnect_count;
    uint32_t       current_goodput_kbps;
    uint32_t       profile_test_kbps[NUM_PROFILES];
    probe_result_t profile_test_res[NUM_PROFILES];
} comm_stats_t;

/* ============================================================================
 * 4. GIAO DIỆN CÁC PHƯƠNG THỨC (METHODS) GIỮA CÁC TẦNG
 * ============================================================================ */
void         phy_tx_init(void);
void         phy_rx_init(void);
void         phy_tx_set_drive(uint8_t profile_id);
void         phy_tx_send_sync_break(void);

phy_status_t phy_tx_send_frame(uint8_t profile_id,
                               const frame_header_t *hdr,
                               const uint8_t *payload,
                               uint8_t *out_ack,
                               uint32_t *out_dur_us);

phy_status_t phy_rx_recv_frame(uint8_t rx_profile_id,
                               uint32_t wait_rts_us,
                               bool has_space,
                               frame_header_t *out_hdr,
                               uint8_t *out_payload);

esp_err_t    comm_start(void);
esp_err_t    comm_send_message(const uint8_t *data, size_t len, uint32_t timeout_ms);
esp_err_t    comm_recv_message(uint8_t *buf, size_t max_len, size_t *out_len, uint32_t timeout_ms);

void         comm_trigger_retrain(bool full_table_scan);
void         comm_set_auto_adapt(bool enable, uint8_t locked_profile);
void         comm_clear_queues(void);
void         comm_reset_stats(void);
void         comm_get_stats(comm_stats_t *out_stats);
