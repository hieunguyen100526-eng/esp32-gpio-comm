#include "gpio_comm.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"

static const char *TAG = "GPIO_COMM";

/* 1 mảnh dữ liệu trong hàng đợi FreeRTOS Queue */
typedef struct {
    uint16_t length;
    uint8_t  flags;
    uint8_t  data[MAX_PAYLOAD_BYTES];
} queue_chunk_t;

/* Hàng đợi đầu vào của Tx (Core 1) và hàng đợi đầu ra của Rx (Core 0) hoàn toàn tách biệt */
static QueueHandle_t s_tx_queue = NULL;
static QueueHandle_t s_rx_queue = NULL;

/* Biến trạng thái riêng của phía Phát (Tx Task - Core 1) */
static comm_stats_t  s_stats;
static uint8_t       s_tx_seq         = 0;
static uint8_t       s_max_clean_prof = 0;
static volatile bool s_req_retrain    = false;

/* Biến trạng thái riêng của phía Thu (Rx Task - Core 0) */
static uint8_t       s_rx_profile     = PROFILE_SAFE;
static uint8_t       s_rx_last_seq    = 0;
static bool          s_rx_has_seq     = false;

/* Điền 8 byte Header và tính CRC-8 */
static void build_header(frame_header_t *hdr, uint8_t type, uint8_t flags,
                         uint8_t seq, uint16_t len, uint8_t param)
{
    hdr->magic       = FRAME_MAGIC_BYTE;
    hdr->frame_type  = type;
    hdr->flags       = flags;
    hdr->seq_num     = seq;
    hdr->payload_len = len;
    hdr->param       = param;
    hdr->header_crc8 = esp_rom_crc8_le(0, (const uint8_t *)hdr, 7);
}

/* Gửi khung PING ở tốc độ chậm P0 để kiểm tra 2 dây có đang cắm hay không */
static bool tx_check_wire_connected(void)
{
    frame_header_t hdr;
    uint8_t ack = 0;
    uint32_t dur = 0;
    build_header(&hdr, FRAME_TYPE_PING, 0, ++s_tx_seq, 0, 0);
    phy_status_t st = phy_tx_send_frame(PROFILE_SAFE, &hdr, NULL, &ack, &dur);
    return (st == PHY_OK && ack == ACK_CODE_OK);
}

/* Báo cho bên Rx đổi sang Profile mới (luôn gửi lệnh đổi ở tốc độ an toàn P0) */
static bool tx_apply_profile_both_sides(uint8_t new_prof)
{
    frame_header_t hdr;
    uint8_t ack = 0;
    uint32_t dur = 0;

    phy_tx_send_sync_break();
    build_header(&hdr, FRAME_TYPE_SET_PROFILE, 0, ++s_tx_seq, 0, new_prof);

    if (phy_tx_send_frame(PROFILE_SAFE, &hdr, NULL, &ack, &dur) == PHY_OK && ack == ACK_CODE_OK) {
        phy_tx_set_drive(new_prof);
        s_stats.current_profile = new_prof;
        return true;
    }
    return false;
}

/* ============================================================================
 * 1. TỰ ĐỘNG ĐO CHẤT LƯỢNG ĐƯỜNG DÂY & CHỌN TỐC ĐỘ (LINK TRAINING P0..P4)
 * ============================================================================ */
static bool tx_run_link_training(void)
{
    phy_tx_set_drive(PROFILE_SAFE);
    phy_tx_send_sync_break();
    if (!tx_check_wire_connected()) {
        return false;
    }

    /* Mẫu byte khắc nghiệt kiểm tra cả đảo bit nhanh (0xAA/0x55) lẫn nạp/xả tụ dây dài (0x01/0xFE) */
    uint8_t test_data[MAX_PAYLOAD_BYTES];
    const uint8_t patterns[4] = { 0xAA, 0x55, 0x01, 0xFE };
    for (int i = 0; i < MAX_PAYLOAD_BYTES; i++) {
        test_data[i] = patterns[i & 3];
    }

    uint8_t best_prof = PROFILE_SAFE;

    for (uint8_t p = 0; p < NUM_PROFILES; p++) {
        s_stats.profile_test_pass[p] = false;
        s_stats.profile_test_kbps[p] = 0;

        if (!tx_apply_profile_both_sides(p)) {
            continue;
        }

        uint16_t len = g_profiles[p].mtu_bytes;
        uint32_t total_us = 0;
        bool all_ok = true;

        for (int k = 0; k < 4; k++) {
            frame_header_t hdr;
            uint8_t ack = 0;
            uint32_t dur_us = 0;
            build_header(&hdr, FRAME_TYPE_TRAIN, 0, ++s_tx_seq, len, 0);

            if (phy_tx_send_frame(p, &hdr, test_data, &ack, &dur_us) == PHY_OK && ack == ACK_CODE_OK) {
                total_us += dur_us;
            } else {
                all_ok = false;
                phy_tx_send_sync_break();
                break;
            }
        }

        if (all_ok && total_us > 0) {
            s_stats.profile_test_pass[p] = true;
            s_stats.profile_test_kbps[p] = (uint32_t)((4ULL * len * 8ULL * 1000ULL) / total_us);
            best_prof = p;
        }
    }

    s_max_clean_prof = best_prof;
    uint8_t target = s_stats.auto_adapt ? best_prof : s_stats.current_profile;
    if (!tx_apply_profile_both_sides(target)) {
        tx_apply_profile_both_sides(PROFILE_SAFE);
    }

    ESP_LOGI(TAG, "[THICH NGHI] Do day xong -> Chon %s (~%lu kbps)",
             g_profiles[s_stats.current_profile].name,
             (unsigned long)s_stats.profile_test_kbps[s_stats.current_profile]);
    return true;
}

/* ============================================================================
 * 2. TIẾN TRÌNH PHÁT: TX TASK (CHẠY TRÊN CORE 1)
 * ============================================================================ */
static void tx_task(void *arg)
{
    (void)arg;
    uint32_t consecutive_ok     = 0;
    uint32_t consecutive_errors = 0;
    uint32_t frames_since_yield = 0;
    int64_t  win_start_us       = esp_timer_get_time();
    uint64_t win_base_bytes     = 0;

    s_stats.link_connected = tx_run_link_training();
    if (!s_stats.link_connected) {
        ESP_LOGW(TAG, "Chua cam day GPIO 18<->19 va 21<->22. Dang cho ket noi...");
    }

    queue_chunk_t chunk;

    for (;;) {
        /* Tính Goodput thực tế mỗi 500 ms */
        int64_t now_us = esp_timer_get_time();
        if (now_us - win_start_us >= 500000LL) {
            uint64_t bytes_delta = s_stats.total_payload_bytes - win_base_bytes;
            s_stats.current_goodput_kbps = (uint32_t)((bytes_delta * 8000ULL) / (uint64_t)(now_us - win_start_us));
            win_start_us   = now_us;
            win_base_bytes = s_stats.total_payload_bytes;
        }

        if (s_req_retrain) {
            s_req_retrain = false;
            s_stats.link_connected = tx_run_link_training();
        }

        /* Đang mất dây -> Dò tìm tự động mỗi 80 ms cho tới khi cắm lại */
        if (!s_stats.link_connected) {
            phy_tx_send_sync_break();
            if (tx_check_wire_connected() && tx_run_link_training()) {
                s_stats.link_connected = true;
                s_stats.reconnect_count++;
                ESP_LOGI(TAG, "[KHOI PHUC] Da cam day tro lai!");
            } else {
                vTaskDelay(pdMS_TO_TICKS(80));
            }
            continue;
        }

        /* Chờ lấy mảnh dữ liệu cần gửi từ Queue (50 ms) */
        if (xQueueReceive(s_tx_queue, &chunk, pdMS_TO_TICKS(50)) != pdTRUE) {
            if (!tx_check_wire_connected()) {
                s_stats.link_connected = false;
                s_stats.disconnect_count++;
                ESP_LOGW(TAG, "[LOI DAY] Phat hien tuột/đứt dây tín hiệu!");
            }
            continue;
        }

        /* Gửi tin cậy (Stop-and-Wait ARQ): Lỗi thì tự gửi lại đến khi nhận được ACK_OK */
        uint8_t seq = ++s_tx_seq;
        uint32_t fail_streak = 0;

        for (;;) {
            frame_header_t hdr;
            uint8_t ack = ACK_CODE_NONE;
            uint32_t dur_us = 0;

            build_header(&hdr, FRAME_TYPE_DATA, chunk.flags, seq, chunk.length, 0);
            phy_status_t st = phy_tx_send_frame(s_stats.current_profile, &hdr, chunk.data, &ack, &dur_us);

            if (st == PHY_OK && ack == ACK_CODE_OK) {
                s_stats.frames_sent_ok++;
                s_stats.total_payload_bytes  += chunk.length;
                s_stats.total_active_time_us += dur_us;
                consecutive_ok++;
                consecutive_errors = 0;

                /* Kênh sạch 120 khung liên tiếp -> Tự nâng +1 mức tốc độ */
                if (s_stats.auto_adapt &&
                    s_stats.current_profile < s_max_clean_prof &&
                    consecutive_ok >= 120) {
                    consecutive_ok = 0;
                    tx_apply_profile_both_sides(s_stats.current_profile + 1);
                }
                break;
            }

            if (st == PHY_OK && ack == ACK_CODE_BUSY) {
                vTaskDelay(1);
                continue;
            }

            /* Xử lý khi lỗi: Tăng Retry và tự động hạ tốc độ nếu lỗi 2 lần liên tiếp */
            s_stats.frames_retried++;
            consecutive_errors++;
            consecutive_ok = 0;
            fail_streak++;

            if (s_stats.auto_adapt && consecutive_errors >= 2 && s_stats.current_profile > PROFILE_SAFE) {
                consecutive_errors = 0;
                uint8_t lower = s_stats.current_profile - 1;
                ESP_LOGW(TAG, "[THICH NGHI] Co nhieu -> Ha toc do xuong %s", g_profiles[lower].name);
                tx_apply_profile_both_sides(lower);
            }

            if (fail_streak >= 5) {
                fail_streak = 0;
                if (!tx_run_link_training()) {
                    s_stats.link_connected = false;
                    s_stats.disconnect_count++;
                    ESP_LOGW(TAG, "[LOI DAY] Mat ket noi! Dang doi cam day lai de truyen tiep...");
                    while (!s_stats.link_connected) {
                        vTaskDelay(pdMS_TO_TICKS(80));
                        if (tx_run_link_training()) {
                            s_stats.link_connected = true;
                            s_stats.reconnect_count++;
                            ESP_LOGI(TAG, "[KHOI PHUC] Da cam day lai! Truyen tiep khong mat du lieu...");
                        }
                    }
                }
            }
        }

        if (++frames_since_yield >= 40) {
            frames_since_yield = 0;
            vTaskDelay(1);
        }
    }
}

/* ============================================================================
 * 3. TIẾN TRÌNH THU: RX TASK (CHẠY TRÊN CORE 0)
 * ============================================================================ */
static void rx_task(void *arg)
{
    (void)arg;
    frame_header_t hdr;
    queue_chunk_t  chunk;
    uint32_t       frames_since_yield = 0;

    for (;;) {
        bool has_space = (uxQueueSpacesAvailable(s_rx_queue) > 0);
        phy_status_t st = phy_rx_recv_frame(s_rx_profile, 2500, has_space, &hdr, chunk.data);

        if (st == PHY_TIMEOUT) {
            frames_since_yield = 0;
            vTaskDelay(1);
            continue;
        }
        if (st == PHY_SYNC_BREAK) {
            s_rx_profile = PROFILE_SAFE;
            continue;
        }
        if (st != PHY_OK) {
            continue;
        }

        if (hdr.frame_type == FRAME_TYPE_SET_PROFILE && hdr.param < NUM_PROFILES) {
            s_rx_profile = hdr.param;
        } else if (hdr.frame_type == FRAME_TYPE_DATA && has_space) {
            /* Bỏ qua nếu là khung trùng lặp do Tx gửi lại */
            if (s_rx_has_seq && hdr.seq_num == s_rx_last_seq) {
                continue;
            }
            s_rx_has_seq  = true;
            s_rx_last_seq = hdr.seq_num;

            chunk.length = hdr.payload_len;
            chunk.flags  = hdr.flags;
            xQueueSend(s_rx_queue, &chunk, pdMS_TO_TICKS(20));
        }

        if (++frames_since_yield >= 40) {
            frames_since_yield = 0;
            vTaskDelay(1);
        }
    }
}

/* ============================================================================
 * 4. HÀM GIAO TIẾP CHO CHƯƠNG TRÌNH CHÍNH (MAIN)
 * ============================================================================ */
esp_err_t comm_start(void)
{
    memset(&s_stats, 0, sizeof(s_stats));
    s_stats.auto_adapt      = true;
    s_stats.current_profile = PROFILE_SAFE;

    phy_rx_init();
    phy_tx_init();

    s_tx_queue = xQueueCreate(24, sizeof(queue_chunk_t));
    s_rx_queue = xQueueCreate(24, sizeof(queue_chunk_t));
    if (!s_tx_queue || !s_rx_queue) return ESP_ERR_NO_MEM;

    xTaskCreatePinnedToCore(rx_task, "rx_core0", 6144, NULL, 18, NULL, RX_TASK_CORE);
    xTaskCreatePinnedToCore(tx_task, "tx_core1", 6144, NULL, 18, NULL, TX_TASK_CORE);
    return ESP_OK;
}

esp_err_t comm_send_message(const uint8_t *data, size_t length, uint32_t timeout_ms)
{
    if (!data || length == 0 || length > MAX_MESSAGE_BYTES) return ESP_ERR_INVALID_ARG;

    size_t offset = 0;
    queue_chunk_t chunk;

    while (offset < length) {
        uint16_t mtu = g_profiles[s_stats.current_profile].mtu_bytes;
        size_t remain = length - offset;
        chunk.length = (remain > mtu) ? mtu : (uint16_t)remain;

        chunk.flags = 0;
        if (offset == 0)                     chunk.flags |= FLAG_FIRST_PART;
        if (offset + chunk.length == length) chunk.flags |= FLAG_LAST_PART;

        memcpy(chunk.data, data + offset, chunk.length);
        if (xQueueSend(s_tx_queue, &chunk, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
        offset += chunk.length;
    }
    return ESP_OK;
}

esp_err_t comm_recv_message(uint8_t *buffer, size_t max_length, size_t *out_length, uint32_t timeout_ms)
{
    size_t total = 0;
    bool started = false;
    queue_chunk_t chunk;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &chunk, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
        if (chunk.flags & FLAG_FIRST_PART) {
            total   = 0;
            started = true;
        }
        if (!started) continue;

        if (total + chunk.length > max_length) return ESP_ERR_INVALID_SIZE;
        memcpy(buffer + total, chunk.data, chunk.length);
        total += chunk.length;

        if (chunk.flags & FLAG_LAST_PART) {
            *out_length = total;
            return ESP_OK;
        }
    }
}

void comm_trigger_retrain(void)
{
    s_req_retrain = true;
}

void comm_set_auto_adapt(bool enable, uint8_t locked_profile)
{
    s_stats.auto_adapt = enable;
    if (!enable && locked_profile < NUM_PROFILES) {
        s_stats.current_profile = locked_profile;
    }
    s_req_retrain = true;
}

void comm_reset_stats(void)
{
    s_stats.total_payload_bytes  = 0;
    s_stats.total_active_time_us = 0;
    s_stats.frames_sent_ok       = 0;
    s_stats.frames_retried       = 0;
}

void comm_get_stats(comm_stats_t *out_stats)
{
    *out_stats = s_stats;
}
