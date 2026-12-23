#include "gpio_comm.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"

static const char *TAG = "GPIO_COMM";

/* 1 mảnh dữ liệu truyền qua FreeRTOS Queue */
typedef struct {
    uint16_t length;
    uint8_t  flags;
    uint8_t  data[MAX_PAYLOAD_BYTES];
} queue_chunk_t;

/* Hàng đợi tách biệt giữa App -> Tx Task (Core 1) và Rx Task (Core 0) -> App */
static QueueHandle_t s_tx_queue  = NULL;
static QueueHandle_t s_rx_queue  = NULL;

/* Spinlock bảo vệ đọc/ghi struct s_stats (chứa biến 64-bit) an toàn giữa 2 nhân CPU */
static portMUX_TYPE  s_stats_mux = portMUX_INITIALIZER_UNLOCKED;
static comm_stats_t  s_stats;

/* Biến riêng của phía Phát (Tx Task - Core 1).
 * Tách riêng s_tx_data_seq (chỉ tăng trên khung DATA) và s_tx_ctrl_seq (cho PING/TRAIN)
 * để khi mạch rỗi gửi hàng trăm khung PING không bao giờ bị tràn vòng 256 làm mất gói thật! */
static uint8_t       s_tx_data_seq     = 0;
static uint8_t       s_tx_ctrl_seq     = 0;
static uint8_t       s_max_clean_prof  = 0;

/* Các cờ lệnh điều khiển chuyển giao an toàn từ app_main sang tx_task */
static volatile bool    s_req_retrain     = false;
static volatile bool    s_req_mode_change = false;
static volatile bool    s_req_abort_tx    = false;
static volatile bool    s_pending_auto    = true;
static volatile uint8_t s_pending_profile = PROFILE_SAFE;

/* Biến riêng của phía Thu (Rx Task - Core 0) */
static uint8_t       s_rx_profile      = PROFILE_SAFE;
static uint8_t       s_rx_last_seq     = 0;
static bool          s_rx_has_seq      = false;

static inline uint8_t get_current_profile_safe(void)
{
    portENTER_CRITICAL(&s_stats_mux);
    uint8_t p = s_stats.current_profile;
    portEXIT_CRITICAL(&s_stats_mux);
    return p;
}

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
    build_header(&hdr, FRAME_TYPE_PING, 0, ++s_tx_ctrl_seq, 0, 0);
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
    build_header(&hdr, FRAME_TYPE_SET_PROFILE, 0, ++s_tx_ctrl_seq, 0, new_prof);

    if (phy_tx_send_frame(PROFILE_SAFE, &hdr, NULL, &ack, &dur) == PHY_OK && ack == ACK_CODE_OK) {
        phy_tx_set_drive(new_prof);
        portENTER_CRITICAL(&s_stats_mux);
        s_stats.current_profile = new_prof;
        portEXIT_CRITICAL(&s_stats_mux);
        return true;
    }
    return false;
}

/* Xử lý yêu cầu đổi chế độ Auto / Khóa Profile ngay bên trong ngữ cảnh của tx_task */
static void tx_process_pending_mode(void)
{
    if (!s_req_mode_change) return;

    portENTER_CRITICAL(&s_stats_mux);
    bool    auto_en = s_pending_auto;
    uint8_t locked  = s_pending_profile;
    s_stats.auto_adapt = auto_en;
    s_req_mode_change  = false;
    portEXIT_CRITICAL(&s_stats_mux);

    if (auto_en) {
        s_req_retrain = true;
    } else {
        bool connected;
        portENTER_CRITICAL(&s_stats_mux);
        connected = s_stats.link_connected;
        portEXIT_CRITICAL(&s_stats_mux);

        if (connected) {
            tx_apply_profile_both_sides(locked);
        } else {
            portENTER_CRITICAL(&s_stats_mux);
            s_stats.current_profile = locked;
            portEXIT_CRITICAL(&s_stats_mux);
        }
    }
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

    uint8_t test_data[MAX_PAYLOAD_BYTES];
    const uint8_t patterns[4] = { 0xAA, 0x55, 0x01, 0xFE };
    for (int i = 0; i < MAX_PAYLOAD_BYTES; i++) {
        test_data[i] = patterns[i & 3];
    }

    uint8_t best_prof = PROFILE_SAFE;
    bool    pass_arr[NUM_PROFILES] = { false };
    uint32_t kbps_arr[NUM_PROFILES] = { 0 };

    for (uint8_t p = 0; p < NUM_PROFILES; p++) {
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
            build_header(&hdr, FRAME_TYPE_TRAIN, 0, ++s_tx_ctrl_seq, len, 0);

            if (phy_tx_send_frame(p, &hdr, test_data, &ack, &dur_us) == PHY_OK && ack == ACK_CODE_OK) {
                total_us += dur_us;
            } else {
                all_ok = false;
                phy_tx_send_sync_break();
                break;
            }
        }

        if (all_ok && total_us > 0) {
            pass_arr[p] = true;
            kbps_arr[p] = (uint32_t)((4ULL * len * 8ULL * 1000ULL) / total_us);
            best_prof   = p;
        }
    }

    s_max_clean_prof = best_prof;

    portENTER_CRITICAL(&s_stats_mux);
    for (uint8_t p = 0; p < NUM_PROFILES; p++) {
        s_stats.profile_test_pass[p] = pass_arr[p];
        s_stats.profile_test_kbps[p] = kbps_arr[p];
    }
    uint8_t target = s_stats.auto_adapt ? best_prof : s_pending_profile;
    portEXIT_CRITICAL(&s_stats_mux);

    if (!tx_apply_profile_both_sides(target)) {
        tx_apply_profile_both_sides(PROFILE_SAFE);
    }

    uint8_t chosen = get_current_profile_safe();
    ESP_LOGI(TAG, "[THICH NGHI] Do day xong -> Chon %s (~%lu kbps)",
             g_profiles[chosen].name, (unsigned long)kbps_arr[chosen]);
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

    bool init_ok = tx_run_link_training();
    portENTER_CRITICAL(&s_stats_mux);
    s_stats.link_connected = init_ok;
    portEXIT_CRITICAL(&s_stats_mux);

    if (!init_ok) {
        ESP_LOGW(TAG, "Chua cam day GPIO 18<->19 va 21<->22. Dang cho ket noi...");
    }

    queue_chunk_t chunk;

    for (;;) {
        /* Cập nhật tốc độ Goodput thực tế mỗi 500 ms */
        int64_t now_us = esp_timer_get_time();
        if (now_us - win_start_us >= 500000LL) {
            portENTER_CRITICAL(&s_stats_mux);
            uint64_t cur_bytes = s_stats.total_payload_bytes;
            uint64_t bytes_delta = (cur_bytes >= win_base_bytes) ? (cur_bytes - win_base_bytes) : 0;
            s_stats.current_goodput_kbps = (uint32_t)((bytes_delta * 8000ULL) / (uint64_t)(now_us - win_start_us));
            portEXIT_CRITICAL(&s_stats_mux);
            win_start_us   = now_us;
            win_base_bytes = cur_bytes;
        }

        tx_process_pending_mode();
        s_req_abort_tx = false;

        if (s_req_retrain) {
            s_req_retrain = false;
            bool ok = tx_run_link_training();
            portENTER_CRITICAL(&s_stats_mux);
            s_stats.link_connected = ok;
            portEXIT_CRITICAL(&s_stats_mux);
        }

        bool is_connected;
        portENTER_CRITICAL(&s_stats_mux);
        is_connected = s_stats.link_connected;
        portEXIT_CRITICAL(&s_stats_mux);

        /* Đang mất dây -> Dò tìm tự động mỗi 80 ms cho tới khi cắm lại */
        if (!is_connected) {
            phy_tx_send_sync_break();
            if (tx_check_wire_connected() && tx_run_link_training()) {
                portENTER_CRITICAL(&s_stats_mux);
                s_stats.link_connected = true;
                s_stats.reconnect_count++;
                portEXIT_CRITICAL(&s_stats_mux);
                ESP_LOGI(TAG, "[KHOI PHUC] Da cam day tro lai!");
            } else {
                vTaskDelay(pdMS_TO_TICKS(80));
            }
            continue;
        }

        /* Chờ lấy mảnh dữ liệu cần gửi từ Queue (50 ms) */
        if (xQueueReceive(s_tx_queue, &chunk, pdMS_TO_TICKS(50)) != pdTRUE) {
            if (!tx_check_wire_connected()) {
                portENTER_CRITICAL(&s_stats_mux);
                s_stats.link_connected = false;
                s_stats.disconnect_count++;
                portEXIT_CRITICAL(&s_stats_mux);
                ESP_LOGW(TAG, "[LOI DAY] Phat hien tuot/dut day tin hieu!");
            }
            continue;
        }

        /* Gửi tin cậy (Stop-and-Wait ARQ): Chỉ tăng s_tx_data_seq cho gói DATA thật */
        uint8_t seq = ++s_tx_data_seq;
        uint32_t fail_streak = 0;

        for (;;) {
            if (s_req_abort_tx) {
                s_req_abort_tx = false;
                break; /* Người dùng hủy luồng khi đang rút dây -> Thoát ngay không treo */
            }
            tx_process_pending_mode();

            uint8_t prof = get_current_profile_safe();
            frame_header_t hdr;
            uint8_t ack = ACK_CODE_NONE;
            uint32_t dur_us = 0;

            build_header(&hdr, FRAME_TYPE_DATA, chunk.flags, seq, chunk.length, 0);
            phy_status_t st = phy_tx_send_frame(prof, &hdr, chunk.data, &ack, &dur_us);

            /* Cộng thời gian thực thi của MỌI lần phát (kể cả lần lỗi/retry) để Goodput trung thực */
            portENTER_CRITICAL(&s_stats_mux);
            s_stats.total_active_time_us += dur_us;
            portEXIT_CRITICAL(&s_stats_mux);

            if (st == PHY_OK && ack == ACK_CODE_OK) {
                bool auto_en;
                portENTER_CRITICAL(&s_stats_mux);
                s_stats.frames_sent_ok++;
                s_stats.total_payload_bytes += chunk.length;
                auto_en = s_stats.auto_adapt;
                portEXIT_CRITICAL(&s_stats_mux);

                consecutive_ok++;
                consecutive_errors = 0;

                /* Kênh sạch 120 khung liên tiếp -> Tự nâng +1 mức tốc độ */
                if (auto_en && prof < s_max_clean_prof && consecutive_ok >= 120) {
                    consecutive_ok = 0;
                    tx_apply_profile_both_sides(prof + 1);
                }
                break;
            }

            if (st == PHY_OK && ack == ACK_CODE_BUSY) {
                vTaskDelay(1);
                continue;
            }

            /* Xử lý khi lỗi: Tăng Retry và tự động hạ tốc độ nếu lỗi 2 lần liên tiếp */
            bool auto_en;
            portENTER_CRITICAL(&s_stats_mux);
            s_stats.frames_retried++;
            auto_en = s_stats.auto_adapt;
            portEXIT_CRITICAL(&s_stats_mux);

            consecutive_errors++;
            consecutive_ok = 0;
            fail_streak++;

            if (auto_en && consecutive_errors >= 2 && prof > PROFILE_SAFE) {
                consecutive_errors = 0;
                uint8_t lower = prof - 1;
                ESP_LOGW(TAG, "[THICH NGHI] Co nhieu -> Ha toc do xuong %s", g_profiles[lower].name);
                tx_apply_profile_both_sides(lower);
            }

            if (fail_streak >= 5) {
                fail_streak = 0;
                if (!tx_run_link_training()) {
                    portENTER_CRITICAL(&s_stats_mux);
                    s_stats.link_connected = false;
                    s_stats.disconnect_count++;
                    portEXIT_CRITICAL(&s_stats_mux);
                    ESP_LOGW(TAG, "[LOI DAY] Mat ket noi! Dang doi cam day lai de truyen tiep...");

                    while (!s_req_abort_tx) {
                        tx_process_pending_mode();
                        vTaskDelay(pdMS_TO_TICKS(80));
                        if (tx_run_link_training()) {
                            portENTER_CRITICAL(&s_stats_mux);
                            s_stats.link_connected = true;
                            s_stats.reconnect_count++;
                            portEXIT_CRITICAL(&s_stats_mux);
                            ESP_LOGI(TAG, "[KHOI PHUC] Da cam day lai! Truyen tiep khong mat du lieu...");
                            break;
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
            /* Bỏ qua nếu là khung trùng lặp do Tx gửi lại (chỉ so khớp với s_tx_data_seq) */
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
        uint8_t prof = get_current_profile_safe();
        uint16_t mtu = g_profiles[prof].mtu_bytes;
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

static size_t s_reasm_total   = 0;
static bool   s_reasm_started = false;

esp_err_t comm_recv_message(uint8_t *buffer, size_t max_length, size_t *out_length, uint32_t timeout_ms)
{
    queue_chunk_t chunk;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &chunk, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
        if (chunk.flags & FLAG_FIRST_PART) {
            s_reasm_total   = 0;
            s_reasm_started = true;
        }
        if (!s_reasm_started) continue;

        if (s_reasm_total + chunk.length > max_length) {
            s_reasm_started = false;
            s_reasm_total   = 0;
            return ESP_ERR_INVALID_SIZE;
        }
        memcpy(buffer + s_reasm_total, chunk.data, chunk.length);
        s_reasm_total += chunk.length;

        if (chunk.flags & FLAG_LAST_PART) {
            *out_length     = s_reasm_total;
            s_reasm_total   = 0;
            s_reasm_started = false;
            return ESP_OK;
        }
    }
}

void comm_clear_queues(void)
{
    s_req_abort_tx  = true;
    s_reasm_total   = 0;
    s_reasm_started = false;
    if (s_tx_queue) xQueueReset(s_tx_queue);
    if (s_rx_queue) xQueueReset(s_rx_queue);
    vTaskDelay(pdMS_TO_TICKS(20));
    if (s_rx_queue) xQueueReset(s_rx_queue);
}

void comm_trigger_retrain(void)
{
    s_req_retrain = true;
}

void comm_set_auto_adapt(bool enable, uint8_t locked_profile)
{
    portENTER_CRITICAL(&s_stats_mux);
    s_pending_auto = enable;
    if (!enable && locked_profile < NUM_PROFILES) {
        s_pending_profile = locked_profile;
    }
    s_req_mode_change = true;
    portEXIT_CRITICAL(&s_stats_mux);
}

void comm_reset_stats(void)
{
    portENTER_CRITICAL(&s_stats_mux);
    s_stats.total_payload_bytes  = 0;
    s_stats.total_active_time_us = 0;
    s_stats.frames_sent_ok       = 0;
    s_stats.frames_retried       = 0;
    portEXIT_CRITICAL(&s_stats_mux);
}

void comm_get_stats(comm_stats_t *out_stats)
{
    portENTER_CRITICAL(&s_stats_mux);
    *out_stats = s_stats;
    portEXIT_CRITICAL(&s_stats_mux);
}
