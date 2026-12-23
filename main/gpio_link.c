#include "gpio_comm.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"

static const char *TAG = "GPIO_COMM";

typedef struct {
    uint16_t length;
    uint8_t  flags;
    uint8_t  data[MAX_PAYLOAD_BYTES];
} queue_chunk_t;

/* ============================================================================
 * 1. OOP: ĐÓNG GÓI TRẠM PHÁT (tx_node_t) VÀ TRẠM THU (rx_node_t) ĐỘC LẬP
 * ============================================================================ */
typedef struct {
    QueueHandle_t    queue;
    portMUX_TYPE     mux;
    comm_stats_t     stats;
    uint8_t          data_seq;       /* Chỉ tăng trên gói DATA (tránh tràn vòng 256 bởi PING) */
    uint8_t          ctrl_seq;       /* Dùng riêng cho gói điều khiển PING / TRAIN / SET_PROFILE */
    uint8_t          max_clean_prof;
    uint16_t         err_window;     /* DSA: Cửa sổ trượt bit 16 khung gần nhất (1 = lỗi, 0 = OK) */
    uint32_t         ok_streak;
    volatile bool    req_retrain;
    volatile bool    req_full_scan;
    volatile bool    req_mode_change;
    volatile bool    req_abort;
    volatile bool    pending_auto;
    volatile uint8_t pending_prof;
} tx_node_t;

typedef struct {
    QueueHandle_t queue;
    uint8_t       profile;
    uint8_t       last_seq;
    bool          has_seq;
    size_t        reasm_total;
    bool          reasm_started;
} rx_node_t;

static tx_node_t s_tx = {
    .mux          = portMUX_INITIALIZER_UNLOCKED,
    .pending_auto = true
};

static rx_node_t s_rx = {
    .profile = PROFILE_SAFE
};

#define TX_LOCK(t)   portENTER_CRITICAL(&(t)->mux)
#define TX_UNLOCK(t) portEXIT_CRITICAL(&(t)->mux)

/* Đếm số bit 1 trong cửa sổ trượt 16-bit (thuật toán Brian Kernighan cực gọn) */
static inline int count_error_bits(uint16_t mask)
{
    int count = 0;
    while (mask != 0) {
        mask &= (uint16_t)(mask - 1U);
        count++;
    }
    return count;
}

static uint8_t tx_get_profile(tx_node_t *tx)
{
    TX_LOCK(tx);
    uint8_t p = tx->stats.current_profile;
    TX_UNLOCK(tx);
    return p;
}

static void build_hdr(frame_header_t *h,
                      uint8_t type,
                      uint8_t flags,
                      uint8_t seq,
                      uint16_t len,
                      uint8_t param)
{
    h->magic       = FRAME_MAGIC_BYTE;
    h->frame_type  = type;
    h->flags       = flags;
    h->seq_num     = seq;
    h->payload_len = len;
    h->param       = param;
    h->header_crc8 = esp_rom_crc8_le(0, (const uint8_t *)h, 7);
}

static bool tx_ping(tx_node_t *tx)
{
    frame_header_t h;
    uint8_t  ack = 0;
    uint32_t dur = 0;

    build_hdr(&h, FRAME_TYPE_PING, 0, ++tx->ctrl_seq, 0, 0);
    phy_status_t st = phy_tx_send_frame(PROFILE_SAFE, &h, NULL, &ack, &dur);

    return (st == PHY_OK && ack == ACK_CODE_OK);
}

static bool tx_sync_profile(tx_node_t *tx, uint8_t prof)
{
    frame_header_t h;
    uint8_t  ack = 0;
    uint32_t dur = 0;

    phy_tx_send_sync_break();
    build_hdr(&h, FRAME_TYPE_SET_PROFILE, 0, ++tx->ctrl_seq, 0, prof);

    if (phy_tx_send_frame(PROFILE_SAFE, &h, NULL, &ack, &dur) == PHY_OK && ack == ACK_CODE_OK) {
        phy_tx_set_drive(prof);

        TX_LOCK(tx);
        tx->stats.current_profile = prof;
        TX_UNLOCK(tx);
        return true;
    }
    return false;
}

/* ============================================================================
 * 2. DSA: BINARY SEARCH O(log N) TRONG LINK TRAINING & CỬA SỔ TRƯỢT O(1)
 * ============================================================================ */
static bool tx_probe_profile(tx_node_t *tx, uint8_t p, const uint8_t *pat_buf, uint32_t *out_kbps)
{
    if (!tx_sync_profile(tx, p)) {
        return false;
    }

    uint16_t len    = g_profiles[p].mtu_bytes;
    uint32_t sum_us = 0;

    for (int k = 0; k < 4; k++) {
        frame_header_t h;
        uint8_t  ack = 0;
        uint32_t dur = 0;

        build_hdr(&h, FRAME_TYPE_TRAIN, 0, ++tx->ctrl_seq, len, 0);
        if (phy_tx_send_frame(p, &h, pat_buf, &ack, &dur) == PHY_OK && ack == ACK_CODE_OK) {
            sum_us += dur;
        } else {
            phy_tx_send_sync_break();
            return false;
        }
    }

    *out_kbps = (sum_us > 0) ? (uint32_t)((4ULL * len * 8000ULL) / sum_us) : 0;
    return (*out_kbps > 0);
}

static bool tx_train_channel(tx_node_t *tx, bool full_scan)
{
    phy_tx_set_drive(PROFILE_SAFE);
    phy_tx_send_sync_break();

    uint8_t test_buf[MAX_PAYLOAD_BYTES];
    const uint8_t pat[4] = { 0xAA, 0x55, 0x01, 0xFE };
    for (int i = 0; i < MAX_PAYLOAD_BYTES; i++) {
        test_buf[i] = pat[i & 3];
    }

    probe_result_t res[NUM_PROFILES]  = { PROBE_SKIP };
    uint32_t       kbps[NUM_PROFILES] = { 0 };

    /* Kiểm tra mốc nền an toàn P0 trước tiên */
    if (!tx_probe_profile(tx, PROFILE_SAFE, test_buf, &kbps[0])) {
        return false;
    }
    res[0] = PROBE_PASS;
    uint8_t best = PROFILE_SAFE;

    if (full_scan) {
        for (uint8_t p = 1; p < NUM_PROFILES; p++) {
            if (tx_probe_profile(tx, p, test_buf, &kbps[p])) {
                res[p] = PROBE_PASS;
                best   = p;
            } else {
                res[p] = PROBE_FAIL;
            }
        }
    } else {
        /* Tìm kiếm nhị phân Binary Search O(log N) trên mảng cấu hình đơn điệu [P1..P4] */
        int low  = 1;
        int high = (int)NUM_PROFILES - 1;

        while (low <= high) {
            uint8_t mid = (uint8_t)((low + high) / 2);

            if (tx_probe_profile(tx, mid, test_buf, &kbps[mid])) {
                res[mid] = PROBE_PASS;
                best     = mid;
                low      = (int)mid + 1; /* Đạt -> Thử nửa tốc độ cao hơn */
            } else {
                res[mid] = PROBE_FAIL;
                high     = (int)mid - 1; /* Lỗi -> Lùi về nửa tốc độ thấp hơn */
            }
        }
    }

    tx->max_clean_prof = best;
    tx->err_window     = 0;
    tx->ok_streak      = 0;

    TX_LOCK(tx);
    memcpy(tx->stats.profile_test_res, res, sizeof(res));
    memcpy(tx->stats.profile_test_kbps, kbps, sizeof(kbps));
    uint8_t target = tx->stats.auto_adapt ? best : tx->pending_prof;
    TX_UNLOCK(tx);

    if (!tx_sync_profile(tx, target)) {
        tx_sync_profile(tx, PROFILE_SAFE);
    }

    uint8_t cur = tx_get_profile(tx);
    ESP_LOGI(TAG, "[ADAPT] %s -> Chon %s (~%lu kbps)",
             full_scan ? "FullScan" : "BinarySearch",
             g_profiles[cur].name,
             (unsigned long)kbps[cur]);
    return true;
}

static void tx_apply_pending_mode(tx_node_t *tx)
{
    if (!tx->req_mode_change) {
        return;
    }

    TX_LOCK(tx);
    bool    auto_en = tx->pending_auto;
    bool    conn    = tx->stats.link_connected;
    uint8_t locked  = tx->pending_prof;

    tx->stats.auto_adapt = auto_en;
    tx->req_mode_change  = false;
    TX_UNLOCK(tx);

    if (auto_en) {
        tx->req_retrain   = true;
        tx->req_full_scan = false;
    } else if (conn) {
        tx_sync_profile(tx, locked);
    } else {
        TX_LOCK(tx);
        tx->stats.current_profile = locked;
        TX_UNLOCK(tx);
    }
}

static bool tx_wait_reconnect(tx_node_t *tx)
{
    TX_LOCK(tx);
    if (tx->stats.link_connected) {
        tx->stats.link_connected = false;
        tx->stats.disconnect_count++;
    }
    TX_UNLOCK(tx);

    ESP_LOGW(TAG, "[FAULT] Mat ket noi day! Dang tu dong do cam lai...");

    while (!tx->req_abort) {
        tx_apply_pending_mode(tx);

        if (tx_train_channel(tx, false)) {
            TX_LOCK(tx);
            tx->stats.link_connected = true;
            tx->stats.reconnect_count++;
            TX_UNLOCK(tx);

            ESP_LOGI(TAG, "[RECOVERY] Da khoi phuc ket noi!");
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(80));
    }
    return false;
}

/* Điều chỉnh tốc độ trực tuyến bằng Cửa sổ trượt Bitwise 16 khung O(1) */
static void tx_adapt_online(tx_node_t *tx, uint8_t prof, bool auto_en, bool frame_ok)
{
    tx->err_window = (uint16_t)((tx->err_window << 1) | (frame_ok ? 0U : 1U));
    if (!auto_en) {
        return;
    }

    if (frame_ok) {
        tx->ok_streak++;
        if (tx->ok_streak >= 120 && tx->err_window == 0 && prof < tx->max_clean_prof) {
            tx->ok_streak = 0;
            tx_sync_profile(tx, prof + 1);
        }
    } else {
        tx->ok_streak = 0;

        bool two_in_row   = ((tx->err_window & 0x03U) == 0x03U);
        bool high_win_err = (count_error_bits(tx->err_window) >= 3);

        if ((two_in_row || high_win_err) && prof > PROFILE_SAFE) {
            tx->err_window = 0;
            tx_sync_profile(tx, prof - 1);
        }
    }
}

/* ============================================================================
 * 3. TIẾN TRÌNH TX TASK (CORE 1) VÀ RX TASK (CORE 0)
 * ============================================================================ */
static void tx_task(void *arg)
{
    tx_node_t *tx = (tx_node_t *)arg;

    uint32_t yield_cnt = 0;
    int64_t  win_t0    = esp_timer_get_time();
    uint64_t win_b0    = 0;

    bool up = tx_train_channel(tx, true);
    TX_LOCK(tx);
    tx->stats.link_connected = up;
    TX_UNLOCK(tx);

    queue_chunk_t chunk;

    for (;;) {
        int64_t now = esp_timer_get_time();
        if (now - win_t0 >= 500000LL) {
            TX_LOCK(tx);
            uint64_t b     = tx->stats.total_payload_bytes;
            uint64_t delta = (b >= win_b0) ? (b - win_b0) : 0;
            tx->stats.current_goodput_kbps = (uint32_t)((delta * 8000ULL) / (uint64_t)(now - win_t0));
            TX_UNLOCK(tx);

            win_t0 = now;
            win_b0 = b;
        }

        tx_apply_pending_mode(tx);
        tx->req_abort = false;

        if (tx->req_retrain) {
            bool full         = tx->req_full_scan;
            tx->req_retrain   = false;
            tx->req_full_scan = false;

            bool ok = tx_train_channel(tx, full);
            TX_LOCK(tx);
            tx->stats.link_connected = ok;
            TX_UNLOCK(tx);
        }

        TX_LOCK(tx);
        bool conn = tx->stats.link_connected;
        TX_UNLOCK(tx);

        if (!conn) {
            tx_wait_reconnect(tx);
            continue;
        }

        if (xQueueReceive(tx->queue, &chunk, pdMS_TO_TICKS(50)) != pdTRUE) {
            if (!tx_ping(tx)) {
                tx_wait_reconnect(tx);
            }
            continue;
        }

        uint8_t  seq   = ++tx->data_seq;
        uint32_t fails = 0;

        for (;;) {
            if (tx->req_abort) {
                tx->req_abort = false;
                break;
            }
            tx_apply_pending_mode(tx);

            uint8_t        prof = tx_get_profile(tx);
            uint8_t        ack  = ACK_CODE_NONE;
            uint32_t       dur  = 0;
            frame_header_t h;

            build_hdr(&h, FRAME_TYPE_DATA, chunk.flags, seq, chunk.length, 0);
            phy_status_t st = phy_tx_send_frame(prof, &h, chunk.data, &ack, &dur);

            if (st == PHY_OK && ack == ACK_CODE_BUSY) {
                vTaskDelay(1);
                continue;
            }

            bool ok = (st == PHY_OK && ack == ACK_CODE_OK);

            TX_LOCK(tx);
            tx->stats.total_active_time_us += dur;
            bool auto_en = tx->stats.auto_adapt;
            if (ok) {
                tx->stats.frames_sent_ok++;
                tx->stats.total_payload_bytes += chunk.length;
            } else {
                tx->stats.frames_retried++;
            }
            TX_UNLOCK(tx);

            tx_adapt_online(tx, prof, auto_en, ok);
            if (ok) {
                break;
            }

            if (++fails >= 5) {
                fails = 0;
                if (!tx_train_channel(tx, false) && !tx_wait_reconnect(tx)) {
                    break;
                }
            }
        }

        if (++yield_cnt >= 40) {
            yield_cnt = 0;
            vTaskDelay(1);
        }
    }
}

static void rx_task(void *arg)
{
    rx_node_t     *rx        = (rx_node_t *)arg;
    uint32_t       yield_cnt = 0;
    frame_header_t h;
    queue_chunk_t  chunk;

    for (;;) {
        bool         space = (uxQueueSpacesAvailable(rx->queue) > 0);
        phy_status_t st    = phy_rx_recv_frame(rx->profile, 2500, space, &h, chunk.data);

        if (st == PHY_TIMEOUT) {
            yield_cnt = 0;
            vTaskDelay(1);
            continue;
        }
        if (st == PHY_SYNC_BREAK) {
            rx->profile = PROFILE_SAFE;
            continue;
        }
        if (st != PHY_OK) {
            continue;
        }

        if (h.frame_type == FRAME_TYPE_SET_PROFILE && h.param < NUM_PROFILES) {
            rx->profile = h.param;
        } else if (h.frame_type == FRAME_TYPE_DATA && space) {
            if (rx->has_seq && h.seq_num == rx->last_seq) {
                continue;
            }
            rx->has_seq  = true;
            rx->last_seq = h.seq_num;

            chunk.length = h.payload_len;
            chunk.flags  = h.flags;
            xQueueSend(rx->queue, &chunk, pdMS_TO_TICKS(20));
        }

        if (++yield_cnt >= 40) {
            yield_cnt = 0;
            vTaskDelay(1);
        }
    }
}

/* ============================================================================
 * 4. CÁC PHƯƠNG THỨC PUBLIC API CHO TẦNG ỨNG DỤNG
 * ============================================================================ */
esp_err_t comm_start(void)
{
    s_tx.stats.auto_adapt = true;

    phy_rx_init();
    phy_tx_init();

    s_tx.queue = xQueueCreate(24, sizeof(queue_chunk_t));
    s_rx.queue = xQueueCreate(24, sizeof(queue_chunk_t));
    if (!s_tx.queue || !s_rx.queue) {
        return ESP_ERR_NO_MEM;
    }

    xTaskCreatePinnedToCore(rx_task, "rx_c0", 6144, &s_rx, 18, NULL, RX_TASK_CORE);
    xTaskCreatePinnedToCore(tx_task, "tx_c1", 6144, &s_tx, 18, NULL, TX_TASK_CORE);
    return ESP_OK;
}

esp_err_t comm_send_message(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (!data || len == 0 || len > MAX_MESSAGE_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }

    queue_chunk_t chunk;
    for (size_t off = 0; off < len; off += chunk.length) {
        uint16_t mtu = g_profiles[tx_get_profile(&s_tx)].mtu_bytes;
        size_t   rem = len - off;

        chunk.length = (rem > mtu) ? mtu : (uint16_t)rem;
        chunk.flags  = 0;
        if (off == 0) {
            chunk.flags |= FLAG_FIRST_PART;
        }
        if (off + chunk.length == len) {
            chunk.flags |= FLAG_LAST_PART;
        }

        memcpy(chunk.data, data + off, chunk.length);
        if (xQueueSend(s_tx.queue, &chunk, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
    }
    return ESP_OK;
}

esp_err_t comm_recv_message(uint8_t *buf, size_t max_len, size_t *out_len, uint32_t timeout_ms)
{
    queue_chunk_t chunk;

    for (;;) {
        if (xQueueReceive(s_rx.queue, &chunk, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }

        if (chunk.flags & FLAG_FIRST_PART) {
            s_rx.reasm_total   = 0;
            s_rx.reasm_started = true;
        }
        if (!s_rx.reasm_started) {
            continue;
        }

        if (s_rx.reasm_total + chunk.length > max_len) {
            s_rx.reasm_started = false;
            return ESP_ERR_INVALID_SIZE;
        }

        memcpy(buf + s_rx.reasm_total, chunk.data, chunk.length);
        s_rx.reasm_total += chunk.length;

        if (chunk.flags & FLAG_LAST_PART) {
            *out_len           = s_rx.reasm_total;
            s_rx.reasm_started = false;
            return ESP_OK;
        }
    }
}

void comm_clear_queues(void)
{
    s_tx.req_abort     = true;
    s_rx.reasm_total   = 0;
    s_rx.reasm_started = false;

    if (s_tx.queue) {
        xQueueReset(s_tx.queue);
    }
    if (s_rx.queue) {
        xQueueReset(s_rx.queue);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    if (s_rx.queue) {
        xQueueReset(s_rx.queue);
    }
}

void comm_trigger_retrain(bool full_table_scan)
{
    s_tx.req_full_scan = full_table_scan;
    s_tx.req_retrain   = true;
}

void comm_set_auto_adapt(bool enable, uint8_t locked_prof)
{
    TX_LOCK(&s_tx);
    s_tx.pending_auto = enable;
    if (!enable && locked_prof < NUM_PROFILES) {
        s_tx.pending_prof = locked_prof;
    }
    s_tx.req_mode_change = true;
    TX_UNLOCK(&s_tx);
}

void comm_reset_stats(void)
{
    TX_LOCK(&s_tx);
    s_tx.stats.total_payload_bytes  = 0;
    s_tx.stats.total_active_time_us = 0;
    s_tx.stats.frames_sent_ok       = 0;
    s_tx.stats.frames_retried       = 0;
    TX_UNLOCK(&s_tx);
}

void comm_get_stats(comm_stats_t *out)
{
    TX_LOCK(&s_tx);
    *out = s_tx.stats;
    TX_UNLOCK(&s_tx);
}
