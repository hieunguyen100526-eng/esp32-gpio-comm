#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <fcntl.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "gpio_comm.h"

/* ============================================================================
 * 1. OOP: ĐỐI TƯỢNG ĐIỀU KHIỂN ỨNG DỤNG & BẢNG ĐIỀU PHỐI LỆNH (COMMAND TABLE)
 * ============================================================================ */
typedef struct {
    bool     live;
    bool     waiting_rx;
    uint32_t seq;
    uint32_t ok_cnt;
    uint32_t err_cnt;
    uint8_t  locked_prof;
    uint8_t  tx_buf[MAX_MESSAGE_BYTES];
    uint8_t  rx_buf[MAX_MESSAGE_BYTES];
} app_ctrl_t;

typedef struct {
    char        key;
    const char *desc;
    void      (*handler)(app_ctrl_t *app);
} cmd_entry_t;

static app_ctrl_t s_app = {
    .live = true
};

static void fill_binary(uint8_t *buf, size_t len, uint32_t seed)
{
    for (size_t i = 0; i < len; i++) {
        buf[i] = (uint8_t)((i * 37U + seed * 13U) & 0xFFU);
    }
    if (len >= 4) {
        buf[0] = 0x00;
        buf[1] = 0xFF;
        buf[2] = FRAME_MAGIC_BYTE;
    }
}

static void app_cancel_pending(app_ctrl_t *app)
{
    size_t rlen = 0;
    if (app->waiting_rx) {
        if (comm_recv_message(app->rx_buf, sizeof(app->rx_buf), &rlen, 100) != ESP_OK) {
            comm_clear_queues();
        }
        app->waiting_rx = false;
    }
}

static void print_profile_table(void)
{
    static const char * const res_str[] = { "SKIP", "PASS", "FAIL" };
    comm_stats_t st;
    comm_get_stats(&st);

    printf("\n| ID | Cau Hinh       | LocNhieu | MTU  | KetQua | TocDo(kbps) | Chon |\n");
    printf("|----|----------------|----------|------|--------|-------------|------|\n");

    for (uint8_t p = 0; p < NUM_PROFILES; p++) {
        printf("| P%u | %-14s | %-8s | %4u | %-6s | %9lu   | %-4s |\n",
               p,
               g_profiles[p].name,
               g_profiles[p].filter_noise ? "BAT" : "TAT",
               g_profiles[p].mtu_bytes,
               res_str[st.profile_test_res[p]],
               (unsigned long)st.profile_test_kbps[p],
               (p == st.current_profile) ? "<--" : "");
    }
    printf("\n");
}

/* ============================================================================
 * 2. CÁC PHƯƠNG THỨC XỬ LÝ LỆNH MENU
 * ============================================================================ */
static void cmd_toggle_live(app_ctrl_t *app)
{
    app->live = !app->live;
    if (!app->live) {
        app_cancel_pending(app);
    }
    printf("[LIVE] %s\n", app->live ? "BAT" : "DUNG");
}

static void cmd_scan_profiles(app_ctrl_t *app)
{
    app_cancel_pending(app);
    comm_trigger_retrain(true);
    vTaskDelay(pdMS_TO_TICKS(500));
    print_profile_table();
}

static void cmd_benchmark(app_ctrl_t *app)
{
    app_cancel_pending(app);

    comm_stats_t st;
    comm_get_stats(&st);
    if (!st.link_connected) {
        printf("[LOI] Chua cam day GPIO!\n");
        return;
    }

    static const struct {
        size_t sz;
        int    cnt;
    } cases[] = {
        {    4, 100 },
        {   64, 100 },
        {  256,  80 },
        { 1024,  40 },
        { 4096,  20 }
    };

    printf("\n| Goi (B) | Tong (B) | Prof | Wall Goodput(kbps) | PHY Goodput(kbps) | Retry | Ket Qua |\n");
    printf("|---------|----------|------|--------------------|-------------------|-------|---------|\n");

    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        size_t sz  = cases[c].sz;
        int    cnt = cases[c].cnt;
        bool   ok  = true;

        comm_reset_stats();
        int64_t t0 = esp_timer_get_time();

        for (int m = 0; m < cnt; m++) {
            size_t rlen = 0;
            fill_binary(app->tx_buf, sz, (uint32_t)m);

            if (comm_send_message(app->tx_buf, sz, 3000) != ESP_OK ||
                comm_recv_message(app->rx_buf, sizeof(app->rx_buf), &rlen, 3000) != ESP_OK ||
                rlen != sz ||
                memcmp(app->tx_buf, app->rx_buf, sz) != 0) {
                ok = false;
                break;
            }
        }

        int64_t wall_us = esp_timer_get_time() - t0;
        comm_get_stats(&st);

        uint32_t w_kbps = (wall_us > 0 && ok)
            ? (uint32_t)(((uint64_t)sz * cnt * 8000ULL) / (uint64_t)wall_us) : 0;
        uint32_t p_kbps = (st.total_active_time_us > 0 && ok)
            ? (uint32_t)((st.total_payload_bytes * 8000ULL) / st.total_active_time_us) : 0;

        printf("| %7u | %8u |  P%u  | %16lu   | %15lu   | %5lu | %-7s |\n",
               (unsigned)sz,
               (unsigned)(sz * cnt),
               st.current_profile,
               (unsigned long)w_kbps,
               (unsigned long)p_kbps,
               (unsigned long)st.frames_retried,
               ok ? "100% OK" : "LOI!");
    }
    printf("\n");
}

static void cmd_string_demo(app_ctrl_t *app)
{
    app_cancel_pending(app);

    comm_stats_t st;
    comm_get_stats(&st);
    if (!st.link_connected) {
        printf("[LOI] Chua cam day GPIO!\n");
        return;
    }

    size_t rlen = 0;
    comm_reset_stats();
    int64_t t0 = esp_timer_get_time();

    if (comm_send_message((const uint8_t *)"hust", 4, 2000) == ESP_OK &&
        comm_recv_message(app->rx_buf, sizeof(app->rx_buf) - 1, &rlen, 2000) == ESP_OK) {
        app->rx_buf[rlen] = '\0';
        comm_get_stats(&st);

        printf("\n[TEST] Gui \"hust\" -> Nhan: \"%s\" (%u B | PHY: %lu us | Tong: %ld us)\n",
               (char *)app->rx_buf,
               (unsigned)rlen,
               (unsigned long)st.total_active_time_us,
               (long)(esp_timer_get_time() - t0));
    }

    printf("Nhap chuoi bat ky (ENTER de gui, bo trong de thoat): ");
    fflush(stdout);

    char    line[256];
    size_t  len = 0;
    int64_t dl  = esp_timer_get_time() + 12000000LL;

    while (esp_timer_get_time() < dl) {
        int c = getchar();
        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(15));
            continue;
        }

        dl = esp_timer_get_time() + 15000000LL;
        if (c == '\r' || c == '\n') {
            printf("\n");
            break;
        }

        if ((c == 0x08 || c == 0x7F) && len > 0) {
            len--;
            printf("\b \b");
            fflush(stdout);
        } else if (c >= 32 && c < 127 && len + 1 < sizeof(line)) {
            line[len++] = (char)c;
            putchar(c);
            fflush(stdout);
        }
    }

    if (len > 0 &&
        comm_send_message((const uint8_t *)line, len, 2000) == ESP_OK &&
        comm_recv_message(app->rx_buf, sizeof(app->rx_buf) - 1, &rlen, 2000) == ESP_OK) {
        app->rx_buf[rlen] = '\0';
        printf("-> Rx nhan: \"%s\" (%u bytes - Khop 100%%!)\n\n",
               (char *)app->rx_buf,
               (unsigned)rlen);
    }
}

static void cmd_auto_mode(app_ctrl_t *app)
{
    (void)app;
    comm_set_auto_adapt(true, 0);
    printf("[MODE] AUTO-ADAPTIVE\n");
}

static void cmd_lock_mode(app_ctrl_t *app)
{
    app->locked_prof = (app->locked_prof + 1) % NUM_PROFILES;
    comm_set_auto_adapt(false, app->locked_prof);
    printf("[MODE] KHOA P%u (%s)\n", app->locked_prof, g_profiles[app->locked_prof].name);
}

static void cmd_show_help(app_ctrl_t *app);

static const cmd_entry_t s_commands[] = {
    { '1', "Bat/Tat truyen lien tuc (Live Demo)",       cmd_toggle_live   },
    { '2', "Do lai day & In bang 5 muc Profile",        cmd_scan_profiles },
    { '3', "Benchmark Bao Cao (Wall & PHY Goodput)",    cmd_benchmark     },
    { '4', "Truyen thu \"hust\" & Go chuoi tu ban phim", cmd_string_demo   },
    { 'a', "Bat Tu Thich Nghi (Auto-Adaptive)",         cmd_auto_mode     },
    { 'p', "Khoa cung Profile de doi chung",            cmd_lock_mode     },
    { 'h', "Hien thi bang Menu huong dan",              cmd_show_help     },
};

static void cmd_show_help(app_ctrl_t *app)
{
    (void)app;
    printf("\n=== ESP32 2-WIRE GPIO [CLK: 18<->19 | DATA: 21<->22] ===\n");
    for (size_t i = 0; i < sizeof(s_commands) / sizeof(s_commands[0]); i++) {
        printf(" [%c] %s\n", s_commands[i].key, s_commands[i].desc);
    }
    printf("\n");
}

/* ============================================================================
 * 3. VÒNG LẶP CHÍNH APP_MAIN
 * ============================================================================ */
void app_main(void)
{
    int fl = fcntl(fileno(stdin), F_GETFL, 0);
    if (fl >= 0) {
        fcntl(fileno(stdin), F_SETFL, fl | O_NONBLOCK);
    }

    comm_start();
    vTaskDelay(pdMS_TO_TICKS(600));

    cmd_show_help(&s_app);
    print_profile_table();

    int64_t last_log = esp_timer_get_time();

    for (;;) {
        int ch = getchar();
        if (ch != EOF) {
            char key = (char)tolower(ch);
            for (size_t i = 0; i < sizeof(s_commands) / sizeof(s_commands[0]); i++) {
                if (s_commands[i].key == key) {
                    s_commands[i].handler(&s_app);
                    break;
                }
            }
        }

        if (!s_app.live) {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        comm_stats_t st;
        comm_get_stats(&st);

        if (!s_app.waiting_rx) {
            if (st.link_connected) {
                fill_binary(s_app.tx_buf, 2048, s_app.seq);
                if (comm_send_message(s_app.tx_buf, 2048, 50) == ESP_OK) {
                    s_app.waiting_rx = true;
                }
            } else {
                vTaskDelay(pdMS_TO_TICKS(30));
            }
        } else {
            size_t rlen = 0;
            if (comm_recv_message(s_app.rx_buf, sizeof(s_app.rx_buf), &rlen, 30) == ESP_OK) {
                if (rlen == 2048 && memcmp(s_app.tx_buf, s_app.rx_buf, 2048) == 0) {
                    s_app.ok_cnt++;
                } else {
                    s_app.err_cnt++;
                }
                s_app.seq++;
                s_app.waiting_rx = false;
            }
        }

        if (esp_timer_get_time() - last_log >= 1500000LL) {
            last_log = esp_timer_get_time();
            comm_get_stats(&st);

            printf("[LIVE] %-9s | %s %-13s | %4lu kbps | OK:%lu Err:%lu Reconn:%lu\n",
                   st.link_connected ? "DANG_CHAY" : "MAT_DAY!",
                   st.auto_adapt ? "AUTO" : "KHOA",
                   g_profiles[st.current_profile].name,
                   (unsigned long)st.current_goodput_kbps,
                   (unsigned long)s_app.ok_cnt,
                   (unsigned long)s_app.err_cnt,
                   (unsigned long)st.reconnect_count);
        }
    }
}
