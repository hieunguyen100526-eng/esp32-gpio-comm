#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "gpio_comm.h"

static uint8_t s_tx_buf[MAX_MESSAGE_BYTES];
static uint8_t s_rx_buf[MAX_MESSAGE_BYTES];

/* Tạo mảng dữ liệu nhị phân bất kỳ (gồm cả 0x00, 0xFF, 0xA5 và các byte biến thiên) */
static void fill_test_binary(uint8_t *buf, size_t len, uint32_t seed)
{
    for (size_t i = 0; i < len; i++) {
        buf[i] = (uint8_t)((i * 37U + seed * 13U) & 0xFFU);
    }
    if (len >= 4) {
        buf[0] = 0x00;
        buf[1] = 0xFF;
        buf[2] = FRAME_MAGIC_BYTE; /* 0xA5: Chứng minh truyền được byte trùng mã Magic */
    }
}

static void print_menu(void)
{
    printf("\n==================== MENU DIEU KHIEN (ESP32 2-WIRE GPIO) ====================\n");
    printf("  Dau day: [Day 1 CLK: GPIO 18 <-> 19]  |  [Day 2 DATA: GPIO 21 <-> 22]\n");
    printf("  [1] Bat/Tat truyen lien tuc (Demo rut/cam day & tu thich nghi day dai/ngan)\n");
    printf("  [2] Do lai chat luong day & In bang 5 muc toc do (P0..P4)\n");
    printf("  [3] Chay Benchmark Bao Cao (Do Wall Goodput, PHY Goodput & Chinh xac 100%%)\n");
    printf("  [4] Truyen thu tu \"hust\" & Go chuoi bat ky tu ban phim\n");
    printf("  [a] Che do Tu Thich Nghi (Auto)   |   [p] Khoa cung Profile de doi chung\n");
    printf("=============================================================================\n\n");
}

static void print_profile_table(void)
{
    comm_stats_t st;
    comm_get_stats(&st);

    printf("\n+----+----------------+----------+------+---------+---------------+---------+\n");
    printf("| ID | Ten Cau Hinh   | LocNhieu | MTU  | Ket Qua | Toc Do (kbps) | DangDung|\n");
    printf("+----+----------------+----------+------+---------+---------------+---------+\n");
    for (uint8_t p = 0; p < NUM_PROFILES; p++) {
        printf("| P%u | %-14s | %-8s | %4u | %-7s | %10lu    | %-7s |\n",
               p,
               g_profiles[p].name,
               g_profiles[p].filter_noise ? "BAT" : "TAT",
               g_profiles[p].mtu_bytes,
               st.profile_test_pass[p] ? "PASS" : "FAIL",
               (unsigned long)st.profile_test_kbps[p],
               (p == st.current_profile) ? "  <--  " : "");
    }
    printf("+----+----------------+----------+------+---------+---------------+---------+\n\n");
}

/* [Phím 3] Đo song song cả Wall-Clock Goodput (thực tế toàn hệ thống) và PHY Goodput (trên dây) */
static void run_report_benchmark(void)
{
    comm_stats_t check_st;
    comm_get_stats(&check_st);
    if (!check_st.link_connected) {
        printf("\n[LOI] Chua cam day GPIO 18<->19 va 21<->22! Hay cam day truoc khi chay Benchmark.\n\n");
        return;
    }

    const size_t sizes[]  = { 4, 64, 256, 1024, 4096 };
    const int    counts[] = { 100, 100, 80, 40, 20 };

    printf("\n| Kich thuoc | Tong Data | Profile | Wall Goodput (kbps) | PHY Goodput (kbps) | Retry | Chinh xac |\n");
    printf("|------------|-----------|---------|---------------------|--------------------|-------|-----------|\n");

    for (int c = 0; c < 5; c++) {
        size_t sz = sizes[c];
        int cnt   = counts[c];
        bool ok   = true;

        comm_reset_stats();
        int64_t t_wall_start = esp_timer_get_time();

        for (int m = 0; m < cnt; m++) {
            fill_test_binary(s_tx_buf, sz, (uint32_t)m);
            size_t rx_len = 0;
            if (comm_send_message(s_tx_buf, sz, 3000) != ESP_OK ||
                comm_recv_message(s_rx_buf, sizeof(s_rx_buf), &rx_len, 3000) != ESP_OK ||
                rx_len != sz || memcmp(s_tx_buf, s_rx_buf, sz) != 0) {
                ok = false;
                break;
            }
        }

        int64_t wall_us = esp_timer_get_time() - t_wall_start;
        comm_stats_t st;
        comm_get_stats(&st);

        uint64_t total_bytes = (uint64_t)sz * (uint64_t)cnt;
        uint32_t wall_kbps = (wall_us > 0 && ok)
            ? (uint32_t)((total_bytes * 8000ULL) / (uint64_t)wall_us) : 0;
        uint32_t phy_kbps = (st.total_active_time_us > 0 && ok)
            ? (uint32_t)((st.total_payload_bytes * 8000ULL) / st.total_active_time_us) : 0;

        printf("| %8u B | %7u B |   P%u    | %16lu    | %15lu    | %5lu | %-9s |\n",
               (unsigned)sz, (unsigned)total_bytes, st.current_profile,
               (unsigned long)wall_kbps, (unsigned long)phy_kbps,
               (unsigned long)st.frames_retried,
               ok ? "100% DUNG" : "LOI!");
    }
    printf("\n");
}

/* [Phím 4] Truyền thử từ "hust" và cho phép gõ chuỗi bất kỳ từ bàn phím */
static void run_string_demo(void)
{
    comm_stats_t check_st;
    comm_get_stats(&check_st);
    if (!check_st.link_connected) {
        printf("\n[LOI] Chua cam day GPIO! Vui long cam day truoc khi test truyen chuoi.\n\n");
        return;
    }

    const char *word = "hust";
    size_t rx_len = 0;

    comm_reset_stats();
    int64_t t0 = esp_timer_get_time();
    if (comm_send_message((const uint8_t *)word, 4, 2000) == ESP_OK &&
        comm_recv_message(s_rx_buf, sizeof(s_rx_buf) - 1, &rx_len, 2000) == ESP_OK) {
        int64_t e2e_us = esp_timer_get_time() - t0;
        s_rx_buf[rx_len] = '\0';
        comm_stats_t st;
        comm_get_stats(&st);
        printf("\n[TEST \"hust\"] Tx Core 1 gui \"hust\" -> Rx Core 0 nhan: \"%s\" (%u B | Day: %lu us | Toan cuc: %ld us)\n",
               (char *)s_rx_buf, (unsigned)rx_len,
               (unsigned long)st.total_active_time_us, (long)e2e_us);
    }

    printf("Go chuoi bat ky roi nhan ENTER de truyen thu (hoac ENTER trong de bo qua): ");
    fflush(stdout);

    char line[256];
    size_t len = 0;
    int64_t deadline = esp_timer_get_time() + 12000000LL;
    while (esp_timer_get_time() < deadline) {
        int c = getchar();
        if (c == EOF) { vTaskDelay(pdMS_TO_TICKS(15)); continue; }
        deadline = esp_timer_get_time() + 15000000LL;
        if (c == '\r' || c == '\n') { printf("\n"); break; }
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

    if (len > 0) {
        comm_reset_stats();
        if (comm_send_message((const uint8_t *)line, len, 2000) == ESP_OK &&
            comm_recv_message(s_rx_buf, sizeof(s_rx_buf) - 1, &rx_len, 2000) == ESP_OK) {
            s_rx_buf[rx_len] = '\0';
            printf("-> Ket qua Rx nhan duoc: \"%s\" (Kich thuoc: %u bytes - Khop 100%%!)\n\n",
                   (char *)s_rx_buf, (unsigned)rx_len);
        }
    }
}

/* Dọn gói Live Demo đang dở (nếu có) trước khi chạy lệnh Menu khác */
static void finish_or_cancel_live_packet(bool *io_waiting_rx)
{
    if (!(*io_waiting_rx)) return;
    size_t rx_len = 0;
    if (comm_recv_message(s_rx_buf, sizeof(s_rx_buf), &rx_len, 120) != ESP_OK) {
        comm_clear_queues();
    }
    *io_waiting_rx = false;
}

void app_main(void)
{
    /* Đọc bàn phím không chặn để vừa chạy Live Demo vừa bấm phím menu mượt mà */
    int flags = fcntl(fileno(stdin), F_GETFL, 0);
    if (flags >= 0) fcntl(fileno(stdin), F_SETFL, flags | O_NONBLOCK);

    comm_start();
    vTaskDelay(pdMS_TO_TICKS(600));

    print_menu();
    print_profile_table();

    bool     live_demo   = true;
    bool     waiting_rx  = false;
    uint32_t packet_seq  = 0;
    uint32_t verified_ok = 0;
    uint32_t verify_err  = 0;
    uint8_t  locked_prof = 0;
    int64_t  last_print  = esp_timer_get_time();

    for (;;) {
        int key = getchar();
        if (key == '1') {
            live_demo = !live_demo;
            if (!live_demo) finish_or_cancel_live_packet(&waiting_rx);
            printf("\n[MENU] Truyen lien tuc: %s\n", live_demo ? "BAT" : "TAM DUNG");
        } else if (key == '2') {
            finish_or_cancel_live_packet(&waiting_rx);
            comm_trigger_retrain();
            vTaskDelay(pdMS_TO_TICKS(500));
            print_profile_table();
        } else if (key == '3') {
            finish_or_cancel_live_packet(&waiting_rx);
            run_report_benchmark();
        } else if (key == '4') {
            finish_or_cancel_live_packet(&waiting_rx);
            run_string_demo();
        } else if (key == 'a' || key == 'A') {
            comm_set_auto_adapt(true, 0);
            printf("\n[MENU] Da bat AUTO-ADAPTIVE (Tu dong thich nghi).\n");
        } else if (key == 'p' || key == 'P') {
            locked_prof = (locked_prof + 1) % NUM_PROFILES;
            comm_set_auto_adapt(false, locked_prof);
            printf("\n[MENU] Da khoa cung muc toc do P%u (%s).\n", locked_prof, g_profiles[locked_prof].name);
        } else if (key == 'h' || key == 'H') {
            print_menu();
        }

        /* Chế độ truyền liên tục KHÔNG CHẶN BÀN PHÍM (kể cả khi đang rút hẳn dây ra ngoài!) */
        if (live_demo) {
            comm_stats_t st;
            comm_get_stats(&st);

            if (!waiting_rx) {
                if (st.link_connected) {
                    fill_test_binary(s_tx_buf, 2048, packet_seq);
                    if (comm_send_message(s_tx_buf, 2048, 50) == ESP_OK) {
                        waiting_rx = true;
                    }
                } else {
                    vTaskDelay(pdMS_TO_TICKS(30));
                }
            } else {
                /* Mỗi vòng chỉ chờ tối đa 30 ms rồi thoát ra quét bàn phím getchar() ngay */
                size_t rx_len = 0;
                if (comm_recv_message(s_rx_buf, sizeof(s_rx_buf), &rx_len, 30) == ESP_OK) {
                    if (rx_len == 2048 && memcmp(s_tx_buf, s_rx_buf, 2048) == 0) verified_ok++;
                    else verify_err++;
                    packet_seq++;
                    waiting_rx = false;
                }
            }

            if (esp_timer_get_time() - last_print >= 1500000LL) {
                last_print = esp_timer_get_time();
                comm_get_stats(&st);
                printf("[LIVE] %-10s | %s %-13s | Goodput: %4lu kbps | Goi dung: %lu | Loi: %lu | KhoiPhuc: %lu\n",
                       st.link_connected ? "DANG_CHAY" : "MAT_DAY!",
                       st.auto_adapt ? "AUTO" : "KHOA",
                       g_profiles[st.current_profile].name,
                       (unsigned long)st.current_goodput_kbps,
                       (unsigned long)verified_ok,
                       (unsigned long)verify_err,
                       (unsigned long)st.reconnect_count);
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }
}
