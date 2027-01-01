/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Reensamblador CI-V 0x27 0x00 (475 bins) + OmniShack UDP :50010.
 * Formato trama UDP OmniShack (498 B exactos, compatible con EA2OY/OmniShack):
 *   "OMNI" (4) + flags(1) + start_hz(u64 LE) + end_hz(u64 LE) + len(u16 LE=475) + bins[475]
 */
#include "link_scope.h"
#include "link_transport.h"

#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"

static const char *TAG = "LINK_SCOPE";
#define NVS_SCOPE_NS "lincescope"

static link_scope_status_t s_st = {
    .enabled     = false,
    .center_mode = 1,
    .scope_mode  = 0,
    .span_hz     = 25000,
    .ref_x10     = 0,
    .hold        = false,
    .start_hz    = 14049000ULL,
    .end_hz      = 14099000ULL,
    .omni_port   = 50010,
};

static uint8_t  s_bins[LINK_SCOPE_BINS];
static uint16_t s_div_mask = 0;
static uint8_t  s_div_max  = 11;
static uint32_t s_fps_cnt  = 0;
static uint32_t s_fps_t0   = 0;
static uint32_t s_cmd_ms   = 0;
static int      s_udp_sock = -1;
static link_scope_cb_t s_cb = NULL;

static inline uint8_t bcd_u8(uint8_t b)
{
    return (uint8_t)(((b >> 4) & 0x0Fu) * 10u + (b & 0x0Fu));
}

static uint64_t bcd_freq5(const uint8_t *p)
{
    uint64_t hz = 0, mult = 1;
    for (int i = 0; i < 5; i++) {
        hz += (uint64_t)(p[i] & 0x0Fu) * mult; mult *= 10;
        hz += (uint64_t)((p[i] >> 4) & 0x0Fu) * mult; mult *= 10;
    }
    return hz;
}

static void freq_to_bcd5(uint64_t hz, uint8_t b[5])
{
    for (int i = 0; i < 5; i++) {
        uint8_t lo = (uint8_t)(hz % 10ULL); hz /= 10ULL;
        uint8_t hi = (uint8_t)(hz % 10ULL); hz /= 10ULL;
        b[i] = (uint8_t)((hi << 4) | lo);
    }
}

static void scope_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_SCOPE_NS, NVS_READONLY, &h) != ESP_OK) return;
    uint8_t u8 = 0;
    uint16_t u16 = 0;
    size_t slen = sizeof(s_st.omni_ip);
    if (nvs_get_u8(h, "omni_en", &u8) == ESP_OK) s_st.omni_enabled = (u8 != 0);
    if (nvs_get_u16(h, "omni_pt", &u16) == ESP_OK && u16 > 0) s_st.omni_port = u16;
    (void)nvs_get_str(h, "omni_ip", s_st.omni_ip, &slen);
    nvs_close(h);
}

static void scope_nvs_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_SCOPE_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "omni_en", s_st.omni_enabled ? 1 : 0);
    nvs_set_u16(h, "omni_pt", s_st.omni_port);
    nvs_set_str(h, "omni_ip", s_st.omni_ip);
    nvs_commit(h);
    nvs_close(h);
}

static void send_omnishack_udp(void)
{
    if (!s_st.omni_enabled || s_st.omni_ip[0] == '\0') return;
    if (s_udp_sock < 0) {
        s_udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s_udp_sock < 0) return;
    }
    uint8_t pkt[4 + 1 + 8 + 8 + 2 + LINK_SCOPE_BINS]; /* 498 bytes exactos (big-endian como omnishack_rig_bridge.py) */
    pkt[0] = 'O'; pkt[1] = 'M'; pkt[2] = 'N'; pkt[3] = 'I';
    pkt[4] = s_st.center_mode ? 1u : 0u;
    uint64_t s_be = __builtin_bswap64(s_st.start_hz);
    uint64_t e_be = __builtin_bswap64(s_st.end_hz);
    uint16_t blen = htons(LINK_SCOPE_BINS);
    memcpy(pkt + 5,  &s_be, 8);
    memcpy(pkt + 13, &e_be, 8);
    memcpy(pkt + 21, &blen, 2);
    memcpy(pkt + 23, s_bins, LINK_SCOPE_BINS);

    struct sockaddr_in dst = {0};
    dst.sin_family = AF_INET;
    dst.sin_port   = htons(s_st.omni_port);
    if (inet_aton(s_st.omni_ip, &dst.sin_addr) != 0) {
        if (sendto(s_udp_sock, pkt, sizeof(pkt), 0, (struct sockaddr *)&dst, sizeof(dst)) == (ssize_t)sizeof(pkt)) {
            s_st.omni_tx_pkts++;
        }
    }
}

esp_err_t link_scope_init(void)
{
    scope_nvs_load();
    memset(s_bins, 0, sizeof(s_bins));
    s_fps_t0 = (uint32_t)(esp_timer_get_time() / 1000ULL);
    return ESP_OK;
}

void link_scope_register_cb(link_scope_cb_t cb) { s_cb = cb; }

esp_err_t link_scope_set_enabled(bool en)
{
    link_config_t cfg;
    link_get_config(&cfg);
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;

    uint8_t f_on[8]  = { 0xFE, 0xFE, cfg.radio_addr, 0xE0, 0x27, 0x10, 0x01, 0xFD };
    uint8_t f_out[8] = { 0xFE, 0xFE, cfg.radio_addr, 0xE0, 0x27, 0x11, en ? 0x01u : 0x00u, 0xFD };
    uint8_t rsp[16] = {0};
    if (en) {
        (void)link_civ_exchange(f_on, sizeof(f_on), rsp, sizeof(rsp), 250);
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    int r = link_civ_exchange(f_out, sizeof(f_out), rsp, sizeof(rsp), 250);
    link_bus_unlock();

    s_st.enabled     = en;
    s_cmd_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    s_st.last_cmd_ok = (r >= 6 && rsp[4] == 0xFB);
    s_div_mask = 0;
    ESP_LOGI(TAG, "Scope CI-V 0x27 -> %s (r=%d, rsp4=0x%02X)", en ? "ON" : "OFF", r, rsp[4]);
    return ESP_OK;
}

esp_err_t link_scope_set_mode(uint8_t mode)
{
    if (mode > 3) mode = 0;
    link_config_t cfg;
    link_get_config(&cfg);
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;

    uint8_t f[9] = { 0xFE, 0xFE, cfg.radio_addr, 0xE0, 0x27, 0x14, 0x00, mode, 0xFD };
    uint8_t rsp[16] = {0};
    int r = link_civ_exchange(f, sizeof(f), rsp, sizeof(rsp), 250);
    link_bus_unlock();

    bool ok = (r >= 6 && rsp[4] == 0xFB);
    s_st.last_cmd_ok = ok;
    if (ok) {
        s_st.scope_mode  = mode;
        s_st.center_mode = (mode == 0) ? 1u : 0u;
    }
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t link_scope_set_span(uint32_t half_span_hz)
{
    static const uint32_t SPANS[] = { 2500, 5000, 10000, 25000, 50000, 100000, 250000, 500000 };
    uint32_t chosen = 25000;
    uint32_t best_d = 0xFFFFFFFFu;
    for (size_t i = 0; i < sizeof(SPANS) / sizeof(SPANS[0]); i++) {
        uint32_t d = (half_span_hz > SPANS[i]) ? (half_span_hz - SPANS[i]) : (SPANS[i] - half_span_hz);
        if (d < best_d) { best_d = d; chosen = SPANS[i]; }
    }

    link_config_t cfg;
    link_get_config(&cfg);
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;

    uint8_t rsp[16] = {0};
    /* En la IC-7300, el Span (27 15) solo se aplica en modo Center (27 14 00 00); si estaba en Fixed, cambiar primero a Center */
    if (s_st.center_mode == 0) {
        uint8_t fm[9] = { 0xFE, 0xFE, cfg.radio_addr, 0xE0, 0x27, 0x14, 0x00, 0x00, 0xFD };
        int rm = link_civ_exchange(fm, sizeof(fm), rsp, sizeof(rsp), 250);
        if (rm >= 6 && rsp[4] == 0xFB) {
            s_st.scope_mode  = 0;
            s_st.center_mode = 1;
        }
        vTaskDelay(pdMS_TO_TICKS(35));
    }

    uint8_t f[13] = { 0xFE, 0xFE, cfg.radio_addr, 0xE0, 0x27, 0x15, 0x00, 0,0,0,0,0, 0xFD };
    freq_to_bcd5(chosen, f + 7);
    int r = link_civ_exchange(f, sizeof(f), rsp, sizeof(rsp), 250);
    link_bus_unlock();

    bool ok = (r >= 6 && rsp[4] == 0xFB);
    s_st.last_cmd_ok = ok;
    if (ok) s_st.span_hz = chosen;
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t link_scope_set_ref(int16_t ref_x10)
{
    if (ref_x10 > 200)  ref_x10 = 200;
    if (ref_x10 < -200) ref_x10 = -200;
    /* Redondear a pasos de 0,5 dB (5 décimas) */
    int sign_v = (ref_x10 < 0) ? -1 : 1;
    int mag = ((ref_x10 < 0 ? -ref_x10 : ref_x10) + 2) / 5 * 5;
    if (mag > 200) mag = 200;
    int16_t snapped = (int16_t)(sign_v * mag);

    uint8_t sign_b = (snapped < 0) ? 0x01u : 0x00u;
    int db_int = mag / 10;
    int db_dec = mag % 10;
    uint8_t b1 = (uint8_t)(((db_int / 10) << 4) | (db_int % 10));
    uint8_t b2 = (uint8_t)((db_dec & 0x0F) << 4);

    link_config_t cfg;
    link_get_config(&cfg);
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;

    uint8_t f[11] = { 0xFE, 0xFE, cfg.radio_addr, 0xE0, 0x27, 0x19, 0x00, b1, b2, sign_b, 0xFD };
    uint8_t rsp[16] = {0};
    int r = link_civ_exchange(f, sizeof(f), rsp, sizeof(rsp), 250);
    link_bus_unlock();

    bool ok = (r >= 6 && rsp[4] == 0xFB);
    s_st.last_cmd_ok = ok;
    if (ok) s_st.ref_x10 = snapped;
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t link_scope_set_hold(bool hold)
{
    link_config_t cfg;
    link_get_config(&cfg);
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;

    uint8_t f[9] = { 0xFE, 0xFE, cfg.radio_addr, 0xE0, 0x27, 0x17, 0x00, hold ? 0x01u : 0x00u, 0xFD };
    uint8_t rsp[16] = {0};
    int r = link_civ_exchange(f, sizeof(f), rsp, sizeof(rsp), 250);
    link_bus_unlock();

    bool ok = (r >= 6 && rsp[4] == 0xFB);
    s_st.last_cmd_ok = ok;
    if (ok) s_st.hold = hold;
    return ok ? ESP_OK : ESP_FAIL;
}

esp_err_t link_scope_set_omnishack(bool en, const char *ip, uint16_t port)
{
    s_st.omni_enabled = en;
    if (ip && ip[0]) {
        strncpy(s_st.omni_ip, ip, sizeof(s_st.omni_ip) - 1);
        s_st.omni_ip[sizeof(s_st.omni_ip) - 1] = '\0';
    }
    if (port > 0) s_st.omni_port = port;
    scope_nvs_save();
    if (en && !s_st.enabled) {
        (void)link_scope_set_enabled(true);
    }
    return ESP_OK;
}

void link_scope_get_status(link_scope_status_t *out)
{
    if (out) *out = s_st;
}

/* Reensambla tramas FE FE E0/00 94 27 00 <00> <div_num> <div_max> ... FD */
void link_scope_feed_civ_frame(const uint8_t *frame, int len)
{
    if (!frame || len < 11) return;
    const uint8_t *pl = frame + 4;
    int plen = len - 5;
    if (pl[0] != 0x27 || pl[1] != 0x00 || plen < 6) return;
    s_st.rx_frames++;

    uint8_t div_num = bcd_u8(pl[3]);
    uint8_t div_max = bcd_u8(pl[4]);
    if (div_max == 0 || div_max > 15) div_max = 11;

    if (div_num == 1 && plen >= 17) {
        s_st.div1_cnt++;
        s_div_mask = 1u << 1;
        s_div_max  = div_max;
        s_st.scope_mode  = pl[5];
        s_st.center_mode = (pl[5] == 0x00) ? 1u : 0u;
        uint64_t f1 = bcd_freq5(pl + 6);
        uint64_t f2 = bcd_freq5(pl + 11);
        if (s_st.center_mode) {
            s_st.start_hz = (f1 > f2) ? (f1 - f2) : 0ULL;
            s_st.end_hz   = f1 + f2;
            if (f2 >= 1000 && f2 <= 1000000) s_st.span_hz = (uint32_t)f2;
        } else {
            s_st.start_hz = f1;
            s_st.end_hz   = f2;
            if (pl[5] == 0x02 && f2 > f1) {
                uint64_t half = (f2 - f1) / 2ULL;
                if (half >= 1000 && half <= 1000000) s_st.span_hz = (uint32_t)half;
            }
        }
        return;
    }

    if (div_num >= 2 && div_num <= div_max && plen > 5) {
        int wave_len = plen - 5;
        int offset = (int)(div_num - 2) * 50; /* IC-7300: 9x50 + 25 = 475 bins */
        if (offset < LINK_SCOPE_BINS) {
            int copy = wave_len;
            if (offset + copy > LINK_SCOPE_BINS) copy = LINK_SCOPE_BINS - offset;
            memcpy(s_bins + offset, pl + 5, (size_t)copy);
            s_div_mask |= (uint16_t)(1u << div_num);
        }

        if (div_num == div_max) {
            const uint16_t all = (uint16_t)((1u << (div_max + 1)) - 2u);      /* trozos 1..div_max */
            if (s_div_mask != all) { s_st.bad_sweeps++; s_div_mask = 0; return; }
            s_st.sweeps_total++;
            s_fps_cnt++;
            uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
            /* La radio se acuerda de mandarlo aunque la placa se reinicie: si llega, está encendido */
            if (!s_st.enabled && now - s_cmd_ms > 2000u) { s_st.enabled = true; s_st.last_cmd_ok = true; }
            if (now - s_fps_t0 >= 1000u) {
                s_st.fps_x10 = (s_fps_cnt * 10000u) / (now - s_fps_t0);
                s_fps_cnt = 0;
                s_fps_t0  = now;
            }
            send_omnishack_udp();
            if (s_cb) {
                s_cb(s_st.center_mode, s_st.start_hz, s_st.end_hz, s_bins);
            }
            s_div_mask = 0;
        }
    }
}
