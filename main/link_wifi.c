/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — WiFi Multi-Modo (OFF / STA / AP / AP+STA), hasta 6 redes en NVS,
 * Fallback AP automático (LINCE-7300-AP @ 192.168.4.1, WPA2 defecto "12345678"), escáner y CLI TCP :23.
 */
#include "link_wifi.h"
#include "link_cli.h"
#include "link_web.h"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs.h"

#include "lwip/sockets.h"
#include "lwip/netdb.h"

static const char *TAG = "LINK_WIFI";
#define NVS_WIFI_NS "lincewifi"

typedef struct {
    char ssid[33];
    char pass[65];
} saved_net_t;

static link_wifi_status_t s_st = {
    .mode    = LINK_WIFI_MODE_STA,
    .ap_ssid = "LINCE-7300-AP",
    .ap_ip   = "192.168.4.1",
};
static char s_ap_pass[65] = "12345678"; /* WPA2-PSK exige mínimo 8 caracteres */

static saved_net_t s_saved[LINK_WIFI_MAX_SAVED];
static int         s_saved_n = 0;
static int         s_cur_idx = 0;

static link_wifi_scan_item_t s_last_scan[LINK_WIFI_MAX_SCAN];
static int                   s_last_scan_n = 0;

static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif  = NULL;
static SemaphoreHandle_t s_wifi_mux = NULL;
static volatile int s_client_sock = -1;
static bool s_started = false;
static uint32_t s_sta_fail_cnt = 0;

static void wifi_nvs_load(void)
{
    s_saved_n = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_WIFI_NS, NVS_READONLY, &h) != ESP_OK) return;

    uint8_t m = 0;
    if (nvs_get_u8(h, "mode", &m) == ESP_OK && m <= LINK_WIFI_MODE_APSTA) {
        s_st.mode = (link_wifi_mode_t)m;
    }
    size_t alen = sizeof(s_st.ap_ssid);
    (void)nvs_get_str(h, "ap_ssid", s_st.ap_ssid, &alen);
    size_t aplen = sizeof(s_ap_pass);
    (void)nvs_get_str(h, "ap_pass", s_ap_pass, &aplen);

    uint8_t cnt = 0;
    if (nvs_get_u8(h, "n_cnt", &cnt) == ESP_OK && cnt > 0) {
        if (cnt > LINK_WIFI_MAX_SAVED) cnt = LINK_WIFI_MAX_SAVED;
        for (int i = 0; i < cnt; i++) {
            char ks[16], kp[16];
            snprintf(ks, sizeof(ks), "s%d", i);
            snprintf(kp, sizeof(kp), "p%d", i);
            size_t sl = sizeof(s_saved[s_saved_n].ssid);
            size_t pl = sizeof(s_saved[s_saved_n].pass);
            if (nvs_get_str(h, ks, s_saved[s_saved_n].ssid, &sl) == ESP_OK && s_saved[s_saved_n].ssid[0]) {
                if (nvs_get_str(h, kp, s_saved[s_saved_n].pass, &pl) != ESP_OK) s_saved[s_saved_n].pass[0] = '\0';
                s_saved_n++;
            }
        }
    } else {
        /* Migración retrocompatible desde clave única ssid/pass */
        size_t sl = sizeof(s_saved[0].ssid), pl = sizeof(s_saved[0].pass);
        if (nvs_get_str(h, "ssid", s_saved[0].ssid, &sl) == ESP_OK && s_saved[0].ssid[0]) {
            if (nvs_get_str(h, "pass", s_saved[0].pass, &pl) != ESP_OK) s_saved[0].pass[0] = '\0';
            s_saved_n = 1;
        }
    }
    nvs_close(h);

    s_st.saved_count = (uint8_t)s_saved_n;
    s_st.configured  = (s_saved_n > 0);
    if (s_saved_n > 0) {
        strncpy(s_st.ssid, s_saved[0].ssid, sizeof(s_st.ssid) - 1);
    }
}

static void wifi_nvs_save_all(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_WIFI_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "mode", (uint8_t)s_st.mode);
    nvs_set_str(h, "ap_ssid", s_st.ap_ssid);
    nvs_set_str(h, "ap_pass", s_ap_pass);
    nvs_set_u8(h, "n_cnt", (uint8_t)s_saved_n);
    for (int i = 0; i < s_saved_n; i++) {
        char ks[16], kp[16];
        snprintf(ks, sizeof(ks), "s%d", i);
        snprintf(kp, sizeof(kp), "p%d", i);
        nvs_set_str(h, ks, s_saved[i].ssid);
        nvs_set_str(h, kp, s_saved[i].pass);
    }
    if (s_saved_n > 0) {
        nvs_set_str(h, "ssid", s_saved[0].ssid);
        nvs_set_str(h, "pass", s_saved[0].pass);
    } else {
        nvs_erase_key(h, "ssid");
        nvs_erase_key(h, "pass");
    }
    nvs_commit(h);
    nvs_close(h);
    s_st.saved_count = (uint8_t)s_saved_n;
    s_st.configured  = (s_saved_n > 0);
}

static void wifi_configure_ap(void)
{
    wifi_config_t ap_cfg = {0};
    strncpy((char *)ap_cfg.ap.ssid, s_st.ap_ssid, sizeof(ap_cfg.ap.ssid) - 1);
    ap_cfg.ap.ssid_len = (uint8_t)strlen(s_st.ap_ssid);
    ap_cfg.ap.channel = 6;
    ap_cfg.ap.max_connection = 4;
    if (strlen(s_ap_pass) >= 8) {
        strncpy((char *)ap_cfg.ap.password, s_ap_pass, sizeof(ap_cfg.ap.password) - 1);
        ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        ap_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }
    (void)esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
}

static void wifi_apply_sta_idx(int idx)
{
    if (s_saved_n <= 0 || idx < 0 || idx >= s_saved_n) return;
    s_cur_idx = idx;
    strncpy(s_st.ssid, s_saved[idx].ssid, sizeof(s_st.ssid) - 1);
    s_st.ssid[sizeof(s_st.ssid) - 1] = '\0';

    wifi_config_t wcfg = {0};
    strncpy((char *)wcfg.sta.ssid, s_saved[idx].ssid, sizeof(wcfg.sta.ssid) - 1);
    strncpy((char *)wcfg.sta.password, s_saved[idx].pass, sizeof(wcfg.sta.password) - 1);
    wcfg.sta.threshold.authmode = (s_saved[idx].pass[0] != '\0') ? WIFI_AUTH_WPA_WPA2_PSK : WIFI_AUTH_OPEN;
    wcfg.sta.pmf_cfg.capable = true;
    wcfg.sta.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wcfg));
    esp_wifi_disconnect();
    esp_wifi_connect();
    ESP_LOGI(TAG, "Conectando a WiFi [%d/%d] '%s'...", idx + 1, s_saved_n, s_st.ssid);
}

static void wifi_apply_mode_hw(void)
{
    if (s_st.mode == LINK_WIFI_MODE_OFF) {
        s_st.ap_active = false;
        s_st.connected = false;
        (void)esp_wifi_stop();
        return;
    }
    wifi_mode_t wm = WIFI_MODE_APSTA;
    if (s_st.mode == LINK_WIFI_MODE_STA && s_saved_n > 0) wm = WIFI_MODE_STA;
    else if (s_st.mode == LINK_WIFI_MODE_AP || s_saved_n == 0) wm = WIFI_MODE_AP;

    ESP_ERROR_CHECK(esp_wifi_set_mode(wm));
    if (wm == WIFI_MODE_AP || wm == WIFI_MODE_APSTA) {
        wifi_configure_ap();
        s_st.ap_active = true;
    } else {
        s_st.ap_active = false;
    }
    if (!s_started) {
        ESP_ERROR_CHECK(esp_wifi_start());
        (void)esp_wifi_set_ps(WIFI_PS_NONE);
    } else if (wm == WIFI_MODE_STA || wm == WIFI_MODE_APSTA) {
        (void)esp_wifi_set_ps(WIFI_PS_NONE);
        if (s_saved_n > 0) wifi_apply_sta_idx(s_cur_idx % s_saved_n);
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        s_started = true;
        if (s_saved_n > 0 && (s_st.mode == LINK_WIFI_MODE_STA || s_st.mode == LINK_WIFI_MODE_APSTA)) {
            wifi_apply_sta_idx(0);
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_START) {
        s_started = true;
        s_st.ap_active = true;
        ESP_LOGI(TAG, "AP WiFi activo: '%s' @ %s", s_st.ap_ssid, s_st.ap_ip);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_st.connected = false;
        s_st.ip[0] = '\0';
        s_st.rssi = 0;
        if (s_saved_n > 0 && (s_st.mode == LINK_WIFI_MODE_STA || s_st.mode == LINK_WIFI_MODE_APSTA)) {
            s_st.reconnects++;
            s_sta_fail_cnt++;
            /* Si hay varias redes guardadas, rotar tras 3 fallos */
            if (s_saved_n > 1 && (s_sta_fail_cnt % 3) == 0) {
                wifi_apply_sta_idx((s_cur_idx + 1) % s_saved_n);
            } else {
                esp_wifi_connect();
            }
            /* Fallback AP automático si STA puro falla >6 veces seguidas */
            if (s_st.mode == LINK_WIFI_MODE_STA && !s_st.ap_active && s_sta_fail_cnt >= 6) {
                ESP_LOGW(TAG, "STA sin conexion -> activando AP fallback '%s'", s_st.ap_ssid);
                esp_wifi_set_mode(WIFI_MODE_APSTA);
                wifi_configure_ap();
                s_st.ap_active = true;
            }
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        snprintf(s_st.ip, sizeof(s_st.ip), IPSTR, IP2STR(&ev->ip_info.ip));
        snprintf(s_st.gw, sizeof(s_st.gw), IPSTR, IP2STR(&ev->ip_info.gw));
        snprintf(s_st.mask, sizeof(s_st.mask), IPSTR, IP2STR(&ev->ip_info.netmask));
        s_st.connected = true;
        s_sta_fail_cnt = 0;
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            s_st.rssi = ap.rssi;
            s_st.channel = ap.primary;
        }
        ESP_LOGI(TAG, "WiFi conectado a '%s' | IP: %s | RSSI: %d dBm | CLI TCP :%d",
                 s_st.ssid, s_st.ip, s_st.rssi, LINK_TCP_CLI_PORT);
    }
}

/* ---- Servidor TCP CLI (puerto 23) ---- */
static void cli_say(int cs, const char *t) { send(cs, t, strlen(t), 0); }

/* Una línea, sin las negociaciones que mandan los clientes telnet (IAC, 0xFF). false = se ha cerrado o ha caducado. */
typedef struct { uint8_t rx[64]; int n, i, iac; } cli_in_t;
static bool cli_read_line(int cs, cli_in_t *in, char *line, int cap)
{
    int pos = 0;
    for (;;) {
        if (in->i >= in->n) {
            in->n = recv(cs, in->rx, sizeof(in->rx), 0);
            in->i = 0;
            if (in->n <= 0) { in->n = 0; return false; }
        }
        uint8_t c = in->rx[in->i++];
        if (in->iac == 1) { in->iac = (c >= 0xFB && c <= 0xFE) ? 2 : (c == 0xFA ? 3 : 0); continue; }
        if (in->iac == 2) { in->iac = 0; continue; }
        if (in->iac == 3) { if (c == 0xFF) in->iac = 1; continue; }
        if (c == 0xFF) { in->iac = 1; continue; }
        if (c == '\r' || c == '\n') {
            if (pos == 0) continue;
            line[pos] = '\0';
            return true;
        }
        if (c >= 0x20 && c <= 0x7E && pos < cap - 1) line[pos++] = (char)c;
    }
}

/* Pide la clave de LINCE Web antes de nada. Por el cable (UART) no se pide: quien tiene la placa en la mano puede cambiarla. */
static void tcp_cli_serve(int cs)
{
    static cli_in_t in;
    static char line[256];
    memset(&in, 0, sizeof(in));
    struct timeval tv = { .tv_sec = 30 };
    setsockopt(cs, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    cli_say(cs, "\r\n=== LINCE-Link ESP32-S3 CLI TCP (:23) ===\r\nClave de LINCE Web: ");
    bool ok = false;
    for (int k = 0; k < 3 && !ok; k++) {
        if (!cli_read_line(cs, &in, line, sizeof(line))) return;
        ok = link_web_check_password(line);
        memset(line, 0, sizeof(line));
        if (!ok) { vTaskDelay(pdMS_TO_TICKS(1500)); cli_say(cs, k < 2 ? "Clave incorrecta. Otra vez: " : "Clave incorrecta.\r\n"); }
    }
    if (!ok) { ESP_LOGW(TAG, "CLI TCP: tres claves malas, cerrado"); return; }
    tv.tv_sec = 900;                                     /* quince minutos sin escribir: fuera, que solo cabe uno */
    setsockopt(cs, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    s_client_sock = cs;
    cli_say(cs, "\r\nlince> ");
    while (cli_read_line(cs, &in, line, sizeof(line))) {
        if (strcmp(line, "quit") == 0 || strcmp(line, "exit") == 0) break;
        char *out = calloc(1, 4096);
        if (out) {
            link_cli_exec_capture(line, out, 4096);
            if (out[0]) send(cs, out, strlen(out), 0);
            free(out);
        }
        cli_say(cs, "lince> ");
    }
}

static void tcp_cli_task(void *arg)
{
    (void)arg;
    while (1) {
        if (!s_st.connected && !s_st.ap_active) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        int listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
        if (listen_sock < 0) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
        int opt = 1;
        setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
        struct sockaddr_in addr = { .sin_family = AF_INET, .sin_port = htons(LINK_TCP_CLI_PORT), .sin_addr.s_addr = htonl(INADDR_ANY) };
        if (bind(listen_sock, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(listen_sock, 1) != 0) {
            close(listen_sock); vTaskDelay(pdMS_TO_TICKS(2000)); continue;
        }
        while (s_st.connected || s_st.ap_active) {
            struct sockaddr_in cli_addr; socklen_t cli_len = sizeof(cli_addr);
            int cs = accept(listen_sock, (struct sockaddr *)&cli_addr, &cli_len);
            if (cs < 0) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
            tcp_cli_serve(cs);
            s_client_sock = -1;
            close(cs);
        }
        close(listen_sock);
    }
}

esp_err_t link_wifi_init(void)
{
    s_wifi_mux = xSemaphoreCreateMutex();
    wifi_nvs_load();

    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t ev_err = esp_event_loop_create_default();
    if (ev_err != ESP_OK && ev_err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(ev_err);
    s_sta_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif  = esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    wifi_apply_mode_hw();
    xTaskCreatePinnedToCore(tcp_cli_task, "tcp_cli", 4096, NULL, 2, NULL, 0);
    return ESP_OK;
}

esp_err_t link_wifi_save_network(const char *ssid, const char *pass)
{
    if (!ssid || !ssid[0]) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_wifi_mux, portMAX_DELAY);
    int idx = -1;
    for (int i = 0; i < s_saved_n; i++) {
        if (strcmp(s_saved[i].ssid, ssid) == 0) { idx = i; break; }
    }
    if (idx < 0) {
        if (s_saved_n < LINK_WIFI_MAX_SAVED) idx = s_saved_n++;
        else idx = LINK_WIFI_MAX_SAVED - 1;
    }
    strncpy(s_saved[idx].ssid, ssid, sizeof(s_saved[idx].ssid) - 1);
    s_saved[idx].ssid[sizeof(s_saved[idx].ssid) - 1] = '\0';
    strncpy(s_saved[idx].pass, pass ? pass : "", sizeof(s_saved[idx].pass) - 1);
    s_saved[idx].pass[sizeof(s_saved[idx].pass) - 1] = '\0';
    wifi_nvs_save_all();
    if (s_st.mode == LINK_WIFI_MODE_OFF || s_st.mode == LINK_WIFI_MODE_AP) {
        s_st.mode = LINK_WIFI_MODE_STA;
        wifi_nvs_save_all();
    }
    xSemaphoreGive(s_wifi_mux);
    wifi_apply_mode_hw();
    wifi_apply_sta_idx(idx);
    return ESP_OK;
}

esp_err_t link_wifi_connect(const char *ssid, const char *pass)
{
    return link_wifi_save_network(ssid, pass);
}

esp_err_t link_wifi_delete_network(int idx)
{
    xSemaphoreTake(s_wifi_mux, portMAX_DELAY);
    if (idx < 0 || idx >= s_saved_n) { xSemaphoreGive(s_wifi_mux); return ESP_ERR_INVALID_ARG; }
    for (int i = idx; i + 1 < s_saved_n; i++) s_saved[i] = s_saved[i + 1];
    s_saved_n--;
    wifi_nvs_save_all();
    xSemaphoreGive(s_wifi_mux);
    wifi_apply_mode_hw();
    return ESP_OK;
}

esp_err_t link_wifi_set_mode(link_wifi_mode_t mode)
{
    if (mode > LINK_WIFI_MODE_APSTA) return ESP_ERR_INVALID_ARG;
    s_st.mode = mode;
    wifi_nvs_save_all();
    wifi_apply_mode_hw();
    return ESP_OK;
}

esp_err_t link_wifi_set_ap_config(const char *ap_ssid, const char *ap_pass)
{
    if (ap_ssid && ap_ssid[0]) {
        strncpy(s_st.ap_ssid, ap_ssid, sizeof(s_st.ap_ssid) - 1);
        s_st.ap_ssid[sizeof(s_st.ap_ssid) - 1] = '\0';
    }
    if (ap_pass) {
        if (ap_pass[0] != '\0' && strlen(ap_pass) < 8) return ESP_ERR_INVALID_ARG;
        strncpy(s_ap_pass, ap_pass, sizeof(s_ap_pass) - 1);
        s_ap_pass[sizeof(s_ap_pass) - 1] = '\0';
    }
    wifi_nvs_save_all();
    if (s_st.ap_active) wifi_configure_ap();
    return ESP_OK;
}

int link_wifi_get_saved_list(char ssids[LINK_WIFI_MAX_SAVED][33])
{
    xSemaphoreTake(s_wifi_mux, portMAX_DELAY);
    int n = s_saved_n;
    for (int i = 0; i < n; i++) strncpy(ssids[i], s_saved[i].ssid, 33);
    xSemaphoreGive(s_wifi_mux);
    return n;
}

int link_wifi_scan_sync(link_wifi_scan_item_t *out, int max_items)
{
    if (s_st.mode == LINK_WIFI_MODE_OFF) return 0;
    wifi_mode_t wm;
    if (esp_wifi_get_mode(&wm) == ESP_OK && wm == WIFI_MODE_AP) {
        esp_wifi_set_mode(WIFI_MODE_APSTA);
    }
    wifi_scan_config_t sc = { .show_hidden = false };
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) return 0;
    uint16_t num = LINK_WIFI_MAX_SCAN;
    wifi_ap_record_t recs[LINK_WIFI_MAX_SCAN];
    if (esp_wifi_scan_get_ap_records(&num, recs) != ESP_OK) return 0;

    xSemaphoreTake(s_wifi_mux, portMAX_DELAY);
    s_last_scan_n = (num > LINK_WIFI_MAX_SCAN) ? LINK_WIFI_MAX_SCAN : (int)num;
    for (int i = 0; i < s_last_scan_n; i++) {
        strncpy(s_last_scan[i].ssid, (const char *)recs[i].ssid, 32);
        s_last_scan[i].ssid[32] = '\0';
        s_last_scan[i].rssi = recs[i].rssi;
        s_last_scan[i].ch   = recs[i].primary;
        s_last_scan[i].auth = (recs[i].authmode == WIFI_AUTH_OPEN) ? 0 : 1;
    }
    int cp = (out && max_items > 0) ? ((s_last_scan_n < max_items) ? s_last_scan_n : max_items) : 0;
    if (cp > 0) memcpy(out, s_last_scan, (size_t)cp * sizeof(link_wifi_scan_item_t));
    xSemaphoreGive(s_wifi_mux);
    return s_last_scan_n;
}

int link_wifi_get_last_scan(link_wifi_scan_item_t *out, int max_items)
{
    xSemaphoreTake(s_wifi_mux, portMAX_DELAY);
    int cp = (out && max_items > 0) ? ((s_last_scan_n < max_items) ? s_last_scan_n : max_items) : 0;
    if (cp > 0) memcpy(out, s_last_scan, (size_t)cp * sizeof(link_wifi_scan_item_t));
    int n = s_last_scan_n;
    xSemaphoreGive(s_wifi_mux);
    return n;
}

esp_err_t link_wifi_disconnect(void)
{
    s_st.connected = false;
    s_st.ip[0] = '\0';
    return esp_wifi_disconnect();
}

esp_err_t link_wifi_clear(void)
{
    xSemaphoreTake(s_wifi_mux, portMAX_DELAY);
    s_saved_n = 0;
    s_st.ssid[0] = '\0';
    wifi_nvs_save_all();
    xSemaphoreGive(s_wifi_mux);
    wifi_apply_mode_hw();
    return ESP_OK;
}

void link_wifi_get_status(link_wifi_status_t *out) { if (out) *out = s_st; }

void link_wifi_tcp_write(const char *data, int len)
{
    int cs = s_client_sock;
    if (cs >= 0 && data && len > 0) (void)send(cs, data, len, 0);
}

bool link_wifi_tcp_active(void) { return s_client_sock >= 0; }
esp_err_t link_wifi_set_credentials(const char *ssid, const char *pass) { return link_wifi_save_network(ssid, pass); }
void link_wifi_clear_credentials(void) { (void)link_wifi_clear(); }
void link_wifi_scan_print(void)
{
    link_wifi_scan_item_t aps[LINK_WIFI_MAX_SCAN];
    int n = link_wifi_scan_sync(aps, LINK_WIFI_MAX_SCAN);
    for (int i = 0; i < n; i++) {
        link_out_printf("  %2d) %-32s  %4d dBm  ch%2u  %s\r\n", i + 1, aps[i].ssid, aps[i].rssi, aps[i].ch, aps[i].auth ? "WPA" : "OPEN");
    }
}
