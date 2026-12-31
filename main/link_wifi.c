/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — WiFi STA (credenciales guardadas únicamente en NVS)
 * + Servidor TCP CLI (puerto 23) para auditar el ESP32 y la IC-7300 por red.
 */
#include "link_wifi.h"
#include "link_cli.h"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs.h"

#include "lwip/sockets.h"
#include "lwip/netdb.h"

static const char *TAG = "LINK_WIFI";
#define NVS_WIFI_NS "lincewifi"

static link_wifi_status_t s_st = {0};
static char s_pass[65] = {0};
static esp_netif_t *s_sta_netif = NULL;
static volatile int s_client_sock = -1;
static bool s_started = false;

static void wifi_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_WIFI_NS, NVS_READONLY, &h) != ESP_OK) return;
    size_t slen = sizeof(s_st.ssid);
    size_t plen = sizeof(s_pass);
    if (nvs_get_str(h, "ssid", s_st.ssid, &slen) == ESP_OK && s_st.ssid[0] != '\0') {
        s_st.configured = true;
        if (nvs_get_str(h, "pass", s_pass, &plen) != ESP_OK) {
            s_pass[0] = '\0';
        }
    }
    nvs_close(h);
}

static void wifi_nvs_save(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open(NVS_WIFI_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, "ssid", ssid ? ssid : "");
    nvs_set_str(h, "pass", pass ? pass : "");
    nvs_commit(h);
    nvs_close(h);
}

static void wifi_apply_and_connect(void)
{
    if (!s_st.configured || s_st.ssid[0] == '\0') return;
    wifi_config_t wcfg = {0};
    strncpy((char *)wcfg.sta.ssid, s_st.ssid, sizeof(wcfg.sta.ssid) - 1);
    strncpy((char *)wcfg.sta.password, s_pass, sizeof(wcfg.sta.password) - 1);
    wcfg.sta.threshold.authmode = (s_pass[0] != '\0') ? WIFI_AUTH_WPA_WPA2_PSK : WIFI_AUTH_OPEN;
    wcfg.sta.pmf_cfg.capable = true;
    wcfg.sta.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wcfg));
    esp_wifi_disconnect();
    esp_wifi_connect();
    ESP_LOGI(TAG, "Conectando a WiFi '%s'...", s_st.ssid);
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        s_started = true;
        if (s_st.configured) {
            wifi_apply_and_connect();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_st.connected = false;
        s_st.ip[0] = '\0';
        s_st.rssi = 0;
        if (s_st.configured) {
            s_st.reconnects++;
            esp_wifi_connect();
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        snprintf(s_st.ip, sizeof(s_st.ip), IPSTR, IP2STR(&ev->ip_info.ip));
        snprintf(s_st.gw, sizeof(s_st.gw), IPSTR, IP2STR(&ev->ip_info.gw));
        snprintf(s_st.mask, sizeof(s_st.mask), IPSTR, IP2STR(&ev->ip_info.netmask));
        s_st.connected = true;
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            s_st.rssi = ap.rssi;
            s_st.channel = ap.primary;
        }
        ESP_LOGI(TAG, "WiFi conectado a '%s' | IP: %s | RSSI: %d dBm | CLI TCP puerto %d",
                 s_st.ssid, s_st.ip, s_st.rssi, LINK_TCP_CLI_PORT);
    }
}

/* ---- Servidor TCP CLI (puerto 23) ---- */
static void tcp_cli_task(void *arg)
{
    (void)arg;
    while (1) {
        if (!s_st.connected) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        int listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
        if (listen_sock < 0) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        int opt = 1;
        setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        struct sockaddr_in addr = {0};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(LINK_TCP_CLI_PORT);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);

        if (bind(listen_sock, (struct sockaddr *)&addr, sizeof(addr)) != 0 ||
            listen(listen_sock, 1) != 0) {
            close(listen_sock);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        ESP_LOGI(TAG, "Servidor CLI TCP escuchando en %s:%d", s_st.ip, LINK_TCP_CLI_PORT);

        while (s_st.connected) {
            struct sockaddr_in peer;
            socklen_t plen = sizeof(peer);
            int csock = accept(listen_sock, (struct sockaddr *)&peer, &plen);
            if (csock < 0) {
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
            struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
            setsockopt(csock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

            snprintf(s_st.tcp_peer, sizeof(s_st.tcp_peer), "%s", inet_ntoa(peer.sin_addr));
            s_client_sock = csock;
            s_st.tcp_client_active = true;
            ESP_LOGI(TAG, "Cliente CLI TCP conectado desde %s", s_st.tcp_peer);

            const char *banner = "\r\n=== LINCE-Link ESP32-S3 CLI WiFi (Fase 1 Auditoria) ===\r\n"
                                 "Escribe 'help' para comandos o 'quit' para cerrar sesion.\r\nlince> ";
            send(csock, banner, strlen(banner), 0);

            char line[256];
            int pos = 0;
            uint8_t prev = 0;
            int iac_skip = 0;

            while (s_st.connected) {
                uint8_t rx[64];
                int r = recv(csock, rx, sizeof(rx), 0);
                if (r == 0) break;
                if (r < 0) {
                    if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
                    break;
                }
                bool close_req = false;
                for (int i = 0; i < r; i++) {
                    uint8_t ch = rx[i];
                    /* Saltar negociaciones Telnet IAC (0xFF xx yy) */
                    if (iac_skip > 0) { iac_skip--; continue; }
                    if (ch == 0xFF) { iac_skip = 2; continue; }

                    if (ch == '\n' && prev == '\r') { prev = ch; continue; }
                    prev = ch;

                    if (ch == '\r' || ch == '\n') {
                        line[pos] = '\0';
                        if (strcmp(line, "quit") == 0 || strcmp(line, "exit") == 0) {
                            const char *bye = "Cerrando sesion CLI WiFi.\r\n";
                            send(csock, bye, strlen(bye), 0);
                            close_req = true;
                            break;
                        }
                        if (pos > 0) {
                            link_cli_exec_remote(line);
                        }
                        pos = 0;
                        const char *pr = "lince> ";
                        send(csock, pr, strlen(pr), 0);
                    } else if (ch == 0x08 || ch == 0x7F) {
                        if (pos > 0) pos--;
                    } else if (ch >= 0x20 && ch < 0x7F && pos < (int)sizeof(line) - 1) {
                        line[pos++] = (char)ch;
                    }
                }
                if (close_req) break;
            }

            s_st.tcp_client_active = false;
            s_client_sock = -1;
            s_st.tcp_peer[0] = '\0';
            close(csock);
            ESP_LOGI(TAG, "Cliente CLI TCP desconectado");
        }
        close(listen_sock);
    }
}

esp_err_t link_wifi_init(void)
{
    wifi_nvs_load();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta_netif = esp_netif_create_default_wifi_sta();
    if (s_sta_netif) {
        esp_netif_set_hostname(s_sta_netif, "lince7300");
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    xTaskCreatePinnedToCore(tcp_cli_task, "lince_tcp_cli", 6144, NULL, 5, NULL, 0);
    return ESP_OK;
}

esp_err_t link_wifi_set_credentials(const char *ssid, const char *pass)
{
    if (!ssid || !ssid[0]) return ESP_ERR_INVALID_ARG;
    strncpy(s_st.ssid, ssid, sizeof(s_st.ssid) - 1);
    s_st.ssid[sizeof(s_st.ssid) - 1] = '\0';
    strncpy(s_pass, pass ? pass : "", sizeof(s_pass) - 1);
    s_pass[sizeof(s_pass) - 1] = '\0';
    s_st.configured = true;
    s_st.connected = false;
    s_st.ip[0] = '\0';
    wifi_nvs_save(s_st.ssid, s_pass);
    if (s_started) {
        wifi_apply_and_connect();
    }
    return ESP_OK;
}

esp_err_t link_wifi_clear_credentials(void)
{
    s_st.configured = false;
    s_st.connected = false;
    s_st.ssid[0] = '\0';
    s_pass[0] = '\0';
    s_st.ip[0] = '\0';
    wifi_nvs_save("", "");
    esp_wifi_disconnect();
    return ESP_OK;
}

void link_wifi_get_status(link_wifi_status_t *out)
{
    if (!out) return;
    if (s_st.connected) {
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            s_st.rssi = ap.rssi;
            s_st.channel = ap.primary;
        }
    }
    *out = s_st;
}

void link_wifi_scan_print(void)
{
    wifi_scan_config_t sc = { .show_hidden = false };
    esp_err_t err = esp_wifi_scan_start(&sc, true);
    if (err != ESP_OK) {
        link_out_printf("Error escaneando WiFi: %s\n", esp_err_to_name(err));
        return;
    }
    uint16_t count = 0;
    esp_wifi_scan_get_ap_num(&count);
    if (count > 20) count = 20;
    wifi_ap_record_t *aps = calloc(count ? count : 1, sizeof(wifi_ap_record_t));
    if (!aps) return;
    esp_wifi_scan_get_ap_records(&count, aps);
    link_out_printf("Redes WiFi encontradas (%u):\n", count);
    for (uint16_t i = 0; i < count; i++) {
        link_out_printf("  ch=%2u  RSSI=%4d dBm  %s\n", aps[i].primary, aps[i].rssi, (const char *)aps[i].ssid);
    }
    free(aps);
}

void link_wifi_tcp_write(const char *data, size_t len)
{
    int sock = s_client_sock;
    if (sock >= 0 && data && len > 0) {
        send(sock, data, len, 0);
    }
}

bool link_wifi_tcp_active(void)
{
    return s_client_sock >= 0;
}
