/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — WiFi Multi-Modo (OFF / STA / AP / AP+STA), hasta 6 redes en NVS,
 * escáner WiFi, Fallback AP automático (LINCE-7300-AP @ 192.168.4.1) y servidor TCP CLI (:23).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_TCP_CLI_PORT     23
#define LINK_WIFI_MAX_SAVED   6
#define LINK_WIFI_MAX_SCAN    16

typedef enum {
    LINK_WIFI_MODE_OFF    = 0,
    LINK_WIFI_MODE_STA    = 1,
    LINK_WIFI_MODE_AP     = 2,
    LINK_WIFI_MODE_APSTA  = 3,
} link_wifi_mode_t;

typedef struct {
    char   ssid[33];
    int8_t rssi;
    uint8_t ch;
    uint8_t auth; /* 0=open, >0=WPA/WPA2/WPA3 */
} link_wifi_scan_item_t;

typedef struct {
    bool             configured;
    bool             connected;
    bool             ap_active;
    link_wifi_mode_t mode;
    char             ssid[33];
    char             ip[20];
    char             gw[20];
    char             mask[20];
    char             ap_ssid[33];
    char             ap_ip[20];
    int8_t           rssi;
    uint8_t          channel;
    uint32_t         reconnects;
    uint8_t          saved_count;
    bool             tcp_client_active;
    char             tcp_peer[24];
} link_wifi_status_t;

esp_err_t link_wifi_init(void);
esp_err_t link_wifi_connect(const char *ssid, const char *pass);
esp_err_t link_wifi_disconnect(void);
esp_err_t link_wifi_clear(void);
void      link_wifi_get_status(link_wifi_status_t *out);

/* Multi-modo, AP y lista de hasta 6 redes en NVS */
esp_err_t link_wifi_set_mode(link_wifi_mode_t mode);
esp_err_t link_wifi_set_ap_config(const char *ap_ssid, const char *ap_pass);
int       link_wifi_get_saved_list(char ssids[LINK_WIFI_MAX_SAVED][33]);
esp_err_t link_wifi_save_network(const char *ssid, const char *pass);
esp_err_t link_wifi_delete_network(int idx);

/* Escáner WiFi */
int       link_wifi_scan_sync(link_wifi_scan_item_t *out, int max_items);
int       link_wifi_get_last_scan(link_wifi_scan_item_t *out, int max_items);

/* Envía texto al cliente TCP CLI si hay uno conectado */
void      link_wifi_tcp_write(const char *data, int len);
bool      link_wifi_tcp_active(void);
void      link_wifi_scan_print(void);
esp_err_t link_wifi_set_credentials(const char *ssid, const char *pass);
void      link_wifi_clear_credentials(void);

#ifdef __cplusplus
}
#endif
