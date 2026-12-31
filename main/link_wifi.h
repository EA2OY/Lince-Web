/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — WiFi STA (credenciales en NVS) + Servidor CLI TCP (puerto 23).
 */
#ifndef LINK_WIFI_H
#define LINK_WIFI_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_TCP_CLI_PORT 23

typedef struct {
    bool     configured;
    bool     connected;
    char     ssid[33];
    char     ip[20];
    char     gw[20];
    char     mask[20];
    int8_t   rssi;
    uint8_t  channel;
    uint32_t reconnects;
    bool     tcp_client_active;
    char     tcp_peer[24];
} link_wifi_status_t;

esp_err_t link_wifi_init(void);
esp_err_t link_wifi_set_credentials(const char *ssid, const char *pass);
esp_err_t link_wifi_clear_credentials(void);
void      link_wifi_get_status(link_wifi_status_t *out);
void      link_wifi_scan_print(void);

/* Envía texto al cliente TCP CLI si hay uno activo (usado por link_out_printf) */
void      link_wifi_tcp_write(const char *data, size_t len);
bool      link_wifi_tcp_active(void);

#ifdef __cplusplus
}
#endif

#endif /* LINK_WIFI_H */
