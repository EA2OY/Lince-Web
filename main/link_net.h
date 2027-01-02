/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Puente de Internet LINCE-BUS (0x50..0x56) para apps de la IC-7300.
 * Permite a LINCE-7300 acceder a Internet (HTTP/HTTPS, modo Reader texto plano para mini-navegador,
 * y sockets TCP/Telnet) siempre que el ESP32-S3 tenga WiFi con salida real a Internet.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Órdenes LINCE-BUS NET (0x50..0x56) y CFG Gestor ESP32 (0x60..0x66) */
enum {
    LB_ORD_NET_STATUS    = 0x50,
    LB_ORD_NET_HTTP_REQ  = 0x51,
    LB_ORD_NET_HTTP_READ = 0x52,
    LB_ORD_NET_TCP_OPEN  = 0x53,
    LB_ORD_NET_TCP_SEND  = 0x54,
    LB_ORD_NET_TCP_RECV  = 0x55,
    LB_ORD_NET_TCP_CLOSE = 0x56,

    LB_ORD_CFG_SUMMARY   = 0x60,
    LB_ORD_CFG_SCAN_GO   = 0x61,
    LB_ORD_CFG_SCAN_GET  = 0x62,
    LB_ORD_CFG_SAVED_GET = 0x63,
    LB_ORD_CFG_WIFI_SAVE = 0x64,
    LB_ORD_CFG_WIFI_DEL  = 0x65,
    LB_ORD_CFG_SET_OPT   = 0x66,
    LB_ORD_CFG_REMOTE_GET = 0x67,
};

typedef struct {
    bool     enabled;
    bool     internet_ok;
    uint32_t http_reqs;
    uint32_t http_ok;
    uint32_t tcp_opens;
    uint8_t  tcp_active_mask;
    uint32_t rx_bytes;
    uint32_t tx_bytes;
    uint32_t bus_frames;
} link_net_status_t;

esp_err_t link_net_init(void);
void      link_net_get_status(link_net_status_t *out);
bool      link_net_is_internet_ok(void);

/* Llamado por link_transport cuando llega una trama CI-V 0x94 -> 0xE8 cmd=0x7F ord=0x50..0x56 */
int       link_net_prueba(const char *url, int *estado, int *ms);
bool      link_net_handle_bus_frame(const uint8_t *raw_civ, int raw_len);

/* Prueba directa desde API/CLI (verifica DNS + HTTP/HTTPS + Reader) */
int       link_net_http_fetch_sync(const char *url, bool reader_mode, char *out_buf, size_t out_cap, int *out_http_status);

#ifdef __cplusplus
}
#endif
