/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Cliente Multi-Nodo Telnet DX Cluster nativo (DXFUN / URE / VE7CC / RBN / NC7J / Custom)
 * con buffer circular en PSRAM y configuración persistente en NVS.
 */
#ifndef LINK_CLUSTER_H
#define LINK_CLUSTER_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_CLUSTER_MAX_SPOTS  160
#define LINK_CLUSTER_NUM_NODES  6

/* Bits de máscara de nodos Telnet */
#define DXC_BIT_DXFUN   (1u << 0)  /* dxfun.com:8000 */
#define DXC_BIT_URE     (1u << 1)  /* ea4ure.com:7300 */
#define DXC_BIT_VE7CC   (1u << 2)  /* dxc.ve7cc.net:23 */
#define DXC_BIT_RBN     (1u << 3)  /* telnet.reversebeacon.net:7000 */
#define DXC_BIT_NC7J    (1u << 4)  /* dxc.nc7j.com:7373 */
#define DXC_BIT_CUSTOM  (1u << 5)  /* host:port personalizado */

typedef struct {
    uint32_t id;
    uint32_t ts_s;        /* uptime s cuando llegó */
    uint64_t freq_hz;
    char     src[10];     /* DXFUN, URE, VE7CC, RBN, NC7J, CUSTOM */
    char     dx_call[20];
    char     spotter[20];
    char     mode[8];     /* SSB, CW, FT8, RTTY, JS8, DIGI, AM, FM */
    char     band[8];     /* 160m..6m */
    char     utc[6];      /* HHMMZ */
    char     comment[48];
} link_spot_t;

typedef struct {
    bool     enabled;     /* true si al menos 1 nodo está activo en nodes_mask */
    bool     connected;   /* true si al menos 1 nodo está conectado en conn_mask */
    uint8_t  nodes_mask;  /* bitmask DXC_BIT_* habilitados */
    uint8_t  conn_mask;   /* bitmask DXC_BIT_* conectados actualmente */
    char     host[64];    /* host personalizado (DXC_BIT_CUSTOM) */
    uint16_t port;        /* puerto personalizado */
    char     callsign[16];
    uint32_t spots_total;
    uint32_t spots_stored;
} link_cluster_status_t;

esp_err_t link_cluster_init(void);
esp_err_t link_cluster_set_config(bool enabled, const char *host, uint16_t port, const char *callsign);
esp_err_t link_cluster_set_nodes(uint8_t nodes_mask, const char *custom_host, uint16_t custom_port, const char *callsign);
void      link_cluster_get_status(link_cluster_status_t *out);

/* Serializa hasta max_spots más recientes en formato JSON array [...] dentro de buf */
size_t    link_cluster_format_json(char *buf, size_t cap, int max_spots);

#ifdef __cplusplus
}
#endif

#endif /* LINK_CLUSTER_H */
