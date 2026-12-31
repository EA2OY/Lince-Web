/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Soporte Universal USB-Ethernet Multi-Chip sobre CherryUSB Host + esp_netif.
 * Soporta simultáneamente:
 *   - ASIX AX88179 / AX88178A (0B95:1790, 0B95:178A) — driver nativo integrado
 *   - ASIX AX88772 / AX88772B (0B95:7720, 0B95:772B) — CherryUSB
 *   - Realtek RTL8152 / RTL8153 — CherryUSB
 *   - USB CDC-ECM / CDC-NCM / RNDIS — CherryUSB
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     connected;
    bool     link_up;
    char     driver[24];
    uint16_t vid;
    uint16_t pid;
    uint8_t  mac[6];
    char     ip[20];
    uint32_t rx_pkts;
    uint32_t tx_pkts;
} link_eth_status_t;

esp_err_t link_eth_init(void);
void      link_eth_get_status(link_eth_status_t *out);

#ifdef __cplusplus
}
#endif
