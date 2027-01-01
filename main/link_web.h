/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Servidor Web HTTP + WebSocket (puerto 80)
 * con autenticación en NVS, cascada 0x27 binaria, DX Cluster, 30 apps y gestor SD seguro.
 */
#ifndef LINK_WEB_H
#define LINK_WEB_H

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t link_web_init(void);
esp_err_t link_web_set_password(const char *new_pass);
bool      link_web_check_password(const char *pass);
bool      link_web_is_running(void);

#ifdef __cplusplus
}
#endif

#endif /* LINK_WEB_H */
