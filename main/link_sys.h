/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link — Lo que cuida de la propia placa: registro de fallos, nombre en la red, actualizar por WiFi, árbol USB,
 * copia de ajustes y certificado HTTPS. */
#ifndef LINK_SYS_H
#define LINK_SYS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "cJSON.h"

void      link_sys_early(void);                 /* lo primero en app_main: guarda lo que se escribió antes de reiniciar */
esp_err_t link_sys_start(void);                 /* lince.local y vigilancia de la versión nueva */
cJSON    *link_sys_log_json(void);
cJSON    *link_sys_usb_json(void);
cJSON    *link_sys_backup_json(void);
int       link_sys_restore_json(const cJSON *j, char *err, size_t cap);      /* cuántos ajustes ha puesto; -1 = mal */

/* Actualizar: begin, write..., end. El error, en texto para la web */
const char *link_sys_ota_begin(size_t total);
const char *link_sys_ota_write(const void *d, size_t n);
const char *link_sys_ota_end(void);
void        link_sys_ota_abort(void);

/* Certificado propio de esta placa (se hace una vez y se queda en NVS). DER. */
esp_err_t link_sys_cert(const uint8_t **crt, size_t *crt_len, const uint8_t **key, size_t *key_len);
#endif
