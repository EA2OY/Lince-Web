/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Consola CLI completa de depuración y auditoría
 * accesible simultáneamente por USB-UART (COM) y por WiFi TCP (puerto 23).
 */
#ifndef LINK_CLI_H
#define LINK_CLI_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>

void link_cli_start(void);
void link_cli_exec_remote(char *line);
void link_cli_exec_capture(char *line, char *out_buf, size_t out_cap);
void link_out_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#ifdef __cplusplus
}
#endif

#endif /* LINK_CLI_H */
