/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Receptor de cascada CI-V 0x27 (475 bins en 11 tramas)
 * + Emisor nativo OmniShack Rig Bridge UDP :50010 (trama OMNI de 498 bytes).
 */
#ifndef LINK_SCOPE_H
#define LINK_SCOPE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_SCOPE_BINS 475

typedef struct {
    bool     enabled;          /* Scope 27 10/11 activo en la IC-7300 */
    bool     last_cmd_ok;      /* Último comando 27 xx respondió FB (OK) */
    uint8_t  center_mode;      /* 1 = Center, 0 = Fixed/Scroll */
    uint8_t  scope_mode;       /* 0=Center, 1=Fixed, 2=Scroll-C, 3=Scroll-F */
    uint32_t span_hz;          /* Semispan en Hz (2500..500000) en modo Center */
    int16_t  ref_x10;          /* Ref level en décimas de dB (-200..+200 -> -20.0..+20.0 dB) */
    bool     hold;             /* 27 17 Hold activo */
    uint64_t start_hz;
    uint64_t end_hz;
    uint32_t rx_frames;        /* Tramas CI-V 27 00 recibidas */
    uint32_t div1_cnt;         /* Cabeceras div=1 recibidas */
    uint32_t sweeps_total;
    uint32_t bad_sweeps;      /* tiradas por incompletas */
    uint32_t fps_x10;
    bool     omni_enabled;
    char     omni_ip[20];
    uint16_t omni_port;
    uint32_t omni_tx_pkts;
} link_scope_status_t;

typedef void (*link_scope_cb_t)(uint8_t center_mode, uint64_t start_hz, uint64_t end_hz,
                                const uint8_t bins[LINK_SCOPE_BINS]);

esp_err_t link_scope_init(void);
void      link_scope_register_cb(link_scope_cb_t cb);
esp_err_t link_scope_set_enabled(bool en);
esp_err_t link_scope_set_mode(uint8_t mode);
esp_err_t link_scope_set_span(uint32_t half_span_hz);
esp_err_t link_scope_set_ref(int16_t ref_x10);
esp_err_t link_scope_set_hold(bool hold);
esp_err_t link_scope_set_omnishack(bool en, const char *ip, uint16_t port);
void      link_scope_get_status(link_scope_status_t *out);

/* Llamado por link_transport al recibir una trama CI-V 0x27 0x00 completa */
void      link_scope_feed_civ_frame(const uint8_t *frame, int len);

#ifdef __cplusplus
}
#endif

#endif /* LINK_SCOPE_H */
