/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Contrato LINCE-BUS SDR & Radio Mundo (órdenes 0x70..0x7F)
 * según bugs-mejoras/specs/13-encargo-bus-sdr-para-lince-web.md (contrato v1).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    LB_ORD_SDR_STATUS     = 0x70,
    LB_ORD_SDR_TUNE       = 0x71,
    LB_ORD_SDR_OPT        = 0x72,
    LB_ORD_SDR_SPECTRUM   = 0x73,
    LB_ORD_SDR_EVENT      = 0x74,
    LB_ORD_SDR_SWEEP      = 0x75,
    LB_ORD_SDR_SWEEP_READ = 0x76,
    LB_ORD_SDR_DECODER    = 0x77,
    LB_ORD_SDR_AUDIO_PUSH = 0x78,
    LB_ORD_SDR_AUDIO      = 0x79,
    LB_ORD_RADIO_PLAY     = 0x7A,
    LB_ORD_RADIO_STATE    = 0x7B,
    LB_ORD_SDR_FLUJO      = 0x7E,
    LB_ORD_RADIO_FIND     = 0x7C,
    LB_ORD_RADIO_ROW      = 0x7D,
};

esp_err_t link_sdr_bus_init(void);

/* Atiende cualquier trama LINCE-BUS con orden 0x70..0x7F (devuelve true si la consumió). */
bool      link_sdr_bus_handle_frame(uint8_t ord, uint8_t seq, const uint8_t *d, uint8_t dlen);

/* Inserta un evento decodificado con CRC válido en la cola FIFO (últimos 32) para 0x74. */
void      link_sdr_bus_push_event(uint8_t type, int8_t sig_dbm, int8_t snr_qdb,
                                  int16_t err_10hz, const uint8_t *payload, uint8_t len);

/* Sonido de la radio de Internet, mono, a hz muestras por segundo. Espera su sitio; false si gen ya no es g */
bool      link_sdr_bus_pcm(const int16_t *pcm, int n, uint32_t hz, const volatile uint32_t *gen, uint32_t g);

/* Una orden como si viniera de la radio, con la respuesta en r (64 octetos) y no por el cable. Devuelve cuantos */
int       link_sdr_bus_prueba(uint8_t ord, const uint8_t *d, uint8_t n, uint8_t *r);

/* Cuentas para la consola (orden sdr) */
typedef struct { uint32_t tramas, espectros, recortadas, en_cola, fuente_radio; uint8_t calidad, deco; uint16_t sucesos; } link_sdr_bus_cuenta_t;
void      link_sdr_bus_cuenta(link_sdr_bus_cuenta_t *o);

#ifdef __cplusplus
}
#endif
