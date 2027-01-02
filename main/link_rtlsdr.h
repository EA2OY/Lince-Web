/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Driver USB Host para RTL-SDR V3 (RTL2832U + R820T2 + TCXO + Bias-T + HF Direct Sampling)
 * + Servidor estándar rtl_tcp (TCP :1234) compatible con SDR++, SDRangel, SDR#, GQRX y LINCE-Web.
 *
 * Diseñado para convivir con la IC-7300 (CP2102 + PCM2901) en el bus USB 1.1 Full-Speed del ESP32-S3:
 *  - Tasa recomendada: 250 kSPS (500 KB/s I/Q 8-bit) o 300 kSPS máx.
 *  - 0 tráfico USB Bulk IN cuando no hay cliente activo (reposo limpio).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_RTL_TCP_PORT       1234
#define LINK_RTL_DEFAULT_FREQ   144800000UL  /* 144.800 MHz APRS 2m */
#define LINK_RTL_DEFAULT_RATE   250000UL     /* 250 kSPS (500 KB/s, seguro en USB 1.1 FS) */

typedef enum {
    SDR_DEMOD_NFM = 0,
    SDR_DEMOD_WFM = 1,
    SDR_DEMOD_AM  = 2,
    SDR_DEMOD_USB = 3,
    SDR_DEMOD_LSB = 4,
    SDR_DEMOD_RAW = 5,
} link_rtlsdr_demod_t;

typedef struct {
    bool     connected;
    bool     streaming;
    bool     tuner_r820t;
    bool     bias_t;
    uint8_t  direct_sampling; /* 0=off, 1=I-ADC, 2=Q-ADC (RTL-SDR Blog V3 HF) */
    uint8_t  demod;           /* link_rtlsdr_demod_t */
    uint16_t vid;
    uint16_t pid;
    uint32_t freq_hz;
    uint32_t sample_rate;
    int32_t  gain_tenth_db;   /* -1 = AGC auto */
    int32_t  ppm;
    uint32_t rx_kbps;
    uint32_t rx_bytes;
    uint32_t drops;
    bool     tcp_client;
} link_rtlsdr_status_t;

typedef void (*link_rtlsdr_ws_cb_t)(const uint8_t *pkt, size_t len);

esp_err_t link_rtlsdr_init(void);
void      link_rtlsdr_get_status(link_rtlsdr_status_t *out);
void      link_rtlsdr_set_ws_callback(link_rtlsdr_ws_cb_t cb);
void      link_rtlsdr_set_ws_clients(int count);

/* Control directo (API web / CLI / rtl_tcp / LINCE-BUS) */
esp_err_t link_rtlsdr_set_freq(uint32_t hz);
esp_err_t link_rtlsdr_set_sample_rate(uint32_t sps);
esp_err_t link_rtlsdr_set_bias_t(bool on);
esp_err_t link_rtlsdr_set_direct_sampling(uint8_t mode);
esp_err_t link_rtlsdr_set_gain(int32_t tenth_db);
esp_err_t link_rtlsdr_set_demod(uint8_t demod);

#ifdef __cplusplus
}
#endif
