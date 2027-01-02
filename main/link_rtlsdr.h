/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Driver USB Host para RTL-SDR V3 (RTL2832U + R820T2 + TCXO + Bias-T + HF Direct Sampling)
 * + Servidor estándar rtl_tcp (TCP :1234) compatible con SDR++, SDRangel, SDR#, GQRX y LINCE-Web.
 *
 * Diseñado para convivir con la IC-7300 (CP2102 + PCM2901) en el bus USB 1.1 Full-Speed del ESP32-S3:
 *  - Tasa recomendada: 250 kSPS (500 KB/s I/Q 8-bit) o 300 kSPS máx.
 *  - Doble URB Bulk IN ping-pong en ISR (0 huecos entre tramas USB -> audio FM cristalino).
 *  - 0 tráfico USB Bulk IN cuando no hay cliente activo (reposo limpio).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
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
    bool     wfm_stereo;
    uint8_t  direct_sampling; /* 0=off, 1=I-ADC, 2=Q-ADC (RTL-SDR Blog V3 HF) */
    uint8_t  demod;           /* link_rtlsdr_demod_t */
    uint8_t  wfm_pilot_lvl;   /* 0..100 nivel piloto 19 kHz FM estéreo */
    uint16_t vid;
    uint16_t pid;
    uint32_t freq_hz;         /* frecuencia nominal pedida por el usuario */
    uint32_t tuned_hz;        /* frecuencia efectiva aplicada con PPM + offset_hz */
    uint32_t sample_rate;
    uint32_t bw_hz;           /* ancho de filtro DSP seleccionado */
    uint16_t audio_rate_hz;   /* tasa real PCM16 enviada en 'SAUD' (ej. 16000 Hz) */
    int32_t  gain_tenth_db;   /* -1 = AGC auto */
    int32_t  ppm;             /* corrección cristal TCXO en ppm (-150..+150) */
    int32_t  offset_hz;       /* offset fino o transverter/upconverter en Hz */
    uint32_t rx_kbps;
    uint32_t rx_bytes;
    uint32_t drops;
    uint8_t  dsp_pct;         /* cuanto del tiempo se va en las cuentas */
    uint32_t dsp_max_us;      /* el bloque que mas ha tardado */
    bool     tcp_client;
} link_rtlsdr_status_t;

typedef void (*link_rtlsdr_ws_cb_t)(const uint8_t *pkt, size_t len);
typedef void (*link_rtlsdr_pcm_cb_t)(const int16_t *pcm, int count);
typedef void (*link_rtlsdr_rds_cb_t)(uint16_t pi, uint8_t pty, const char ps[8], const char *rt);

esp_err_t link_rtlsdr_init(void);
void      link_rtlsdr_get_status(link_rtlsdr_status_t *out);
void      link_rtlsdr_set_ws_callback(link_rtlsdr_ws_cb_t cb);
void      link_rtlsdr_set_ws_clients(int count);
bool      link_rtlsdr_has_web_client(void);

/* Hooks para puente LINCE-BUS SDR (0x70..0x79) */
void      link_rtlsdr_touch_bus_active(void);
void      link_rtlsdr_barrido(bool on);      /* midiendo a saltos: una medida limpia por cada frecuencia */
/* El espectro seguido, para la radio: 30 por segundo, con aumento 0 a 3 (1, 2, 4 y 8 veces). false si no hay uno nuevo desde *cual */
void link_rtlsdr_seguido(bool on, uint8_t aumento);
bool link_rtlsdr_seguido_lee(uint32_t *cual, float out_db[256], float *ruido, uint32_t *hz, uint8_t *aumento);
bool      link_rtlsdr_barrido_mide(uint32_t hz, float out_db[256], float *ruido);      /* true cuando la medida de hz ya esta */
bool      link_rtlsdr_bus_active(void);      /* la radio lo ha usado en los ultimos 5 s */
void      link_rtlsdr_set_bus_pcm_callback(link_rtlsdr_pcm_cb_t cb);
void      link_rtlsdr_set_rds_callback(link_rtlsdr_rds_cb_t cb);
typedef void (*link_rtlsdr_iq_cb_t)(const uint8_t *iq, size_t pares);
void      link_rtlsdr_set_iq_callback(link_rtlsdr_iq_cb_t cb, bool sin_audio); /* las muestras crudas, para los descodificadores; sin_audio: no gastar en el sonido si no hay web */
int8_t    link_rtlsdr_channel_db(void); /* lo mas fuerte dentro del filtro, dB */
void      link_rtlsdr_get_fft_snapshot(float out_db[256], int8_t *out_sig_db, int8_t *out_noise_db);
esp_err_t link_rtlsdr_set_deemph(uint8_t us); /* 0, 50 o 75 us */

/* Control directo (API web / CLI / rtl_tcp / LINCE-BUS) */
esp_err_t link_rtlsdr_set_freq(uint32_t hz);
esp_err_t link_rtlsdr_set_sample_rate(uint32_t sps);
esp_err_t link_rtlsdr_set_bias_t(bool on);
esp_err_t link_rtlsdr_set_direct_sampling(uint8_t mode);
esp_err_t link_rtlsdr_set_gain(int32_t tenth_db);
esp_err_t link_rtlsdr_set_demod(uint8_t demod);
esp_err_t link_rtlsdr_set_bw(uint32_t bw_hz);
esp_err_t link_rtlsdr_set_ppm(int32_t ppm);
esp_err_t link_rtlsdr_set_offset(int32_t offset_hz);

#ifdef __cplusplus
}
#endif
