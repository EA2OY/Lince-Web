/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Puente de Audio USB UAC1 (PCM2901 IC-7300) <-> WebSocket /ws/audio
 * Soporta RX 16 kHz PCM16 sin compresión (0-8 kHz) y TX bidireccional con Watchdog 1.5s + TOT + Interlock.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_AUDIO_NET_RATE     16000
#define LINK_AUDIO_FRAME_SAMPS  320    /* 20 ms @ 16 kHz */
#define LINK_AUDIO_HDR_BYTES    12
#define LINK_AUDIO_PKT_BYTES    (LINK_AUDIO_HDR_BYTES + LINK_AUDIO_FRAME_SAMPS * 2) /* 652 B */

typedef struct {
    bool     rx_connected;
    bool     tx_connected;
    bool     rx_streaming;
    bool     tx_streaming;
    uint16_t vid;
    uint16_t pid;
    uint32_t rx_hw_rate;
    uint8_t  rx_hw_ch;
    uint32_t tx_hw_rate;
    uint8_t  tx_hw_ch;
    uint32_t rx_frames;
    uint32_t rx_overruns;
    uint32_t tx_frames;
    uint32_t tx_underruns;
    int16_t  rx_peak;
    int16_t  tx_peak;
    bool     tx_armed;
    bool     ptt_active;
    bool     ptt_releasing;     /* se ha pedido soltar el PTT y la radio aún no lo confirma */
    bool     watchdog_tripped;
    uint16_t tot_sec;
} link_audio_status_t;

typedef void (*link_audio_rx_cb_t)(const uint8_t *pkt, size_t len);

esp_err_t link_audio_init(void);
void      link_audio_register_rx_cb(link_audio_rx_cb_t cb);
void      link_audio_set_rx_clients(int count);

/* Ingesta de audio TX desde el navegador (PCM16 mono @ 16 kHz) */
void      link_audio_push_tx_pcm(const int16_t *samples, size_t count);

/* Control de seguridad RF (Interlock + TOT + Watchdog 1.5s) */
void      link_audio_set_tx_armed(bool armed, uint16_t tot_sec);
bool      link_audio_is_tx_armed(void);
esp_err_t link_audio_set_ptt(bool on);
esp_err_t link_audio_set_ptt_remote(bool on);   /* pedido por Hamlib */
bool      link_audio_ptt_is_remote(void);
bool      link_audio_is_ptt_active(void);

void      link_audio_get_status(link_audio_status_t *out);

#ifdef __cplusplus
}
#endif
