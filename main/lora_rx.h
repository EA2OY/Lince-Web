/* SPDX-License-Identifier: GPL-3.0-only - LINCE-Link: receptor LoRa por programa, a partir de las muestras de un RTL-SDR. Solo recibe.
 * Sin nada del ESP32: el mismo archivo se prueba en el PC (tests/test_lora.c).
 * El camino: remuestreo a 2 x ancho, preambulo, palabra de sincronia, desvio de frecuencia y de reloj, FFT de cada simbolo, bits con su
 * seguridad, entrelazado, Hamming, blanqueo y CRC. El formato es el de gr-lora_sdr (GPL-3.0, J. Tapparel y otros, EPFL) */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef struct { uint8_t len, cr; float snr_db, pot_db, err_hz; const uint8_t *d; } lora_msg_t;      /* pot_db: dB sobre la escala entera del receptor */
typedef void (*lora_cb_t)(const lora_msg_t *m, void *ctx);
typedef struct lora_rx lora_rx_t;
typedef struct { uint32_t preambulos, sincronias, cabeceras, buenas, malas, perdidas; } lora_cuenta_t;

typedef struct {
    uint32_t fs, bw, rf_hz;          /* muestras por segundo, ancho, frecuencia (para el desvio del reloj) */
    uint8_t  sf, sync;               /* 7 a 12; sync 0: cualquiera */
    lora_cb_t cb; void *ctx;
    void *(*pide)(size_t n, bool rapida);      /* memoria; rapida: la que mas se usa */
    void (*suelta)(void *);
} lora_cfg_t;

lora_rx_t *lora_nuevo(const lora_cfg_t *c);              /* NULL: no cabe, o valores que no se pueden */
void lora_borra(lora_rx_t *l);
/* Dos mitades, para dos tareas: una mete (rapida, la del receptor) y otra busca. Sin cerrojos: uno escribe y otro lee */
void lora_mete(lora_rx_t *l, const uint8_t *iq, size_t pares);      /* octetos I, Q sin signo, como salen del RTL2832U */
bool lora_busca(lora_rx_t *l);                           /* un paso; false: faltan muestras */
void lora_cuenta(const lora_rx_t *l, lora_cuenta_t *o);
