/* SPDX-License-Identifier: GPL-3.0-only - LINCE-Link: APRS de 1200, AIS y radiosondas RS41, a partir de las muestras del receptor a 250 kS/s. Solo recibe.
 * Sin nada del ESP32: se prueba en el PC (tests/test_deco.c). Solo sale lo que trae bien su suma de control */
#pragma once
#include <stddef.h>
#include <stdint.h>
enum { DECO_NADA = 0, DECO_APRS = 2, DECO_AIS = 3, DECO_RS41 = 4 };      /* los numeros de la orden 77 */
#define DECO_FS     250000u
#define DECO_AIS_HZ 162000000u                                           /* en medio de los dos canales */
typedef void (*deco_cb_t)(int cual, const uint8_t *d, int n, float err_hz);      /* APRS y sonda: texto. AIS: los octetos del mensaje */
void deco_pon(int cual, deco_cb_t cb);
void deco_mete(const uint8_t *iq, size_t pares);
