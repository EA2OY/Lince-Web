/* SPDX-License-Identifier: GPL-3.0-only - LINCE-Link: radios del mundo por Internet. Busca en Radio Browser, baja la emisora, descomprime el MP3
 * (minimp3, CC0) y da el sonido a link_sdr_bus.c, que lo manda por la orden 78 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct { uint8_t uuid[16]; int16_t lat, lon; uint8_t kb8, fmt; char cc[2]; char name[37]; } radio_fila_t;      /* lat, lon: centesimas; 7FFF, sin sitio */
typedef struct { uint8_t marcha, err, reserva; uint16_t kbps; char titulo[57]; } radio_estado_t;      /* marcha: 0 parada, 1 conectando, 2 suena, 3 error. err: 1 sin red, 2 no contesta, 3 formato */
void link_radio_init(void);
void link_radio_para(void);
void link_radio_pon_id(const uint8_t uuid[16]);
void link_radio_pon_url(const char *url);
bool link_radio_activa(void);                            /* conectando o sonando */
void link_radio_estado(radio_estado_t *o);
bool link_radio_busca(uint8_t clase, const uint8_t *d, int n);      /* como la orden 7C, sin la clase. false: ya esta buscando */
bool link_radio_buscando(void);
int  link_radio_filas(void);
bool link_radio_fila(int i, radio_fila_t *o);
