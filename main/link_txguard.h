/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link — Reglas de seguridad RF sin dependencias del ESP32, para probarlas en el PC (tests/test_txguard.c).
 */
#ifndef LINK_TXGUARD_H
#define LINK_TXGUARD_H

#include <stdbool.h>
#include <stdint.h>

/* ¿Es UNA sola trama CI-V completa?  FE FE <dst> <src> <cmd> [...] FD, sin otra trama dentro. */
static inline bool txg_single_frame(const uint8_t *f, int len)
{
    if (!f || len < 6 || f[0] != 0xFE || f[1] != 0xFE || f[len - 1] != 0xFD) return false;
    for (int i = 2; i < len - 1; i++) if (f[i] == 0xFE || f[i] == 0xFD) return false;
    return true;
}

/* true = no se envía. Lo que no sea una sola trama bien formada, tampoco: si no, tras una orden inocente podía ir un PTT ON. */
static inline bool txg_is_blocked(const uint8_t *f, int len)
{
    if (!txg_single_frame(f, len)) return true;
    const uint8_t cmd = f[4];
    if (cmd == 0x17) return true;                                       /* CW desde CI-V */
    if (cmd == 0x1C && len >= 8) {
        if (f[5] == 0x00 && f[6] != 0x00) return true;                  /* PTT ON */
        if (f[5] == 0x01 && f[6] >= 0x02) return true;                  /* sintonizar el acoplador: emite */
    }
    if (cmd == 0x28 && len >= 8 && f[5] == 0x00 && f[6] != 0x00) return true;   /* memorias de voz */
    return false;
}

/* ---- Soltar el PTT: se repite hasta que la radio contesta FB ---- */
typedef struct {
    bool     pending;      /* falta que la radio confirme */
    uint32_t sent;         /* órdenes de parar que han salido */
    uint32_t tries;        /* intentos, con o sin cable */
} txg_release_t;

/* Un intento. send_now: manda 1C 00 00 sin esperar turno. confirm: la manda con el bus en exclusiva y espera FB.
 * Devuelve los ms hasta el intento siguiente; 0 = confirmado o nada pendiente. */
static inline uint32_t txg_release_step(txg_release_t *r, bool (*send_now)(void), bool (*confirm)(void))
{
    if (!r->pending) return 0;
    if (send_now()) r->sent++;
    if (confirm()) { r->pending = false; r->tries = 0; return 0; }
    return ++r->tries < 50 ? 200 : 2000;      /* sin radio, se insiste más despacio para no acaparar el bus */
}

#endif
