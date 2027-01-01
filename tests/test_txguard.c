/* SPDX-License-Identifier: GPL-3.0-only — bloqueo de TX y suelta del PTT, en el PC:
 *   zig cc -I main tests/test_txguard.c -o t.exe && t.exe */
#include <stdio.h>
#include "link_txguard.h"
static int mal;
#define B(quiero, ...) do { const uint8_t f[] = { __VA_ARGS__ }; if (txg_is_blocked(f, sizeof f) != (quiero)) { mal++; printf("MAL linea %d\n", __LINE__); } } while (0)
static int libre_en, paso, enviados, contesta = 1;
static bool ya(void) { enviados++; return true; }
static bool conf(void) { return ++paso >= libre_en && contesta; }
int main(void)
{
    B(false, 0xFE,0xFE,0x94,0xE0,0x03,0xFD);
    B(false, 0xFE,0xFE,0x94,0xE0,0x1C,0x00,0xFD);                 /* preguntar el PTT */
    B(false, 0xFE,0xFE,0x94,0xE0,0x1C,0x00,0x00,0xFD);            /* soltar */
    B(false, 0xFE,0xFE,0x94,0xE0,0x1C,0x01,0x01,0xFD);            /* acoplador, sin sintonizar */
    B(false, 0xFE,0xFE,0x94,0xE0,0x05,0x40,0x49,0x08,0x07,0x00,0xFD);
    B(true,  0xFE,0xFE,0x94,0xE0,0x1C,0x00,0x01,0xFD);
    B(true,  0xFE,0xFE,0x94,0xE0,0x1C,0x01,0x02,0xFD);
    B(true,  0xFE,0xFE,0x94,0xE0,0x28,0x00,0x01,0xFD);
    B(true,  0xFE,0xFE,0x94,0xE0,0x17,0x41,0xFD);
    B(true,  0xFE,0xFE,0x94,0xE0,0x03,0xFD, 0xFE,0xFE,0x94,0xE0,0x1C,0x00,0x01,0xFD);   /* el fallo: dos tramas juntas */
    B(true,  0xFE,0xFE,0xFE,0x94,0xE0,0x1C,0x00,0x01,0xFD);       /* un FE de más desplaza la orden */
    B(true,  0x00,0xFE,0xFE,0x94,0xE0,0x1C,0x00,0x01,0xFD);
    B(true,  0xFE,0xFE,0x94,0xE0,0x1C,0x00,0x01);                 /* sin terminar */
    /* bus ocupado 40 intentos: el PTT OFF sale ya en el primero y no se da por hecho hasta que contesta */
    txg_release_t r = { .pending = true }; libre_en = 40; int v = 0;
    while (txg_release_step(&r, ya, conf)) { v++; if (enviados < 1 || !r.pending) mal++; }
    if (v != 39 || r.pending || enviados != 40) { mal++; printf("MAL suelta %d %d\n", v, enviados); }
    /* radio muda: no se rinde nunca, y afloja el ritmo */
    r = (txg_release_t){ .pending = true }; contesta = 0; uint32_t w = 0;
    for (int i = 0; i < 500; i++) w = txg_release_step(&r, ya, conf);
    if (!r.pending || w != 2000) { mal++; printf("MAL muda\n"); }
    printf("%s\n", mal ? "FALLO" : "TODO BIEN"); return mal != 0;
}
