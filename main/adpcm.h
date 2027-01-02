/* SPDX-License-Identifier: GPL-3.0-only - EA2OY: el sonido que manda el ESP32 por LINCE-BUS (orden 78), IMA ADPCM de 4 bits y la misma cuenta con 2.
 * Las dos puntas usan este archivo. Solo enteros */
#ifndef ADPCM_H
#define ADPCM_H
#include <stdint.h>
typedef struct { int32_t v, i; } Adp;                    /* la muestra y el indice del paso, 0 a 88 */
static const int16_t ADP_P[89] = { 7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598,
    658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767 };
static inline int32_t adp_lim(int32_t v, int32_t a, int32_t b) { return v < a ? a : v > b ? b : v; }
static inline int16_t Adp_4(Adp *a, uint32_t c)          /* c: 4 bits; 8, el signo */
{
    static const int8_t I[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };
    const int32_t p = ADP_P[a->i], d = (p >> 3) + (c & 1u ? p >> 2 : 0) + (c & 2u ? p >> 1 : 0) + (c & 4u ? p : 0);
    a->v = adp_lim(c & 8u ? a->v - d : a->v + d, -32768, 32767); a->i = adp_lim(a->i + I[c & 7u], 0, 88);
    return (int16_t)a->v;
}
static inline int16_t Adp_2(Adp *a, uint32_t c)          /* c: 2 bits; 2, el signo */
{
    const int32_t p = ADP_P[a->i], d = (p >> 2) + (c & 1u ? p >> 1 : 0);
    a->v = adp_lim(c & 2u ? a->v - d : a->v + d, -32768, 32767); a->i = adp_lim(a->i + (c & 1u ? 2 : -1), 0, 88);
    return (int16_t)a->v;
}
/* la otra punta: el codigo de una muestra. El estado queda como quedara el de quien escucha */
static inline uint32_t Adp_De4(Adp *a, int32_t x)
{
    const int32_t p = ADP_P[a->i]; int32_t d = x - a->v; uint32_t c = 0;
    if (d < 0) { c = 8; d = -d; }
    if (d >= p) { c |= 4u; d -= p; }
    if (d >= p >> 1) { c |= 2u; d -= p >> 1; }
    if (d >= p >> 2) c |= 1u;
    Adp_4(a, c); return c;
}
static inline uint32_t Adp_De2(Adp *a, int32_t x) { const int32_t d = x - a->v; const uint32_t c = (d < 0 ? 2u : 0u) | ((d < 0 ? -d : d) >= ADP_P[a->i] >> 1); Adp_2(a, c); return c; }
#endif
