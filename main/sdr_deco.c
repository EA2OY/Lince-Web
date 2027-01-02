/* SPDX-License-Identifier: GPL-3.0-only - ver sdr_deco.h */
#include "sdr_deco.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define T   48                       /* coeficientes del filtro de canal */
#define D   5                        /* 250 a 50 kS/s */
#define FS2 50000.0f
#define PI2 6.28318530718f

/* ---- tramas HDLC: APRS y AIS ---- */
typedef struct { uint8_t prev, unos, sh, nb, b[330]; int n; bool dentro; } hdlc_t;
typedef struct { float ph, ult; uint8_t lv; hdlc_t h; } corte_t;      /* un reloj de bits con su umbral */
typedef struct { float hr[2 * T], hi[2 * T]; int p, d, m; float ur, ui; float caja[12]; int cp; float suma, dc; corte_t c[3]; } canal_t;
static canal_t K[2]; static float F[T]; static float COS[10], SEN[10];
static volatile int s_cual; static int s_era = -1; static deco_cb_t s_cb;

static uint16_t x25(const uint8_t *d, int n) { uint16_t c = 0xFFFF; while (n--) { c ^= *d++; for (int i = 0; i < 8; i++) c = c & 1 ? c >> 1 ^ 0x8408 : c >> 1; } return c; }

/* lo mismo leido por dos umbrales sale una vez */
static uint16_t s_ya[4]; static uint32_t s_ya_t[4], s_t; static int s_ya_n;
static bool repe(uint16_t c, int n)
{
    c ^= (uint16_t)(n << 9);
    for (int i = 0; i < 4; i++) if (s_ya[i] == c && s_ya_t[i] && s_t - s_ya_t[i] < (uint32_t)(FS2 * .1f)) return true;
    s_ya[s_ya_n] = c; s_ya_t[s_ya_n] = s_t ? s_t : 1; s_ya_n = (s_ya_n + 1) & 3; return false;
}
static void ax25(const uint8_t *b, int n, float err)
{
    char o[420]; int k = 0, i, fin = -1; char dir[10][12];
    for (i = 0; i < 10 && (i + 1) * 7 <= n; i++) {
        int j = 0; const uint8_t *q = b + 7 * i;
        for (int c = 0; c < 6; c++) { const char x = (char)(q[c] >> 1); if (x != ' ') { if (!((x >= 'A' && x <= 'Z') || (x >= '0' && x <= '9'))) return; dir[i][j++] = x; } }
        const int s = q[6] >> 1 & 15; if (s) j += snprintf(dir[i] + j, 5, "-%d", s);
        if (i > 1 && q[6] & 0x80) dir[i][j++] = '*';
        dir[i][j] = 0;
        if (q[6] & 1) { fin = i + 1; break; }
    }
    if (fin < 2 || n < 7 * fin + 3 || b[7 * fin] != 0x03 || b[7 * fin + 1] != 0xF0) return;
    k = snprintf(o, sizeof o, "%s>%s", dir[1], dir[0]);
    for (i = 2; i < fin; i++) { char *const a = strchr(dir[i], '*'); if (a && i + 1 < fin && strchr(dir[i + 1], '*')) *a = 0; k += snprintf(o + k, sizeof o - (size_t)k, ",%s", dir[i]); }
    o[k++] = ':';
    for (i = 7 * fin + 2; i < n && k < (int)sizeof o - 1; i++) if (b[i] != '\r' && b[i] != '\n') o[k++] = (char)b[i];
    s_cb(DECO_APRS, (const uint8_t *)o, k, err);
}
static void hdlc(hdlc_t *h, int nivel, float err)
{
    const int bit = nivel == h->prev; h->prev = (uint8_t)nivel;
    if (bit) { if (++h->unos >= 7) { h->dentro = false; return; } }
    else {
        const int u = h->unos; h->unos = 0;
        if (u == 6) {                                      /* bandera: fin de una y principio de otra */
            if (h->dentro && h->nb == 7 && h->n >= (s_era == DECO_AIS ? 8 : 18) && x25(h->b, h->n) == 0xF0B8 && !repe((uint16_t)(h->b[h->n - 1] << 8 | h->b[h->n - 2]), h->n)) {
                if (s_era == DECO_AIS) s_cb(DECO_AIS, h->b, h->n - 2, err); else ax25(h->b, h->n - 2, err);
            }
            h->dentro = true; h->n = h->nb = 0; h->sh = 0; return;
        }
        if (u == 5) return;                                /* el cero de relleno */
    }
    if (!h->dentro) return;
    h->sh = (uint8_t)(h->sh >> 1 | bit << 7);
    if (++h->nb == 8) { h->nb = 0; if (h->n >= (int)sizeof h->b) h->dentro = false; else h->b[h->n++] = h->sh; }
}

/* ---- RS41 ---- */
static const uint8_t MASC[64] = { 0x96,0x83,0x3E,0x51,0xB1,0x49,0x08,0x98,0x32,0x05,0x59,0x0E,0xF9,0x44,0xC6,0x26,0x21,0x60,0xC2,0xEA,0x79,0x5D,0x6D,0xA1,0x54,0x69,0x47,0x0C,0xDC,0xE8,0x5C,0xF1,
    0xF7,0x76,0x82,0x7F,0x07,0x99,0xA2,0x2C,0x93,0x7C,0x30,0x63,0xF5,0x10,0x2E,0x61,0xD0,0xBC,0xB4,0xB6,0x06,0xAA,0xF4,0x23,0x78,0x6E,0x3B,0xAE,0xBF,0x7B,0x4C,0xC1 };
static struct { uint64_t sh; int n, nb; uint8_t inv, b[320]; } R;
static bool bloque(int p, int tipo, int n)
{
    if (R.b[p] != tipo || R.b[p + 1] != n) return false;
    uint16_t c = 0xFFFF; for (int i = 0; i < n; i++) { c ^= (uint16_t)(R.b[p + 2 + i] << 8); for (int b = 0; b < 8; b++) c = (uint16_t)(c & 0x8000 ? c << 1 ^ 0x1021 : c << 1); }
    return c == (R.b[p + 2 + n] | R.b[p + 3 + n] << 8);
}
static int32_t le32(const uint8_t *q) { return (int32_t)((uint32_t)q[0] | (uint32_t)q[1] << 8 | (uint32_t)q[2] << 16 | (uint32_t)q[3] << 24); }
static void rs41(float err)
{
    for (int i = 0; i < 320; i++) R.b[i] ^= MASC[i & 63];
    if (!bloque(0x39, 0x79, 0x28)) return;
    char o[120], id[9]; memcpy(id, R.b + 0x3D, 8); id[8] = 0;
    for (int i = 0; i < 8; i++) if (id[i] < 32 || id[i] > 126) return;
    int k = snprintf(o, sizeof o, "RS41 %s", id);
    if (bloque(0x112, 0x7B, 0x15)) {
        const double x = le32(R.b + 0x114) / 100.0, y = le32(R.b + 0x118) / 100.0, z = le32(R.b + 0x11C) / 100.0, a = 6378137.0, e2 = 0.00669437999014, p = sqrt(x * x + y * y);
        if (p > 1000 && fabs(z) < 7e6) {
            double la = atan2(z, p * (1 - e2)), h = 0;
            for (int i = 0; i < 5; i++) { const double s = sin(la), n = a / sqrt(1 - e2 * s * s); h = p / cos(la) - n; la = atan2(z, p * (1 - e2 * n / (n + h))); }
            const double lo = atan2(y, x), vx = (int16_t)(R.b[0x120] | R.b[0x121] << 8) / 100.0, vy = (int16_t)(R.b[0x122] | R.b[0x123] << 8) / 100.0, vz = (int16_t)(R.b[0x124] | R.b[0x125] << 8) / 100.0;
            const double vn = -sin(la) * cos(lo) * vx - sin(la) * sin(lo) * vy + cos(la) * vz, ve = -sin(lo) * vx + cos(lo) * vy, vu = cos(la) * cos(lo) * vx + cos(la) * sin(lo) * vy + sin(la) * vz;
            if (h > -500 && h < 60000) k += snprintf(o + k, sizeof o - (size_t)k, "  %.4f %.4f  %.0f m  %+.1f m/s  %.0f km/h", la * 57.295779513, lo * 57.295779513, h, vu, sqrt(vn * vn + ve * ve) * 3.6);
        }
    } else k += snprintf(o + k, sizeof o - (size_t)k, "  GPS ?");
    s_cb(DECO_RS41, (const uint8_t *)o, k, err);
}
static void bit_rs41(int nivel, float err)
{
    if (!R.n) {
        static const uint8_t CAB[8] = { 0x10, 0xB6, 0xCA, 0x11, 0x22, 0x96, 0x12, 0xF8 };      /* cada octeto, el bit bajo primero */
        uint64_t v; memcpy(&v, CAB, 8); R.sh = R.sh >> 1 | (uint64_t)nivel << 63;
        const int e = __builtin_popcountll(R.sh ^ v);
        if (e > 4 && e < 60) return;
        R.inv = e >= 60; memcpy(R.b, CAB, 8); R.n = 8; R.nb = 0; return;
    }
    nivel ^= R.inv; R.b[R.n] = (uint8_t)(R.b[R.n] >> 1 | nivel << 7);
    if (++R.nb == 8) { R.nb = 0; if (++R.n == 320) { rs41(err); R.n = 0; R.sh = 0; } }
}

/* ---- bits ---- */
static void corte(corte_t *c, float v, float baudios, float err)
{
    const uint8_t lv = v > 0; c->ph += baudios / FS2;
    if (lv != c->lv) { const float d = v - c->ult, f = d != 0 ? v / d : 0;      /* el cruce, entre la muestra de antes y esta */
        c->lv = lv; const float q = c->ph - f * baudios / FS2; c->ph -= q * .15f; }
    c->ult = v;
    if (c->ph >= .5f) { c->ph -= 1; if (s_era == DECO_RS41) bit_rs41(lv, err); else hdlc(&c->h, lv, err); }
}
/* APRS: los tonos de 1200 y 2200, por correlacion en la duracion de un bit */
#define AF 42                                            /* 50000 / 1200 */
static struct { float a[AF]; float s[4][AF], su[4]; int p; float c1, s1, c2, s2; } A;
static void afsk(canal_t *k, float v, float err)
{
    static float dc1, ds1, dc2, ds2; if (dc1 == 0) { dc1 = cosf(PI2 * 1200 / FS2); ds1 = sinf(PI2 * 1200 / FS2); dc2 = cosf(PI2 * 2200 / FS2); ds2 = sinf(PI2 * 2200 / FS2); }
    const float x[4] = { v * A.c1, v * A.s1, v * A.c2, v * A.s2 };
    for (int i = 0; i < 4; i++) { A.su[i] += x[i] - A.s[i][A.p]; A.s[i][A.p] = x[i]; }
    float n = A.c1 * dc1 - A.s1 * ds1; A.s1 = A.c1 * ds1 + A.s1 * dc1; A.c1 = n; n = A.c2 * dc2 - A.s2 * ds2; A.s2 = A.c2 * ds2 + A.s2 * dc2; A.c2 = n;
    if (++A.p == AF) {
        A.p = 0; const float g = 1.5f - .5f * (A.c1 * A.c1 + A.s1 * A.s1), h = 1.5f - .5f * (A.c2 * A.c2 + A.s2 * A.s2); A.c1 *= g; A.s1 *= g; A.c2 *= h; A.s2 *= h;
        for (int i = 0; i < 4; i++) { float s = 0; for (int j = 0; j < AF; j++) s += A.s[i][j]; A.su[i] = s; }
    }
    const float m = sqrtf(A.su[0] * A.su[0] + A.su[1] * A.su[1]), e = sqrtf(A.su[2] * A.su[2] + A.su[3] * A.su[3]);
    corte(&k->c[0], m - e, 1200, err); corte(&k->c[1], m - e * 2.0f, 1200, err); corte(&k->c[2], m - e * .6f, 1200, err);      /* segun el realce de agudos del otro */
}
static inline float angulo(float y, float x)             /* atan2 con 0,005 rad de error: para FM sobra, y cuesta diez veces menos */
{
    const float ay = (y < 0 ? -y : y) + 1e-9f, r = x >= 0 ? (x - ay) / (x + ay) : (x + ay) / (ay - x);
    const float a = (x >= 0 ? .78539816f : 2.35619449f) + (.1963f * r * r - .9817f) * r;
    return y < 0 ? -a : a;
}
static void canal(canal_t *k, float r, float i, int c)
{
    k->hr[k->p] = k->hr[k->p + T] = r; k->hi[k->p] = k->hi[k->p + T] = i; if (++k->p == T) k->p = 0;
    if (++k->d < D) return;
    k->d = 0; float a = 0, b = 0; const float *x = k->hr + k->p, *y = k->hi + k->p;
    const float *f = F;
    for (int n = T / 4; n; n--, x += 4, y += 4, f += 4) {
        const float c0 = f[0], c1 = f[1], c2 = f[2], c3 = f[3];
        a += x[0] * c0; b += y[0] * c0; a += x[1] * c1; b += y[1] * c1; a += x[2] * c2; b += y[2] * c2; a += x[3] * c3; b += y[3] * c3;
    }
    const float re = a * k->ur + b * k->ui, im = b * k->ur - a * k->ui; k->ur = a; k->ui = b;
    const float v = angulo(im, re);                        /* vuelta por muestra: 2 pi son 50 kHz */
    if (c == DECO_APRS) { k->dc += (v - k->dc) * .001f; afsk(k, v - k->dc, k->dc * FS2 / PI2); return; }
    const int L = c == DECO_AIS ? 5 : 9; k->suma += v - k->caja[k->cp]; k->caja[k->cp] = v; if (++k->cp >= L) { k->cp = 0; k->suma = 0; for (int n = 0; n < L; n++) k->suma += k->caja[n]; }
    const float u = k->suma / (float)L; k->dc += (u - k->dc) * (c == DECO_AIS ? .004f : .0015f); const float e = k->dc * FS2 / PI2;
    if (c == DECO_AIS) { corte(&k->c[0], u, 9600, e); corte(&k->c[1], u - k->dc, 9600, e); } else corte(&k->c[0], u - k->dc, 4800, e);
}
void deco_pon(int cual, deco_cb_t cb) { s_cb = cb; s_cual = cual; }
void deco_mete(const uint8_t *iq, size_t pares)
{
    const int c = s_cual;
    if (c != s_era) {
        memset(K, 0, sizeof K); memset(&A, 0, sizeof A); memset(&R, 0, sizeof R); A.c1 = A.c2 = 1; s_era = c; float s = 0; const float fc = (c == DECO_RS41 ? 6000.0f : 9000.0f) / (float)DECO_FS;
        for (int i = 0; i < T; i++) { const float u = (float)i - (T - 1) * .5f; F[i] = sinf(PI2 * fc * u) / u * (.54f + .46f * cosf(PI2 * u / T)); s += F[i]; }
        for (int i = 0; i < T; i++) F[i] /= s;
        for (int i = 0; i < 10; i++) { COS[i] = cosf(PI2 * (float)i / 10); SEN[i] = sinf(PI2 * (float)i / 10); }      /* 25 kHz son un giro cada diez muestras */
    }
    if (c < DECO_APRS || c > DECO_RS41 || !s_cb) return;
    static int f;
    for (size_t n = 0; n < pares; n++) {
        const float r = (float)iq[2 * n] - 127.4f, q = (float)iq[2 * n + 1] - 127.4f;
        if (c == DECO_AIS) { const float a = COS[f], b = SEN[f]; if (++f == 10) f = 0; canal(&K[0], r * a - q * b, r * b + q * a, c); canal(&K[1], r * a + q * b, q * a - r * b, c); }
        else canal(&K[0], r, q, c);
        if (!K[0].d) s_t++;
    }
}
