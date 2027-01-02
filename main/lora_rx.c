/* SPDX-License-Identifier: GPL-3.0-only - ver lora_rx.h */
#include "lora_rx.h"
#include <math.h>
#include <string.h>

#define FASES   32
#define SIMB    24u                  /* simbolos guardados: para volver atras al hallar la sincronia */
#define PI2     6.28318530718f
typedef struct { float r, i; } cf;
typedef struct { int16_t r, i; } cs;

struct lora_rx {
    lora_cfg_t c;
    uint32_t N, S;                   /* chips por simbolo; muestras por simbolo (2 por chip) */
    int ldro;
    /* remuestreo */
    int taps; float *fir; cf *hist; int hp; uint32_t acc; uint32_t f_out; float dcr, dci;
    /* anillo */
    cs *an; uint32_t mask; volatile uint32_t w; uint32_t r;
    /* FFT */
    cf *x, *tw, *chirp; float *mag;
    /* estado */
    int fase; int k_ant, seguidos, vueltas;
    uint32_t p;                      /* donde empieza el simbolo que toca */
    float pf, paso;                  /* parte de muestra, y lo que se corre en cada simbolo */
    float f_bin, resto;              /* desvio de frecuencia, en casillas; lo que queda por girar */
    int n_sim, n_tot, blq, blq_len, sf_app, cr, largo, crc;
    float llr[8][12]; uint8_t nib[16 + 2 * 255 + 8 + 24]; int n_nib;
    float pk_sum, no_sum; int med;
    uint8_t out[256]; lora_cuenta_t q;
};

static uint8_t CW[5][16]; static bool cw_ok;
static void cw_hace(void)
{
    for (int cr = 1; cr <= 4; cr++) for (int v = 0; v < 16; v++) {      /* los bits, el de menos peso primero; detras, los de control */
        const int a = v & 1, b = v >> 1 & 1, c = v >> 2 & 1, d = v >> 3 & 1;
        const int x = a << 7 | b << 6 | c << 5 | d << 4 | (a ^ b ^ c) << 3 | (b ^ c ^ d) << 2 | (a ^ b ^ d) << 1 | (a ^ c ^ d);
        CW[cr][v] = (uint8_t)(cr == 1 ? (x >> 4) << 1 | (a ^ b ^ c ^ d) : x >> (4 - cr));
    }
    cw_ok = true;
}

static void fft(lora_rx_t *l)
{
    const uint32_t n = l->N; cf *const x = l->x;
    for (uint32_t i = 1, j = 0; i < n; i++) { uint32_t b = n >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b; if (i < j) { cf t = x[i]; x[i] = x[j]; x[j] = t; } }
    for (uint32_t i = 0; i < n; i += 2) { const cf a = x[i], b = x[i + 1]; x[i].r = a.r + b.r; x[i].i = a.i + b.i; x[i + 1].r = a.r - b.r; x[i + 1].i = a.i - b.i; }
    for (uint32_t m = 2, st = n >> 2; m < n; m <<= 1, st >>= 1)
        for (uint32_t i = 0; i < n; i += m << 1) {
            cf *a = x + i, *b = a + m; const cf *t = l->tw;
            for (uint32_t k = 0; k < m; k++, a++, b++, t += st) {
                const float br = b->r * t->r - b->i * t->i, bi = b->r * t->i + b->i * t->r;
                b->r = a->r - br; b->i = a->i - bi; a->r += br; a->i += bi;
            }
        }
}

/* Un simbolo desde la muestra p: por el chirp contrario (o por el mismo, si se buscan los que bajan), y girado 'gira' casillas */
static void dechirp(lora_rx_t *l, uint32_t p, bool baja, float gira)
{
    const uint32_t n = l->N; const float a = -PI2 * gira / (float)n, dc = cosf(a), ds = sinf(a); float c = 1, s = 0;
    for (uint32_t i = 0; i < n; i++) {
        const cs v = l->an[(p + 2u * i) & l->mask]; const float ci = baja ? l->chirp[i].i : -l->chirp[i].i, cr = l->chirp[i].r;
        const float r = v.r * cr - v.i * ci, q = v.r * ci + v.i * cr;
        l->x[i].r = r * c - q * s; l->x[i].i = r * s + q * c;
        const float nc = c * dc - s * ds; s = c * ds + s * dc; c = nc;
        if ((i & 255u) == 255u) { const float g = 1.5f - 0.5f * (c * c + s * s); c *= g; s *= g; }
    }
    fft(l);
}
static uint32_t pico(lora_rx_t *l, float *rel, float *pot, float *med)
{
    uint32_t k = 0; float m = -1, su = 0;
    for (uint32_t i = 0; i < l->N; i++) { const float v = l->x[i].r * l->x[i].r + l->x[i].i * l->x[i].i; l->mag[i] = v; su += v; if (v > m) { m = v; k = i; } }
    const uint32_t a = (k + 1u) & (l->N - 1u), b = (k - 1u) & (l->N - 1u);
    const float re = (su - m - l->mag[a] - l->mag[b]) / (float)(l->N - 3u) + 1e-9f;
    if (rel) *rel = m / re;
    if (pot) *pot = m;
    if (med) *med = re;
    return k;
}
static float fino(const lora_rx_t *l, uint32_t k)        /* la parte de casilla del pico, -0,5 a 0,5 (Jacobsen) */
{
    const cf a = l->x[(k - 1u) & (l->N - 1u)], b = l->x[k], c = l->x[(k + 1u) & (l->N - 1u)];
    const float nr = a.r - c.r, ni = a.i - c.i, dr = 2 * b.r - a.r - c.r, di = 2 * b.i - a.i - c.i, d = dr * dr + di * di;
    float v = d > 0 ? (nr * dr + ni * di) / d : 0;
    return v > .6f ? .6f : v < -.6f ? -.6f : v;
}
static int firma(const lora_rx_t *l, uint32_t k) { return k > l->N / 2u ? (int)k - (int)l->N : (int)k; }

lora_rx_t *lora_nuevo(const lora_cfg_t *c)
{
    if (c->sf < 7 || c->sf > 12 || c->bw < 7800u || c->fs < c->bw + c->bw / 16u) return NULL;
    if (!cw_ok) cw_hace();
    lora_rx_t *l = c->pide(sizeof *l, false);
    if (!l) return NULL;
    memset(l, 0, sizeof *l); l->c = *c; l->N = 1u << c->sf; l->S = l->N * 2u; l->f_out = c->bw * 2u;
    l->ldro = (uint64_t)l->N * 1000u >= (uint64_t)c->bw * 16u;
    /* Con el ancho casi igual a las muestras bastan 20 coeficientes: son medio millon de salidas por segundo, y es lo que mas gasta */
    int t = c->fs < c->bw + c->bw / 2u ? 20 : (int)(18.0f * (float)c->fs / (float)c->bw); l->taps = (t > 56 ? 56 : t) & ~3;
    uint32_t m = 1; while (m < l->S * SIMB || m < l->f_out / 4u) m <<= 1;      /* un cuarto de segundo, por si la tarea que busca se retrasa */
    l->mask = m - 1u;
    const bool r = l->N <= 2048u;
    l->fir = c->pide(sizeof(float) * (size_t)l->taps * FASES, true); l->hist = c->pide(sizeof(cf) * (size_t)l->taps * 2u, true);
    l->an = c->pide(sizeof(cs) * m, false); l->x = c->pide(sizeof(cf) * l->N, r); l->tw = c->pide(sizeof(cf) * l->N / 2u, false);
    l->chirp = c->pide(sizeof(cf) * l->N, false); l->mag = c->pide(sizeof(float) * l->N, false);
    if (!l->fir || !l->hist || !l->an || !l->x || !l->tw || !l->chirp || !l->mag) { lora_borra(l); return NULL; }
    memset(l->hist, 0, sizeof(cf) * (size_t)l->taps * 2u); memset(l->an, 0, sizeof(cs) * m);
    const float fc = .5f * 1.08f * (float)c->bw / (float)c->fs;
    for (int f = 0; f < FASES; f++) {
        float su = 0; float *h = l->fir + f * l->taps;
        for (int i = 0; i < l->taps; i++) {
            const float u = (float)i - (float)(l->taps - 1) * .5f + .5f - ((float)f + .5f) / FASES, w = .5f + .5f * cosf(PI2 * u / (float)(l->taps + 1));
            h[i] = (fabsf(u) < 1e-4f ? 2 * fc : sinf(PI2 * fc * u) / (PI2 * .5f * u)) * w; su += h[i];
        }
        for (int i = 0; i < l->taps; i++) h[i] /= su;
        for (int i = 0; i < l->taps / 2; i++) { const float t2 = h[i]; h[i] = h[l->taps - 1 - i]; h[l->taps - 1 - i] = t2; }      /* en el orden en que se usan */
    }
    for (uint32_t i = 0; i < l->N / 2u; i++) { l->tw[i].r = cosf(PI2 * (float)i / (float)l->N); l->tw[i].i = -sinf(PI2 * (float)i / (float)l->N); }
    for (uint32_t i = 0; i < l->N; i++) {      /* fase del chirp que sube: i*i/2N - i/2 vueltas, con enteros para no perder cifras */
        const uint32_t q = (i * i + (l->N * 2u - l->N) * i) & (2u * l->N - 1u); const float a = PI2 * (float)q / (float)(2u * l->N);
        l->chirp[i].r = cosf(a); l->chirp[i].i = sinf(a);
    }
    return l;
}
void lora_borra(lora_rx_t *l)
{
    if (!l) return;
    void (*const s)(void *) = l->c.suelta; void *const v[] = { l->fir, l->hist, l->an, l->x, l->tw, l->chirp, l->mag, l };
    for (size_t i = 0; i < sizeof v / sizeof *v; i++) if (v[i]) s(v[i]);
}
void lora_cuenta(const lora_rx_t *l, lora_cuenta_t *o) { *o = l->q; }

void lora_mete(lora_rx_t *l, const uint8_t *iq, size_t pares)
{
    const int T = l->taps; const uint32_t fi = l->c.fs, fo = l->f_out, mk = l->mask; uint32_t w = l->w, acc = l->acc; int hp = l->hp; float dr = l->dcr, di = l->dci;
    const float *const fir = l->fir, paso_f = (float)FASES / (float)fo; cf *const hist = l->hist; cs *const an = l->an;
    for (size_t n = 0; n < pares; n++) {
        const float r = (float)iq[2 * n] - 127.4f, q = (float)iq[2 * n + 1] - 127.4f;
        dr += (r - dr) * 5e-5f; di += (q - di) * 5e-5f;
        const cf v = { (r - dr) * 128.0f, (q - di) * 128.0f }; hist[hp] = v; hist[hp + T] = v;
        if (++hp == T) hp = 0;
        acc += fo;
        while (acc >= fi) {                                /* salida: cuanto hace que toco, en partes de muestra */
            acc -= fi;
            int f = (int)((float)acc * paso_f); if (f >= FASES) f = FASES - 1;
            const float *h = fir + f * T, *z = &hist[hp].r; float a = 0, b = 0, c, d;
            for (int i = T >> 2; i; i--) {
                c = h[0]; d = h[1]; a += z[0] * c; b += z[1] * c; a += z[2] * d; b += z[3] * d;
                c = h[2]; d = h[3]; a += z[4] * c; b += z[5] * c; a += z[6] * d; b += z[7] * d;
                h += 4; z += 8;
            }
            an[w & mk] = (cs){ (int16_t)a, (int16_t)b }; w++;
        }
    }
    l->hp = hp; l->acc = acc; l->dcr = dr; l->dci = di;
    __atomic_store_n(&l->w, w, __ATOMIC_RELEASE);
}

static void empieza(lora_rx_t *l, uint32_t p) { l->fase = 0; l->seguidos = 0; l->k_ant = -9; l->p = p; }

static void bits(lora_rx_t *l, int fila, int red)        /* de la FFT a la seguridad de cada bit */
{
    const int sf = l->c.sf, na = sf - (red ? 2 : 0); float m1[12], m0[12];
    for (int b = 0; b < na; b++) m1[b] = m0[b] = 0;
    for (uint32_t k = 0; k < l->N; k++) {
        uint32_t v = red ? (k + 1u & (l->N - 1u)) >> 2 : (k - 1u) & (l->N - 1u); v ^= v >> 1;
        const float m = l->mag[k];
        for (int b = 0; b < na; b++) { float *const q = v >> (na - 1 - b) & 1u ? m1 + b : m0 + b; if (m > *q) *q = m; }
    }
    for (int b = 0; b < na; b++) l->llr[fila][b] = sqrtf(m1[b]) - sqrtf(m0[b]);
}
static void bloque(lora_rx_t *l)                         /* quita el entrelazado y elige la palabra de Hamming mas parecida */
{
    const int n = l->sf_app, L = l->blq_len, cr = L - 4;
    for (int f = 0; f < n && l->n_nib < (int)sizeof l->nib; f++) {
        float c[8], mj = -1e30f; int v = 0;
        for (int i = 0; i < L; i++) { int j = (i - f - 1) % n; if (j < 0) j += n; c[i] = l->llr[i][j]; }
        for (int k = 0; k < 16; k++) { float s = 0; for (int i = 0; i < L; i++) s += CW[cr][k] >> (L - 1 - i) & 1 ? c[i] : -c[i]; if (s > mj) { mj = s; v = k; } }
        l->nib[l->n_nib++] = (uint8_t)v;
    }
}
static int cabecera(lora_rx_t *l)
{
    const uint8_t *h = l->nib;
#define B(n, b) (h[n] >> b & 1)
    const int c = (B(0, 3) ^ B(0, 2) ^ B(0, 1) ^ B(0, 0)) << 4 | (B(0, 3) ^ B(1, 3) ^ B(1, 2) ^ B(1, 1) ^ B(2, 0)) << 3 | (B(0, 2) ^ B(1, 3) ^ B(1, 0) ^ B(2, 3) ^ B(2, 1)) << 2 |
        (B(0, 1) ^ B(1, 2) ^ B(1, 0) ^ B(2, 2) ^ B(2, 1) ^ B(2, 0)) << 1 | (B(0, 0) ^ B(1, 1) ^ B(2, 3) ^ B(2, 2) ^ B(2, 1) ^ B(2, 0));
#undef B
    l->largo = h[0] << 4 | h[1]; l->crc = h[2] & 1; l->cr = h[2] >> 1;
    if (c != ((h[3] & 1) << 4 | h[4]) || h[3] > 1 || !l->largo || l->cr < 1 || l->cr > 4) return 0;
    const int nn = 2 * l->largo + 4 * l->crc + 5 - (l->c.sf - 2), sa = l->c.sf - (l->ldro ? 2 : 0);
    l->n_tot = 8 + (nn > 0 ? (nn + sa - 1) / sa * (l->cr + 4) : 0);
    return 1;
}
static void acaba(lora_rx_t *l)
{
    uint8_t s = 0xFF; uint16_t c = 0; const int n = l->largo; const uint8_t *q = l->nib + 5;
    for (int i = 0; i < n; i++) { l->out[i] = (uint8_t)((q[2 * i] | q[2 * i + 1] << 4) ^ s); s = (uint8_t)(s << 1 | ((s >> 7 ^ s >> 5 ^ s >> 4 ^ s >> 3) & 1)); }
    if (l->crc) {
        for (int i = 0; i < n - 2; i++) { c ^= (uint16_t)(l->out[i] << 8); for (int b = 0; b < 8; b++) c = (uint16_t)(c & 0x8000 ? c << 1 ^ 0x1021 : c << 1); }
        c ^= l->out[n - 1]; if (n > 1) c ^= (uint16_t)(l->out[n - 2] << 8);
    }
    if (!l->crc || c != (q[2 * n] | q[2 * n + 1] << 4 | q[2 * n + 2] << 8 | q[2 * n + 3] << 12)) { l->q.malas++; return; }      /* sin CRC tampoco se da por buena */
    l->q.buenas++;
    const float pk = l->pk_sum / (float)l->med, no = l->no_sum / (float)l->med, se = pk > no ? pk - no : no * .01f, nn = (float)l->N;
    lora_msg_t m = { .len = (uint8_t)n, .cr = (uint8_t)l->cr, .snr_db = 10 * log10f(se / (no * nn)), .err_hz = l->f_bin * (float)l->c.bw / nn, .d = l->out };
    m.pot_db = 10 * log10f(se / (nn * nn) / (16384.0f * 16384.0f));
    l->c.cb(&m, l->c.ctx);
}

/* La palabra de sincronia acaba de pasar: con lo guardado se miden la frecuencia y el sitio exacto. s1: donde empieza el primero de los dos */
static int ajusta(lora_rx_t *l, uint32_t s1)
{
    float pw[5] = { 0 }, fr = 0, fi = 0, rel, rd = 0; cf an = { 0, 0 }; uint32_t k0 = 0;
    /* los que suben: la suma de cinco da la casilla, y el giro de uno a otro, la parte de casilla de la frecuencia */
    for (int j = 0; j < 5; j++) {
        dechirp(l, s1 - (uint32_t)(j + 1) * l->S, false, 0);
        for (int b = 0; b < 5; b++) { const cf v = l->x[(uint32_t)(b - 2) & (l->N - 1u)]; pw[b] += v.r * v.r + v.i * v.i; }
    }
    for (int b = 1; b < 5; b++) if (pw[b] > pw[k0]) k0 = (uint32_t)b;
    const uint32_t ku = (k0 - 2u) & (l->N - 1u); float bu = 0, pe = 0;
    for (int j = 0; j < 5; j++) {
        dechirp(l, s1 - (uint32_t)(j + 1) * l->S, false, 0); const cf v = l->x[ku]; const float p = v.r * v.r + v.i * v.i;
        bu += fino(l, ku) * p; pe += p;
        if (j) { fr += an.r * v.r + an.i * v.i; fi += an.i * v.r - an.r * v.i; }      /* de viejo a nuevo: an es el posterior */
        an = v;
    }
    bu = (float)firma(l, ku) + bu / (pe + 1e-9f);
    const float ff = atan2f(fi, fr) / PI2;                 /* frecuencia, sin la parte entera */
    float bd = 0, sd = 0;
    for (int j = 0; j < 2; j++) {
        dechirp(l, s1 + (2u + (uint32_t)j) * l->S, true, 0); float po; const uint32_t k = pico(l, &rel, &po, NULL); rd = rel > rd ? rel : rd;
        if (!j) bd = (float)firma(l, k) + fino(l, k), sd = po;
        else { float b = (float)firma(l, k) + fino(l, k); if (fabsf(b - bd) < 2) bd = (bd * sd + b * po) / (sd + po); else if (po > sd) bd = b; }
    }
    if (rd < 7) return 0;
    /* sube: sitio + frecuencia; baja: frecuencia - sitio */
    float f = (bu + bd) * .5f; f = ff + roundf(f - ff); const float ti = bu - f;      /* en chips: lo que la ventana va tarde */
    l->f_bin = f; l->paso = -2.0f * (float)l->N * (f * (float)l->c.bw / (float)l->N) / (float)(l->c.rf_hz ? l->c.rf_hz : 433000000u);
    const float pos = -2.0f * ti + 4.25f * (float)l->S + 2.0f * l->paso; const float e = floorf(pos + .5f);
    l->p = s1 + (uint32_t)(int32_t)e; l->pf = pos - e;
    return 1;
}

bool lora_busca(lora_rx_t *l)
{
    const uint32_t w = __atomic_load_n(&l->w, __ATOMIC_ACQUIRE); float rel, po, me; uint32_t k;
    if ((int32_t)(w - l->p) > (int32_t)(l->mask + 1u - 9u * l->S)) { l->q.perdidas++; empieza(l, w - 2u * l->S); }      /* no da tiempo: a lo nuevo */
    if ((int32_t)(w - l->p) < (int32_t)((l->fase == 3 ? 3u : 1u) * l->S + 4u)) return false;
    switch (l->fase) {
    case 0: {                                              /* cuatro seguidos en la misma casilla: un preambulo */
        dechirp(l, l->p, false, 0); k = pico(l, &rel, NULL, NULL);
        const int d = (int)((k - (uint32_t)l->k_ant) & (l->N - 1u)); const bool ig = l->k_ant >= 0 && (d <= 1 || d == (int)l->N - 1);
        l->seguidos = rel > 9.0f ? (ig ? l->seguidos + 1 : 1) : 0; l->k_ant = rel > 9.0f ? (int)k : -9; l->p += l->S;
        if (l->seguidos >= 4) { l->q.preambulos++; l->p -= 2u * k; l->fase = 1; l->vueltas = 0; }
        return true;
    }
    case 1: case 2: {                                      /* sigue en la casilla 0 hasta la palabra de sincronia */
        dechirp(l, l->p, false, 0); k = pico(l, &rel, NULL, NULL); const int s = firma(l, k), v = (int)((k + 4u) & (l->N - 1u)) >> 3; l->p += l->S;
        if (l->fase == 1 && s >= -2 && s <= 2) { if (++l->vueltas > 70) empieza(l, l->p); return true; }
        const int ok = l->c.sync ? v == (l->fase == 1 ? l->c.sync >> 4 : l->c.sync & 15) : v < 16;
        if (!ok || rel < 5) { if (l->fase == 1 && !l->vueltas) { l->vueltas = 1; return true; } empieza(l, l->p); return true; }      /* el primero puede pillar dos a medias */
        if (++l->fase == 3) l->q.sincronias++;
        return true;
    }
    case 3:
        if (!ajusta(l, l->p - 2u * l->S)) { empieza(l, l->p); return true; }
        l->fase = 4; l->n_sim = l->n_nib = l->blq = l->med = 0; l->pk_sum = l->no_sum = 0; l->n_tot = 8; l->blq_len = 8; l->sf_app = l->c.sf - 2;
        return true;
    default: {
        const int red = l->n_sim < 8 || l->ldro;
        dechirp(l, l->p, false, l->f_bin - l->pf * .5f); k = pico(l, &rel, &po, &me); l->pk_sum += po; l->no_sum += me; l->med++;
        if (red) { const float e = (float)((int)((k + 1u) & 3u) - 2) + fino(l, k); if (rel > 12) l->pf += (e > 1 ? 1 : e < -1 ? -1 : e) * -.2f; }      /* el valor bueno es multiplo de 4, mas 1 */
        else if (rel > 12) l->pf += fino(l, k) * -.2f;
        bits(l, l->blq, red); l->pf += l->paso;
        const float e = floorf(l->pf + .5f); l->p += l->S + (uint32_t)(int32_t)e; l->pf -= e; l->n_sim++;
        if (++l->blq == l->blq_len) {
            bloque(l); l->blq = 0;
            if (l->n_sim == 8) { if (!cabecera(l)) { empieza(l, l->p); return true; } l->q.cabeceras++; l->blq_len = l->cr + 4; l->sf_app = l->c.sf - (l->ldro ? 2 : 0); }
            if (l->n_sim >= l->n_tot) { acaba(l); empieza(l, l->p); }
        }
        return true;
    }
    }
}
