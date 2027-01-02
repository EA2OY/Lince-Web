/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Implementación completa del contrato LINCE-BUS SDR (0x70..0x7F)
 * y Radios del Mundo (0x7A..0x7D) para LINCE 7300 v0.9.3 (PANEL ABC / APP SDR / RADIO MUNDO).
 */
#include "link_sdr_bus.h"
#include "link_rtlsdr.h"
#include "link_transport.h"
#include "link_net.h"
#include "link_radio.h"
#include "lora_rx.h"
#include "sdr_deco.h"
#include "lincebus_client.h"
#include "adpcm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/idf_additions.h"

static const char *TAG = "SDR_BUS";

/* Códigos de estado del contrato 13 */
#define SB_OK     0x00
#define SB_NODEV  0x01
#define SB_ERR    0x02
#define SB_BAD    0x03
#define SB_NOMORE 0x04
#define SB_WAIT   0x80

/* Envía trama respuesta/push LINCE-BUS (FE FE 94 E8 7F <esc cuerpo> FD) */
static TaskHandle_t s_pr_quien; static uint8_t *s_pr_r; static int s_pr_n;      /* una prueba desde la consola */
static void send_bus_frame(uint8_t ord, uint8_t seq, const uint8_t *data, uint8_t dlen)
{
    if (s_pr_quien && s_pr_quien == xTaskGetCurrentTaskHandle()) { s_pr_n = dlen > 64 ? 64 : dlen; memcpy(s_pr_r, data, (size_t)s_pr_n); return; }
    uint8_t body[3 + 64 + 1];
    if (dlen > 64) dlen = 64;
    body[0] = ord;
    body[1] = seq;
    body[2] = dlen;
    if (dlen > 0 && data) memcpy(body + 3, data, dlen);
    body[3 + dlen] = lb_crc8(body, 3 + dlen);

    uint8_t out[160];
    int p = 0;
    out[p++] = 0xFE; out[p++] = 0xFE;
    out[p++] = LB_ADDR_RADIO_DEF;
    out[p++] = LB_ADDR_ESP32;
    out[p++] = LB_CMD_BUS;
    for (int i = 0; i < 4 + dlen; i++) {
        uint8_t v = body[i];
        if (v >= LB_ESC) {
            out[p++] = LB_ESC;
            out[p++] = (uint8_t)(v - LB_ESC);
        } else {
            out[p++] = v;
        }
    }
    out[p++] = 0xFD;
    (void)link_civ_send_raw(out, p);
}

/* ---- Estado general SDR Bus ---- */
static volatile uint8_t s_decoder_id  = 0; /* 0=ninguno, 1=LoRa, 2=APRS, 3=AIS, 4=RS41 */
static uint8_t  s_squelch_db  = 0; /* dB sobre ruido, 0 = quitado */
static volatile uint8_t s_audio_qual  = 0; /* 0=off, 1=2bit/30ms, 2=4bit/15ms */
static volatile int64_t s_audio_ka_us = 0; /* keepalive 5s de 0x79 */
static uint16_t s_aud_drops   = 0;
static uint8_t  s_aud_seq     = 0;

/* ---- Espectro congelado 0x73 (224 casillas 4-bit en 2 trozos de 112) ---- */
static uint8_t s_spec_sweep_num = 0;
static uint8_t s_sql_abierto = 1;
static int8_t  s_spec_sig = -95, s_spec_noise = -95, s_spec_base = -98;
static uint8_t s_spec_step_qdb = 8;
static uint8_t s_spec_packed[112]; /* 224 casillas de 4 bits (0..14, nunca 15) */

static void pack_224_bins(const float bins224[224], int8_t sig_db, int8_t noise_db,
                          int8_t *out_base, uint8_t *out_step_qdb, uint8_t out_packed[112])
{
    float pk = -120.0f;
    for (int i = 0; i < 224; i++) if (bins224[i] > pk) pk = bins224[i];
    int base = (int)noise_db - 3;
    if (base < -120) base = -120;
    if (base > 0) base = 0;
    float span = pk - (float)base;
    if (span < 14.0f) span = 14.0f;
    /* 14 niveles -> step en cuartos de dB (4..20 = 1..5 dB/nivel) */
    int qdb = (int)ceilf((span * 4.0f) / 14.0f);
    if (qdb < 4) qdb = 4;
    if (qdb > 20) qdb = 20;
    *out_base = (int8_t)base;
    *out_step_qdb = (uint8_t)qdb;

    float inv_step = 4.0f / (float)qdb;
    for (int i = 0; i < 112; i++) {
        int v0 = (int)((bins224[i * 2]     - (float)base) * inv_step + 0.5f);
        int v1 = (int)((bins224[i * 2 + 1] - (float)base) * inv_step + 0.5f);
        if (v0 < 0) v0 = 0; else if (v0 > 14) v0 = 14; /* NUNCA 15! */
        if (v1 < 0) v1 = 0; else if (v1 > 14) v1 = 14;
        out_packed[i] = (uint8_t)((v0 << 4) | v1);
    }
    (void)sig_db;
}

static void freeze_spectrum_0x73(void)
{
    static float fft256[256], b224[224];      /* fuera de la pila: la tarea que llama tenia 4 KB y reventaba */
    int8_t sig = -95, noise = -95;
    link_rtlsdr_get_fft_snapshot(fft256, &sig, &noise);
    /* Quitar 16 casillas de cada lado -> 224 casillas (16..239), interpolar DC central (127, 128) */
    for (int i = 0; i < 224; i++) b224[i] = fft256[16 + i];
    float dc_interp = 0.5f * (b224[110] + b224[113]);
    b224[111] = dc_interp;
    b224[112] = dc_interp;

    s_spec_sig = sig = link_rtlsdr_channel_db();
    s_spec_noise = noise;
    if (++s_spec_sweep_num == 0 || s_spec_sweep_num > 250) s_spec_sweep_num = 1;
    pack_224_bins(b224, sig, noise, &s_spec_base, &s_spec_step_qdb, s_spec_packed);
}

/* ---- Cola FIFO de 32 eventos decodificados (0x74) ---- */
#define SDR_EV_CAP 32
typedef struct {
    uint16_t seq;
    uint8_t  type;
    int8_t   sig_dbm;
    int8_t   snr_qdb;
    int16_t  err_10hz;
    int64_t  ts_us;
    uint8_t  len;
    uint8_t  data[255];
} sdr_event_t;

static sdr_event_t      *s_ev_ring = NULL;      /* en PSRAM */
static uint16_t          s_ev_last_seq = 0;
static SemaphoreHandle_t s_ev_mux = NULL;

void link_sdr_bus_push_event(uint8_t type, int8_t sig_dbm, int8_t snr_qdb,
                             int16_t err_10hz, const uint8_t *payload, uint8_t len)
{
    if (!s_ev_mux || !s_ev_ring || !payload || len == 0) return;
    if (xSemaphoreTake(s_ev_mux, pdMS_TO_TICKS(20)) != pdTRUE) return;
    if (++s_ev_last_seq == 0) s_ev_last_seq = 1;
    sdr_event_t *e = &s_ev_ring[s_ev_last_seq % SDR_EV_CAP];
    e->seq = s_ev_last_seq;
    e->type = type;
    e->sig_dbm = sig_dbm;
    e->snr_qdb = snr_qdb;
    e->err_10hz = err_10hz;
    e->ts_us = esp_timer_get_time();
    e->len = len;
    memcpy(e->data, payload, len);
    xSemaphoreGive(s_ev_mux);
}

static void on_rds_event(uint16_t pi, uint8_t pty, const char ps[8], const char *rt)
{
    /* Formato RDS contrato 13: PI u16, tipo u8, 8 letras nombre, hasta 64 de texto */
    uint8_t buf[2 + 1 + 8 + 64];
    memcpy(buf, &pi, 2);
    buf[2] = pty;
    memcpy(buf + 3, ps, 8);
    size_t rtlen = rt ? strnlen(rt, 64) : 0;
    if (rtlen > 0) memcpy(buf + 11, rt, rtlen);
    int8_t sig = -60, noise = -90;
    link_rtlsdr_get_fft_snapshot(NULL, &sig, &noise);
    sig = link_rtlsdr_channel_db();
    int snr4 = (int)(sig - noise) * 4;
    if (snr4 > 127) snr4 = 127; else if (snr4 < -128) snr4 = -128;
    link_sdr_bus_push_event(6, sig, (int8_t)snr4, 0, buf, (uint8_t)(11 + rtlen));
}

/* ---- Sonido a 8 kHz para la orden 78 ---- */
#define BUS_AUD_RING_N 4096      /* medio segundo */
static int16_t *s_aud_ring = NULL;      /* en PSRAM */
static volatile uint32_t s_aud_w = 0, s_aud_r = 0;
static Adp      s_adp_state = {0, 0};
static inline uint32_t aud_hay(void) { return (s_aud_w - s_aud_r) & (BUS_AUD_RING_N - 1); }

/* De la frecuencia que sea a 8 kHz, con paso bajo a 3,4 kHz: un filtro con 33 posiciones entre muestra y muestra */
#define REM_F 33
typedef struct { uint32_t hz, acu, p; int n; float *h; float z[256]; } rem_t;
static rem_t *s_rem_sdr, *s_rem_rad;
static void rem_pon(rem_t *m, uint32_t hz)
{
    if (m->hz == hz || !m->h) return;
    m->hz = hz; m->acu = m->p = 0; memset(m->z, 0, sizeof m->z);
    int n = (int)(hz / 360u) | 1; if (n > 139) n = 139;
    if (n < 21) n = 21;
    m->n = n;
    const float fc = (hz < 9000u ? .42f * (float)hz : 3600.0f) / (float)hz, c = (float)(n - 1) * .5f;
    for (int f = 0; f < REM_F; f++) {
        float s = 0, *const h = m->h + f * 139;
        for (int k = 0; k < n; k++) { const float u = (float)k - c - (float)f / (REM_F - 1), x = 6.2831853f * fc * u, w = 6.2831853f * u / (float)(n + 1); h[k] = (fabsf(u) < 1e-4f ? 1.0f : sinf(x) / x) * (.54f + .46f * cosf(w)); s += h[k]; }
        for (int k = 0; k < n; k++) h[k] /= s;
    }
}
static inline bool rem_mete(rem_t *m, int16_t x, int16_t *o)      /* true: ha salido una muestra */
{
    m->z[m->p++ & 255u] = (float)x; m->acu += 8000u; if (m->acu < m->hz) return false;
    m->acu -= m->hz; uint32_t f = (m->acu * (REM_F - 1) + 4000u) / 8000u; if (f >= REM_F) f = REM_F - 1;
    const float *const h = m->h + f * 139u; float s = 0; uint32_t q = m->p - 1u;
    for (int k = 0; k < m->n; k++) s += m->z[q-- & 255u] * h[k];
    *o = (int16_t)(s > 32000.0f ? 32000.0f : s < -32000.0f ? -32000.0f : s); return true;
}

static void on_sdr_pcm_16k(const int16_t *pcm, int count)
{
    if (s_audio_qual == 0 || !s_aud_ring || !s_rem_sdr || link_radio_activa()) return;
    rem_pon(s_rem_sdr, 16000);
    for (int i = 0; i < count; i++) {
        int16_t v; if (!rem_mete(s_rem_sdr, s_sql_abierto ? pcm[i] : 0, &v)) continue;
        const uint32_t nxt = (s_aud_w + 1) & (BUS_AUD_RING_N - 1);
        if (nxt == s_aud_r) continue;      /* lleno: el que manda ya recorta */
        s_aud_ring[s_aud_w] = v; s_aud_w = nxt;
    }
}

/* El sonido de la radio de Internet. Espera a que haya sitio: el ritmo lo lleva el cable. false: hay otra orden */
bool link_sdr_bus_pcm(const int16_t *pcm, int n, uint32_t hz, const volatile uint32_t *gen, uint32_t g)
{
    if (!s_aud_ring || !s_rem_rad || hz < 7000 || hz > 50000) return false;
    if (!s_audio_qual) { vTaskDelay(pdMS_TO_TICKS((uint32_t)n * 1000u / hz)); return *gen == g; }      /* nadie escucha: pasa el tiempo */
    rem_pon(s_rem_rad, hz);
    for (int i = 0; i < n; i++) {
        int16_t v; if (!rem_mete(s_rem_rad, pcm[i], &v)) continue;
        const uint32_t nxt = (s_aud_w + 1) & (BUS_AUD_RING_N - 1);
        while (nxt == s_aud_r) { if (*gen != g) return false; if (!s_audio_qual) return true; vTaskDelay(pdMS_TO_TICKS(8)); }
        s_aud_ring[s_aud_w] = v; s_aud_w = nxt;
    }
    return *gen == g;
}

/* ---- Descodificadores (77) ---- */
typedef struct { uint32_t hz, bw; uint8_t sf, sync, tipo; } lora_pide_t;
static lora_pide_t       s_lo_pide;
static volatile uint32_t s_lo_gen = 0;
static volatile bool     s_lo_si = false;
static lora_rx_t *volatile s_lo = NULL;
static volatile bool     s_iq_dentro = false;
static uint8_t           s_lo_tipo = 1;
static volatile uint32_t s_deco_hz = 0;

static int a_dbm(float dbfs)      /* aproximado: la escala entera del receptor son unos -10 dBm sin ganancia */
{
    link_rtlsdr_status_t st; link_rtlsdr_get_status(&st);
    const float v = dbfs - 10.0f - (st.gain_tenth_db < 0 ? 40.0f : (float)st.gain_tenth_db * .1f);
    return v < -127.0f ? -127 : v > 20.0f ? 20 : (int)v;
}
static void on_iq(const uint8_t *iq, size_t pares)
{
    link_rtlsdr_status_t st;
    s_iq_dentro = true;
    lora_rx_t *const l = s_lo;
    const uint8_t d = s_decoder_id;
    if (d == 1) { if (l) lora_mete(l, iq, pares); }
    else if (d) { link_rtlsdr_get_status(&st); if (st.sample_rate == DECO_FS) deco_mete(iq, pares); }
    s_iq_dentro = false;
}
static void on_lora(const lora_msg_t *m, void *ctx)
{
    (void)ctx; int q = (int)(m->snr_db * 4.0f); q = q > 127 ? 127 : q < -128 ? -128 : q;
    link_sdr_bus_push_event(s_lo_tipo, (int8_t)a_dbm(m->pot_db), (int8_t)q, (int16_t)(m->err_hz * .1f), m->d, m->len);
    ESP_LOGI(TAG, "LoRa: %u octetos, SNR %d dB, error %d Hz", m->len, q / 4, (int)m->err_hz);
}
static void on_deco(int cual, const uint8_t *d, int n, float err)
{
    int8_t noise; link_rtlsdr_get_fft_snapshot(NULL, NULL, &noise);
    const int sig = link_rtlsdr_channel_db(); int q = (sig - noise) * 4; q = q > 127 ? 127 : q < -128 ? -128 : q;
    link_sdr_bus_push_event(cual == DECO_APRS ? 4 : cual == DECO_AIS ? 5 : 7, (int8_t)a_dbm((float)sig), (int8_t)q, (int16_t)(err * .1f), d, (uint8_t)(n > 255 ? 255 : n));
}
static void *lo_mem(size_t n, bool rapida)
{
    if (rapida && n <= 8192 && heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > n + 6144) return heap_caps_calloc(1, n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    return heap_caps_calloc(1, n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}
static void lo_suelta(void *p) { heap_caps_free(p); }
static void lora_task(void *arg)      /* quien crea y borra el lector es siempre esta tarea */
{
    (void)arg; uint32_t gen = 0, vueltas = 0; int64_t cuenta = 0;
    for (;;) {
        if (gen != s_lo_gen) {
            gen = s_lo_gen; lora_rx_t *const v = s_lo; s_lo = NULL;
            do vTaskDelay(pdMS_TO_TICKS(5)); while (s_iq_dentro);
            if (v) lora_borra(v);
            if (s_lo_si) {
                const lora_cfg_t c = { .fs = 300000, .bw = s_lo_pide.bw, .rf_hz = s_lo_pide.hz, .sf = s_lo_pide.sf, .sync = s_lo_pide.sync, .cb = on_lora, .pide = lo_mem, .suelta = lo_suelta };
                s_lo_tipo = s_lo_pide.tipo; s_lo = lora_nuevo(&c);
                ESP_LOGI(TAG, "LoRa %lu Hz, %lu Hz, SF%u: %s", (unsigned long)c.rf_hz, (unsigned long)c.bw, c.sf, s_lo ? "escuchando" : "no cabe");
            }
        }
        lora_rx_t *const l = s_lo;
        if (!l || !lora_busca(l)) { vTaskDelay(pdMS_TO_TICKS(l ? 6 : 50)); vueltas = 0; }
        else if (++vueltas >= 32) { vueltas = 0; vTaskDelay(1); }
        if (l && esp_timer_get_time() - cuenta > 20000000LL) {
            lora_cuenta_t k; lora_cuenta(l, &k); cuenta = esp_timer_get_time();
            ESP_LOGI(TAG, "LoRa: preambulos %lu, sincronias %lu, cabeceras %lu, buenas %lu, malas %lu, perdidas %lu", (unsigned long)k.preambulos, (unsigned long)k.sincronias, (unsigned long)k.cabeceras, (unsigned long)k.buenas, (unsigned long)k.malas, (unsigned long)k.perdidas);
        }
    }
}
static void deco_quita(void) { s_decoder_id = 0; link_rtlsdr_set_iq_callback(NULL, false); deco_pon(DECO_NADA, NULL); s_lo_si = false; s_lo_gen++; }
static void deco_mas(uint8_t d)
{
    if (d == 1) { s_lo_si = true; s_lo_gen++; } else { s_lo_si = false; s_lo_gen++; deco_pon(d, on_deco); }
    s_decoder_id = d; link_rtlsdr_status_t st; link_rtlsdr_get_status(&st); s_deco_hz = st.freq_hz; link_rtlsdr_set_iq_callback(on_iq, d == 1 || d == 3);
}

/* ---- Barrido ancho 0x75 / 0x76 (Looking Glass) ---- */
static volatile bool     s_sweep_active = false;
static volatile uint32_t s_sweep_f0 = 0, s_sweep_f1 = 0;
static float            *s_sweep_bins = NULL;
static uint8_t           s_sweep_packed[112];
static struct { uint8_t num, step, pack[112]; int8_t sig, noise, base; } s_sw_leido;      /* el que se esta leyendo: el barrido sigue por detras */
static uint8_t           s_sweep_num = 0;
static int8_t            s_sweep_sig = -95, s_sweep_noise = -95, s_sweep_base = -98;
static uint8_t           s_sweep_step_qdb = 8;

/* Con sonido, el espectro espera a que no haya sonido pendiente: el cable no da para los dos sin turnos, y la radio aguanta 400 ms */
static struct { volatile bool hay; uint8_t ord, seq, d[63]; int64_t us; } s_espera;
static void manda_espectro(uint8_t ord, uint8_t seq, const uint8_t *d)
{
    if (!s_audio_qual || !aud_hay() || s_pr_quien) { send_bus_frame(ord, seq, d, 63); return; }
    s_espera.hay = false; s_espera.ord = ord; s_espera.seq = seq; memcpy(s_espera.d, d, 63); s_espera.us = esp_timer_get_time(); s_espera.hay = true;
}

/* ---- El espectro seguido (7E): sale solo, en tramas 78, en los huecos del sonido ----
 * 0: numero (4 bits), aumento (3) y si va una mitad sola; 1 y 2: senal y ruido; 3: 80 hex, mitad (1), barrido (2) y paso - 4 (x 4); 4: base; 5 a 7: frecuencia / 128; luego 112 casillas, las pares o las impares */
static volatile uint8_t s_ch_que = 0, s_ch_aum = 0;
static volatile int64_t s_ch_us = 0;
static uint32_t         s_ch_tramas = 0;
static bool chorro(int q, int64_t now)
{
    static uint8_t pack[112], num, paso, queda, mitad, aum, clase, sw; static int8_t base, sig, noi; static uint32_t cual, hz; static float *b;
    if (!b) { b = heap_caps_malloc(256 * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); if (!b) return false; }
    if (now - link_civ_last_tx_us() < 13000) return false;
    if (!queda) {
        if (s_ch_que == 2) {
            if (!s_sweep_num || sw == s_sweep_num) return false;
            sw = s_sweep_num; memcpy(pack, s_sweep_packed, 112); base = s_sweep_base; paso = s_sweep_step_qdb; sig = s_sweep_sig; noi = s_sweep_noise; hz = s_sweep_f0 / 2u + s_sweep_f1 / 2u; aum = 0; queda = 2; mitad = 0;
        } else {
            float ns; if (!link_rtlsdr_seguido_lee(&cual, b, &ns, &hz, &aum)) return false;
            float *const x = b + 16; x[111] = x[112] = .5f * (x[110] + x[113]);
            int8_t rn; link_rtlsdr_get_fft_snapshot(NULL, NULL, &rn); sig = link_rtlsdr_channel_db(); noi = rn;
            pack_224_bins(x, sig, (int8_t)ns, &base, &paso, pack); queda = q == 2 ? 1 : 2; mitad = q == 2 ? mitad ^ 1 : 0; sw = 0;
        }
        clase = s_ch_que; num = (num + 1) & 15;
    }
    uint8_t t[64]; const bool sola = clase == 1 && queda == 1 && q == 2;
    t[0] = (uint8_t)(num | aum << 4 | (sola ? 0x80 : 0)); t[1] = (uint8_t)sig; t[2] = (uint8_t)noi; t[3] = (uint8_t)(0x80 | mitad | (clase == 2 ? 2 : 0) | (paso - 4) << 2); t[4] = (uint8_t)base;
    const uint32_t f = (hz + 64u) >> 7; t[5] = (uint8_t)f; t[6] = (uint8_t)(f >> 8); t[7] = (uint8_t)(f >> 16);
    for (int i = 0; i < 56; i++) { const uint8_t a = pack[2 * i], c = pack[2 * i + 1]; t[8 + i] = mitad ? (uint8_t)((a & 15) << 4 | (c & 15)) : (uint8_t)((a & 0xF0) | c >> 4); }
    send_bus_frame(LB_ORD_SDR_AUDIO_PUSH, 0, t, 64); s_ch_tramas++;
    if (--queda) mitad = 1;
    return true;
}

/* ---- Mandar el sonido (78) y mover el barrido (75) ---- */
static uint32_t s_tramas;
void link_sdr_bus_cuenta(link_sdr_bus_cuenta_t *o) { *o = (link_sdr_bus_cuenta_t){ .tramas = s_tramas, .espectros = s_ch_tramas, .recortadas = s_aud_drops, .en_cola = aud_hay(), .fuente_radio = link_radio_activa(), .calidad = s_audio_qual, .deco = s_decoder_id, .sucesos = s_ev_last_seq }; }
static void manda_sonido(int q)
{
    s_tramas++;
    uint8_t pkt[64]; const int need = q == 2 ? 120 : 240; static int16_t m[240];
    for (int i = 0; i < need; i++) { m[i] = s_aud_ring[s_aud_r]; s_aud_r = (s_aud_r + 1) & (BUS_AUD_RING_N - 1); }
    s_adp_state.v = m[0]; pkt[0] = s_aud_seq++; pkt[1] = (uint8_t)m[0]; pkt[2] = (uint8_t)((uint16_t)m[0] >> 8); pkt[3] = (uint8_t)s_adp_state.i;
    for (int k = 0, i = 0; k < 60; k++) {
        uint32_t b = 0;
        if (q == 2) { b = Adp_De4(&s_adp_state, m[i]); b |= Adp_De4(&s_adp_state, m[i + 1]) << 4; i += 2; }
        else for (int j = 0; j < 4; j++) b |= Adp_De2(&s_adp_state, m[i++]) << (2 * j);
        pkt[4 + k] = (uint8_t)b;
    }
    send_bus_frame(LB_ORD_SDR_AUDIO_PUSH, 0, pkt, 64);
}
static void barre(int64_t now)      /* un salto detras de otro, sin parar el sonido */
{
    static uint32_t f, era0, era1, paso; static int64_t hasta, dicho; static float *fft, ruido; static uint8_t *vista; static uint8_t vuelta;
    if (!fft) { fft = heap_caps_malloc(256 * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); vista = heap_caps_calloc(224, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
    if (!fft || !vista || !s_sweep_bins) return;
    const uint32_t f0 = s_sweep_f0, f1 = s_sweep_f1, span = f1 - f0;
    if (f0 != era0 || f1 != era1) {
        era0 = f0; era1 = f1; f = 0; s_sweep_num = 0; vuelta = 0; memset(vista, 0, 224);
        /* Lo muy ancho no se mira entero, que serian minutos: dos miradas por casilla, y en cada vuelta en otro sitio */
        paso = span / 448u; if (paso < 200000u) paso = 200000u;
    }
    if (f) {
        float ns;
        if (link_rtlsdr_barrido_mide(f, fft, &ns)) {
            link_rtlsdr_status_t st; link_rtlsdr_get_status(&st); ruido = vuelta == 1 && f < f0 + paso ? ns : ruido + (ns - ruido) * .05f;
            for (int k = 16; k < 240; k++) {
                const int64_t h = (int64_t)f + ((int64_t)(k - 128) * (int64_t)st.sample_rate) / 256; if (h < f0 || h >= f1) continue;
                const int i = (int)(((uint64_t)(h - f0) * 224ULL) / span); if (i < 0 || i > 223) continue;
                if (vista[i] != vuelta) { s_sweep_bins[i] = vista[i] && paso > 200000u && s_sweep_bins[i] - 3.0f > fft[k] ? s_sweep_bins[i] - 3.0f : fft[k]; vista[i] = vuelta; }      /* en lo ancho, lo de la vuelta anterior se va borrando poco a poco */
                else if (fft[k] > s_sweep_bins[i]) s_sweep_bins[i] = fft[k];
            }
        } else if (now < hasta) return;      /* si no llega la medida, se sigue con el salto siguiente */
        f += paso;
    }
    const bool fin = f >= f1 + paso / 2u;
    if (f && (fin || now - dicho > 1200000LL)) {      /* se ensena segun se va midiendo */
        static float b[224]; float mx = -120.0f, u = ruido; dicho = now;
        for (int i = 0; i < 224; i++) { if (vista[i]) u = s_sweep_bins[i]; else if (span / 224u > 1500u) u = ruido; b[i] = u; if (u > mx) mx = u; }
        s_sweep_sig = (int8_t)mx; s_sweep_noise = (int8_t)ruido;
        pack_224_bins(b, s_sweep_sig, s_sweep_noise, &s_sweep_base, &s_sweep_step_qdb, s_sweep_packed);
        s_sweep_num = (uint8_t)(s_sweep_num >= 250 ? 1 : s_sweep_num + 1);
    }
    if (!f || fin) {
        if (++vuelta == 0) vuelta = 1;
        if (!dicho || !f) dicho = now;
        f = f0 + 100000u + (paso > 200000u ? (uint32_t)((uint64_t)paso * ((vuelta * 159u) & 255u) >> 8) : 0u);
    }
    link_rtlsdr_set_freq(f); hasta = now + 250000;
}
static volatile int64_t s_rad_us = 0, s_sdr_us = 0;      /* la ultima orden de la radio de Internet y la ultima del receptor */
static void sdr_bus_worker_task(void *arg)
{
    (void)arg; int64_t ult = 0, toca = 0;
    for (;;) {
        const int64_t now = esp_timer_get_time();
        if (s_audio_qual && now - s_audio_ka_us > 5000000LL) s_audio_qual = 0;
        link_civ_set_sound(s_audio_qual && now - ult < 1500000LL);
        if (s_ch_que && (now - s_ch_us > 5000000LL || link_radio_activa())) s_ch_que = 0;
        link_rtlsdr_seguido(s_ch_que == 1, s_ch_aum); link_civ_set_flujo(s_ch_que != 0);
        if (link_radio_activa() && now - s_rad_us > 15000000LL) link_radio_para();      /* la app se ha ido sin despedirse */
        if (s_decoder_id && now - s_sdr_us > 60000000LL) deco_quita();
        if (s_decoder_id) { link_rtlsdr_status_t st; link_rtlsdr_get_status(&st); if (st.freq_hz != s_deco_hz && (s_decoder_id == 1 || s_decoder_id == 3 || st.demod != SDR_DEMOD_NFM)) deco_quita(); }      /* la web se lo ha llevado a otro sitio */
        if (s_sweep_active && now - s_sdr_us > 5000000LL) s_sweep_active = false;
        { int8_t ns; link_rtlsdr_get_fft_snapshot(NULL, NULL, &ns); s_sql_abierto = !s_squelch_db || link_rtlsdr_channel_db() - ns >= (int)s_squelch_db; }

        const int q = s_audio_qual;
        if (s_espera.hay && (!q || aud_hay() < (q == 2 ? 120u : 240u) || now - s_espera.us > 250000LL)) {
            s_espera.hay = false; send_bus_frame(s_espera.ord, s_espera.seq, s_espera.d, 63); continue;
        }
        if (q && s_aud_ring) {
            const uint32_t need = q == 2 ? 120u : 240u, hay = aud_hay();
            if (!link_radio_activa() && hay > need * 2u + 1200u) { s_aud_r = (s_aud_r + (hay - need * 2u)) & (BUS_AUD_RING_N - 1); s_aud_drops = (uint16_t)(s_aud_drops + (hay - need * 2u) / need); }      /* el cable no ha dado abasto: a lo de ahora */
            else if (hay >= need && now - link_civ_last_tx_us() >= 13000 && (!link_radio_activa() || now >= toca)) {
                /* La radio de Internet tiene todo el sonido esperando: el paso lo marca el reloj, con 90 ms de adelanto para llenar la cola de la radio */
                toca = (toca < now - 90000 ? now - 90000 : toca) + need * 125;
                manda_sonido(q); ult = now; continue;
            }
        }
        if (s_ch_que && !s_espera.hay) {
            /* Cada trama ocupa 13 ms y las de sonido salen cada 15 o cada 30: cabe una de estas cuando no hay sonido esperando. La que se retrasa se recupera en las siguientes */
            if ((!q || (aud_hay() < (q == 2 ? 120u : 240u) && (!link_radio_activa() || now < toca))) && chorro(q, now)) continue;
        }
        link_rtlsdr_barrido(s_sweep_active);
        if (s_sweep_active && s_sweep_f1 > s_sweep_f0) barre(now);
        vTaskDelay(q ? 1 : pdMS_TO_TICKS(5));
    }
}

/* ---- Manejador de órdenes LINCE-BUS 0x70..0x7F ---- */
bool link_sdr_bus_handle_frame(uint8_t ord, uint8_t seq, const uint8_t *d, uint8_t dlen)
{
    if (ord < 0x70 || ord > 0x7F) return false;
    if ((ord >= 0x7A && ord != LB_ORD_SDR_FLUJO) || (ord == LB_ORD_SDR_AUDIO && link_radio_activa())) s_rad_us = esp_timer_get_time();
    else { s_sdr_us = esp_timer_get_time(); if (!link_radio_activa()) link_rtlsdr_touch_bus_active(); }      /* con la radio de Internet, el receptor descansa */

    uint8_t rsp[64];
    memset(rsp, 0, sizeof(rsp));

    switch (ord) {
    case LB_ORD_SDR_STATUS: {
        link_rtlsdr_status_t st;
        link_rtlsdr_get_status(&st);
        int8_t sig = -95, noise = -95;
        link_rtlsdr_get_fft_snapshot(NULL, &sig, &noise);
        sig = link_rtlsdr_channel_db();
        uint8_t bits = (st.streaming ? 0x01 : 0) |
                       (st.tuner_r820t ? 0x02 : 0) |
                       (st.bias_t ? 0x04 : 0) |
                       (st.wfm_stereo ? 0x08 : 0) |
                       (st.tcp_client ? 0x10 : 0) |
                       (link_rtlsdr_has_web_client() ? 0x20 : 0);
        uint16_t caps = 0x01FF; /* espectro, barrido, sonido, LoRa, RDS, APRS, AIS, radiosondas y espectro seguido */
        int16_t gain16 = (int16_t)st.gain_tenth_db;
        int16_t ppm16  = (int16_t)st.ppm;

        rsp[0] = st.connected ? SB_OK : SB_NODEV;
        rsp[1] = 1; /* versión del contrato: 1 */
        rsp[2] = bits;
        rsp[3] = st.direct_sampling;
        rsp[4] = st.demod;
        rsp[5] = s_decoder_id;
        memcpy(rsp + 6,  &st.freq_hz, 4);
        memcpy(rsp + 10, &st.sample_rate, 4);
        memcpy(rsp + 14, &st.bw_hz, 4);
        memcpy(rsp + 18, &gain16, 2);
        memcpy(rsp + 20, &ppm16, 2);
        rsp[22] = (uint8_t)sig;
        rsp[23] = (uint8_t)noise;
        memcpy(rsp + 24, &caps, 2);
        memcpy(rsp + 26, &s_ev_last_seq, 2);
        memcpy(rsp + 28, &s_aud_drops, 2);
        rsp[30] = s_sql_abierto;
        rsp[31] = 0;
        send_bus_frame(ord, seq, rsp, 32);
        return true;
    }

    case LB_ORD_SDR_TUNE: {
        if (dlen < 9) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint32_t hz = 0, bw = 0;
        memcpy(&hz, d, 4);
        uint8_t mode = d[4];
        memcpy(&bw, d + 5, 4);
        s_sweep_active = false;
        link_radio_para();      /* el receptor le quita el sitio a la radio de Internet */
        if (s_decoder_id == 1 || s_decoder_id == 3 || (s_decoder_id && mode != SDR_DEMOD_NFM)) deco_quita();
        /* Por debajo de 24 MHz pone entrada directa Q (V3), por encima la quita */
        link_rtlsdr_set_direct_sampling(hz < 24000000UL ? 2 : 0);
        link_rtlsdr_set_demod(mode);
        if (bw > 0) link_rtlsdr_set_bw(bw);
        esp_err_t er = link_rtlsdr_set_freq(hz);
        rsp[0] = (er == ESP_OK) ? SB_OK : SB_BAD;
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_SDR_OPT: {
        if (dlen < 5) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint8_t which = d[0];
        int32_t val = 0;
        memcpy(&val, d + 1, 4);
        esp_err_t er = ESP_OK;
        if      (which == 0) er = link_rtlsdr_set_sample_rate((uint32_t)val);
        else if (which == 1) er = link_rtlsdr_set_gain(val);
        else if (which == 2) er = link_rtlsdr_set_bias_t(val != 0);
        else if (which == 3) er = link_rtlsdr_set_direct_sampling((uint8_t)val);
        else if (which == 4) er = link_rtlsdr_set_ppm(val);
        else if (which == 5) er = link_rtlsdr_set_offset(val);
        else if (which == 6) s_squelch_db = (val <= 0) ? 0 : (val > 60 ? 60 : (uint8_t)val);
        else if (which == 7) er = link_rtlsdr_set_deemph((uint8_t)val);
        else er = ESP_ERR_INVALID_ARG;
        rsp[0] = (er == ESP_OK) ? SB_OK : SB_BAD;
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_SDR_SPECTRUM: {
        if (dlen < 2) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        link_rtlsdr_status_t st; link_rtlsdr_get_status(&st);
        if (!st.connected) { rsp[0] = SB_NODEV; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint8_t chunk = d[0], req_sw = d[1];
        if (chunk > 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (chunk == 0) {
            freeze_spectrum_0x73();
        } else if (req_sw != s_spec_sweep_num) {
            rsp[0] = SB_NOMORE; send_bus_frame(ord, seq, rsp, 1); return true;
        }
        rsp[0] = SB_OK;
        rsp[1] = s_spec_sweep_num;
        rsp[2] = chunk;
        rsp[3] = (uint8_t)s_spec_sig;
        rsp[4] = (uint8_t)s_spec_noise;
        rsp[5] = (uint8_t)s_spec_base;
        rsp[6] = s_spec_step_qdb;
        memcpy(rsp + 7, s_spec_packed + (chunk * 56), 56);
        manda_espectro(ord, seq, rsp);
        return true;
    }

    case LB_ORD_SDR_EVENT: {
        if (dlen < 3) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint16_t want = 0; memcpy(&want, d, 2);
        uint8_t off = d[2];
        static sdr_event_t found;
        bool ok = false;
        if (s_ev_ring && xSemaphoreTake(s_ev_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
            uint16_t best = 0xFFFF;
            for (int i = 0; i < SDR_EV_CAP; i++) {
                if (s_ev_ring[i].seq >= want && s_ev_ring[i].seq > 0 && s_ev_ring[i].seq <= best) {
                    best = s_ev_ring[i].seq;
                    found = s_ev_ring[i];
                    ok = true;
                }
            }
            xSemaphoreGive(s_ev_mux);
        }
        if (!ok || off > found.len) { rsp[0] = SB_NOMORE; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint16_t age_s = (uint16_t)((esp_timer_get_time() - found.ts_us) / 1000000LL);
        uint8_t chunk = (uint8_t)(found.len - off);
        if (chunk > 53) chunk = 53;
        rsp[0] = SB_OK;
        memcpy(rsp + 1, &found.seq, 2);
        rsp[3] = found.type;
        rsp[4] = (uint8_t)found.sig_dbm;
        rsp[5] = (uint8_t)found.snr_qdb;
        memcpy(rsp + 6, &found.err_10hz, 2);
        memcpy(rsp + 8, &age_s, 2);
        rsp[10] = found.len;
        if (chunk > 0) memcpy(rsp + 11, found.data + off, chunk);
        send_bus_frame(ord, seq, rsp, (uint8_t)(11 + chunk));
        return true;
    }

    case LB_ORD_SDR_SWEEP: {
        if (dlen < 8) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint32_t f0 = 0, f1 = 0;
        memcpy(&f0, d, 4); memcpy(&f1, d + 4, 4);
        if (f1 <= f0 || f0 < 500000UL || f1 > 1766000000UL) {
            rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true;
        }
        s_sweep_f0 = f0; s_sweep_f1 = f1; s_sweep_active = true;
        rsp[0] = SB_OK;
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_SDR_SWEEP_READ: {
        if (dlen < 2) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint8_t chunk = d[0];
        if (chunk > 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (s_sweep_num == 0) { rsp[0] = SB_WAIT; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (!chunk) { s_sw_leido.num = s_sweep_num; s_sw_leido.step = s_sweep_step_qdb; s_sw_leido.sig = s_sweep_sig; s_sw_leido.noise = s_sweep_noise; s_sw_leido.base = s_sweep_base; memcpy(s_sw_leido.pack, s_sweep_packed, 112); }
        else if (d[1] != s_sw_leido.num) { rsp[0] = SB_NOMORE; send_bus_frame(ord, seq, rsp, 1); return true; }
        rsp[0] = SB_OK;
        rsp[1] = s_sw_leido.num;
        rsp[2] = chunk;
        rsp[3] = (uint8_t)s_sw_leido.sig;
        rsp[4] = (uint8_t)s_sw_leido.noise;
        rsp[5] = (uint8_t)s_sw_leido.base;
        rsp[6] = s_sw_leido.step;
        memcpy(rsp + 7, s_sw_leido.pack + (chunk * 56), 56);
        manda_espectro(ord, seq, rsp);
        return true;
    }

    case LB_ORD_SDR_DECODER: {
        if (dlen < 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        const uint8_t dec = d[0];
        link_rtlsdr_status_t st; link_rtlsdr_get_status(&st);
        uint32_t hz = DECO_AIS_HZ, bw = 0; if (dlen >= 5) memcpy(&hz, d + 1, 4);
        rsp[0] = SB_OK;
        if (dec == 0) deco_quita();
        else if (dec > 4 || (dec == 1 && dlen < 13) || ((dec == 2 || dec == 4) && dlen < 5) || hz < 500000UL || hz > 1766000000UL) rsp[0] = SB_BAD;
        else if (!st.connected) rsp[0] = SB_NODEV;
        else {
            if (dec == 1) {
                memcpy(&bw, d + 5, 4); const uint8_t sf = d[9], tipo = d[12];
                if (sf < 7 || sf > 12 || tipo < 1 || tipo > 3 || bw < 7800) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
                if (bw > 280000) { deco_quita(); rsp[0] = SB_ERR; send_bus_frame(ord, seq, rsp, 1); return true; }      /* no cabe en el USB de esta placa */
                if (s_decoder_id == 1 && s_lo_pide.hz == hz && s_lo_pide.bw == bw && s_lo_pide.sf == sf && s_lo_pide.sync == d[11] && s_lo_pide.tipo == tipo && st.freq_hz == hz) { send_bus_frame(ord, seq, rsp, 1); return true; }
                s_lo_pide = (lora_pide_t){ .hz = hz, .bw = bw, .sf = sf, .sync = d[11], .tipo = tipo };
            } else if (dec == 3) hz = DECO_AIS_HZ;
            s_sweep_active = false; link_radio_para();
            link_rtlsdr_set_direct_sampling(hz < 24000000UL ? 2 : 0);
            link_rtlsdr_set_demod(dec == 1 || dec == 3 ? SDR_DEMOD_RAW : SDR_DEMOD_NFM);
            link_rtlsdr_set_sample_rate(dec == 1 ? 300000UL : DECO_FS);
            link_rtlsdr_set_bw(dec == 1 ? bw : dec == 3 ? 100000UL : 12500UL);
            link_rtlsdr_set_freq(hz);
            deco_mas(dec);
        }
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_SDR_FLUJO: {
        if (dlen < 2 || d[0] > 2 || d[1] > 3) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        { link_config_t ts; link_get_config(&ts); if (d[0] && ts.baud < 115200) { s_ch_que = 0; rsp[0] = SB_ERR; send_bus_frame(ord, seq, rsp, 1); return true; } }
        s_ch_aum = d[1]; s_ch_us = esp_timer_get_time(); s_ch_que = d[0];
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_SDR_AUDIO: {
        if (dlen < 1 || d[0] > 2) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        { link_config_t ts; link_get_config(&ts); if (d[0] && ts.baud < 115200) { s_audio_qual = 0; rsp[0] = SB_ERR; send_bus_frame(ord, seq, rsp, 1); return true; } }
        if (!s_audio_qual && d[0]) s_aud_r = s_aud_w;
        s_audio_qual = d[0];
        s_audio_ka_us = esp_timer_get_time();
        if (s_audio_qual == 0) { s_aud_r = s_aud_w; }
        rsp[0] = SB_OK;
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_RADIO_FIND: {
        if (!link_net_is_internet_ok()) { rsp[0] = SB_NODEV; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (dlen < 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (d[0] > 2 || dlen < (d[0] == 0 ? 7 : d[0] == 1 ? 3 : 2) || dlen > 41) rsp[0] = SB_BAD;
        else { (void)link_radio_busca(d[0], d + 1, dlen - 1); rsp[0] = SB_ERR; }      /* 2: buscando */
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_RADIO_ROW: {
        radio_fila_t r;
        if (dlen < 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (link_radio_buscando()) { rsp[0] = SB_ERR; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (!link_radio_fila(d[0], &r)) { rsp[0] = SB_NOMORE; send_bus_frame(ord, seq, rsp, 1); return true; }
        rsp[0] = SB_OK;
        rsp[1] = (uint8_t)link_radio_filas();
        memcpy(rsp + 2, r.uuid, 16);
        memcpy(rsp + 18, &r.lat, 2);
        memcpy(rsp + 20, &r.lon, 2);
        rsp[22] = r.kb8; rsp[23] = r.fmt;
        rsp[24] = (uint8_t)r.cc[0]; rsp[25] = (uint8_t)r.cc[1];
        const size_t nlen = strnlen(r.name, 36);
        memcpy(rsp + 26, r.name, nlen);
        send_bus_frame(ord, seq, rsp, (uint8_t)(26 + nlen));
        return true;
    }

    case LB_ORD_RADIO_PLAY: {
        static char url[256]; static uint32_t lleva;
        rsp[0] = SB_OK;
        if (dlen < 1) rsp[0] = SB_BAD;
        else if (d[0] == 0) { link_radio_para(); s_aud_r = s_aud_w; }
        else if (!link_net_is_internet_ok()) rsp[0] = SB_NODEV;
        else if (d[0] == 1 && dlen >= 17) { s_aud_r = s_aud_w; link_radio_pon_id(d + 1); }
        else if (d[0] == 2 && dlen > 3 && (uint32_t)d[1] + dlen - 3u <= d[2]) {      /* a trozos: desde, total y texto */
            if (!d[1]) lleva = 0;
            if (d[1] > lleva) rsp[0] = SB_BAD;
            else {
                memcpy(url + d[1], d + 3, dlen - 3u); lleva = (uint32_t)d[1] + dlen - 3u;
                if (lleva == d[2]) { url[lleva] = 0; if (strncasecmp(url, "http://", 7) && strncasecmp(url, "https://", 8)) rsp[0] = SB_BAD; else { s_aud_r = s_aud_w; link_radio_pon_url(url); } }
            }
        } else rsp[0] = SB_BAD;
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_RADIO_STATE: {
        rsp[0] = SB_OK;
        radio_estado_t e; link_radio_estado(&e);
        rsp[1] = e.marcha; rsp[2] = e.err; rsp[3] = e.reserva;
        memcpy(rsp + 4, &e.kbps, 2);
        const size_t tlen = strnlen(e.titulo, 56);
        memcpy(rsp + 6, e.titulo, tlen);
        send_bus_frame(ord, seq, rsp, (uint8_t)(6 + tlen));
        return true;
    }

    default:
        /* Regla del contrato 13: orden desconocida contesta 0x03, nunca silencio */
        rsp[0] = SB_BAD;
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }
}

int link_sdr_bus_prueba(uint8_t ord, const uint8_t *d, uint8_t n, uint8_t *r)
{
    s_pr_n = 0; s_pr_r = r; s_pr_quien = xTaskGetCurrentTaskHandle();
    (void)link_sdr_bus_handle_frame(ord, 0, d, n); s_pr_quien = NULL; return s_pr_n;
}

esp_err_t link_sdr_bus_init(void)
{
    s_ev_mux = xSemaphoreCreateMutex();
    const uint32_t ps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    s_ev_ring = heap_caps_calloc(SDR_EV_CAP, sizeof *s_ev_ring, ps);
    s_aud_ring = heap_caps_calloc(BUS_AUD_RING_N, sizeof *s_aud_ring, ps);
    s_sweep_bins = heap_caps_calloc(224, sizeof(float), ps);
    s_rem_sdr = heap_caps_calloc(1, sizeof *s_rem_sdr, ps); s_rem_rad = heap_caps_calloc(1, sizeof *s_rem_rad, ps);
    if (!s_ev_ring || !s_aud_ring || !s_sweep_bins || !s_rem_sdr || !s_rem_rad) return ESP_ERR_NO_MEM;
    s_rem_sdr->h = heap_caps_malloc(REM_F * 139 * sizeof(float), ps); s_rem_rad->h = heap_caps_malloc(REM_F * 139 * sizeof(float), ps);
    link_rtlsdr_set_bus_pcm_callback(on_sdr_pcm_16k);
    link_rtlsdr_set_rds_callback(on_rds_event);
    xTaskCreatePinnedToCore(sdr_bus_worker_task, "sdr_bus", 4096, NULL, 7, NULL, 0);
    xTaskCreatePinnedToCoreWithCaps(lora_task, "lora", 12288, NULL, 2, NULL, 0, ps);
    ESP_LOGI(TAG, "Puente LINCE-BUS SDR (0x70..0x7D) + IMA ADPCM 0x78 inicializado");
    return ESP_OK;
}
