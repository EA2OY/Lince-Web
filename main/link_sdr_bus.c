/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Implementación completa del contrato LINCE-BUS SDR (0x70..0x7F)
 * y Radios del Mundo (0x7A..0x7D) para LINCE 7300 v0.9.3 (PANEL 97 / APP SDR / RADIO MUNDO).
 */
#include "link_sdr_bus.h"
#include "link_rtlsdr.h"
#include "link_transport.h"
#include "link_net.h"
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
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "cJSON.h"

static const char *TAG = "SDR_BUS";

/* Códigos de estado del contrato 13 */
#define SB_OK     0x00
#define SB_NODEV  0x01
#define SB_ERR    0x02
#define SB_BAD    0x03
#define SB_NOMORE 0x04
#define SB_WAIT   0x80

/* Envía trama respuesta/push LINCE-BUS (FE FE 94 E8 7F <esc cuerpo> FD) */
static volatile int64_t s_last_bus_tx_us = 0;

static void send_bus_frame(uint8_t ord, uint8_t seq, const uint8_t *data, uint8_t dlen)
{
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
    s_last_bus_tx_us = esp_timer_get_time();
    (void)link_civ_send_raw(out, p);
}

/* ---- Estado general SDR Bus ---- */
static uint8_t  s_decoder_id  = 0; /* 0=ninguno, 1=LoRa, 2=APRS, 3=AIS, 4=RS41 */
static uint8_t  s_squelch_db  = 0; /* dB sobre ruido, 0 = quitado */
static uint8_t  s_audio_qual  = 0; /* 0=off, 1=2bit/30ms, 2=4bit/15ms */
static int64_t  s_audio_ka_us = 0; /* keepalive 5s de 0x79 */
static uint16_t s_aud_drops   = 0;
static uint8_t  s_aud_seq     = 0;

/* ---- Espectro congelado 0x73 (224 casillas 4-bit en 2 trozos de 112) ---- */
static uint8_t s_spec_sweep_num = 0;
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
    float fft256[256];
    int8_t sig = -95, noise = -95;
    link_rtlsdr_get_fft_snapshot(fft256, &sig, &noise);
    /* Quitar 16 casillas de cada lado -> 224 casillas (16..239), interpolar DC central (127, 128) */
    float b224[224];
    for (int i = 0; i < 224; i++) b224[i] = fft256[16 + i];
    float dc_interp = 0.5f * (b224[110] + b224[113]);
    b224[111] = dc_interp;
    b224[112] = dc_interp;

    s_spec_sig = sig;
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
    uint8_t  data[128];
} sdr_event_t;

static sdr_event_t       s_ev_ring[SDR_EV_CAP];
static uint16_t          s_ev_last_seq = 0;
static SemaphoreHandle_t s_ev_mux = NULL;

void link_sdr_bus_push_event(uint8_t type, int8_t sig_dbm, int8_t snr_qdb,
                             int16_t err_10hz, const uint8_t *payload, uint8_t len)
{
    if (!s_ev_mux || !payload || len == 0) return;
    if (len > 128) len = 128;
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
    int snr4 = (int)(sig - noise) * 4;
    if (snr4 > 127) snr4 = 127; else if (snr4 < -128) snr4 = -128;
    link_sdr_bus_push_event(6, sig, (int8_t)snr4, 0, buf, (uint8_t)(11 + rtlen));
}

/* ---- Ring Buffer Audio 8 kHz para push 0x78 (IMA ADPCM 2-bit / 4-bit) ---- */
#define BUS_AUD_RING_N 2048
static int16_t  s_aud_ring[BUS_AUD_RING_N];
static volatile uint32_t s_aud_w = 0, s_aud_r = 0;
static float    s_lpf_y = 0.0f;
static uint8_t  s_dec_tog = 0;
static Adp      s_adp_state = {0, 0};

static void on_sdr_pcm_16k(const int16_t *pcm, int count)
{
    if (s_audio_qual == 0) return;
    /* Filtro paso-bajo ~3.4 kHz @ 16 kHz (alpha = 0.65) + decimación 2:1 -> 8 kHz */
    for (int i = 0; i < count; i++) {
        s_lpf_y = s_lpf_y * 0.35f + (float)pcm[i] * 0.65f;
        if ((s_dec_tog++ & 1) == 0) {
            uint32_t nxt = (s_aud_w + 1) & (BUS_AUD_RING_N - 1);
            if (nxt != s_aud_r) {
                s_aud_ring[s_aud_w] = (int16_t)s_lpf_y;
                s_aud_w = nxt;
            } else {
                s_aud_drops++;
            }
        }
    }
}

/* ---- Barrido ancho 0x75 / 0x76 (Looking Glass) ---- */
static volatile bool     s_sweep_active = false;
static volatile uint32_t s_sweep_f0 = 0, s_sweep_f1 = 0;
static float             s_sweep_bins[224];
static uint8_t           s_sweep_packed[112];
static uint8_t           s_sweep_num = 0;
static int8_t            s_sweep_sig = -95, s_sweep_noise = -95, s_sweep_base = -98;
static uint8_t           s_sweep_step_qdb = 8;

/* ---- Radios del Mundo por Internet (0x7A..0x7D, Radio Browser API) ---- */
#define RB_MAX_ROWS 200
typedef struct {
    uint8_t uuid[16];
    int16_t lat_cdeg;
    int16_t lon_cdeg;
    uint8_t kbps_div8;
    uint8_t fmt; /* 1=MP3, 2=AAC, 0=otro */
    char    cc[2];
    char    name[37];
} rb_row_t;

static rb_row_t       *s_rb_rows = NULL;
static volatile int    s_rb_count = 0;
static volatile bool   s_rb_searching = false;
static volatile uint8_t s_rad_state = 0; /* 0=parada, 1=conectando, 2=suena, 3=error */
static volatile uint8_t s_rad_err = 0;   /* 1=sin red, 2=no contesta, 3=formato */
static uint16_t        s_rad_kbps = 0;
static char            s_rad_title[57] = {0};

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return 0;
}
static void parse_uuid16(const char *s, uint8_t out[16])
{
    memset(out, 0, 16);
    if (!s) return;
    int k = 0;
    for (int i = 0; s[i] && k < 32; i++) {
        if (s[i] == '-') continue;
        int v = hex_val(s[i]);
        if ((k & 1) == 0) out[k >> 1] = (uint8_t)(v << 4);
        else out[k >> 1] |= (uint8_t)v;
        k++;
    }
}

typedef struct { uint8_t cls; int16_t lat, lon; uint16_t rad; char q[44]; } rb_find_req_t;
static rb_find_req_t s_rb_req;

static void rb_find_task(void *arg)
{
    (void)arg;
    char url[256];
    if (s_rb_req.cls == 1) {
        snprintf(url, sizeof(url),
                 "https://de1.api.radio-browser.info/json/stations/bycountrycodeexact/%c%c?hidebroken=true&order=votes&reverse=true&limit=60",
                 s_rb_req.q[0], s_rb_req.q[1]);
    } else if (s_rb_req.cls == 2) {
        snprintf(url, sizeof(url),
                 "https://de1.api.radio-browser.info/json/stations/byname/%s?hidebroken=true&order=votes&reverse=true&limit=60",
                 s_rb_req.q);
    } else {
        snprintf(url, sizeof(url),
                 "https://de1.api.radio-browser.info/json/stations/search?has_geo_info=true&hidebroken=true&order=votes&reverse=true&limit=80");
    }

    char *buf = heap_caps_malloc(65536, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf && s_rb_rows) {
        int status = 0;
        int n = link_net_http_fetch_sync(url, false, buf, 65535, &status);
        if (n > 2 && status == 200) {
            cJSON *arr = cJSON_Parse(buf);
            if (cJSON_IsArray(arr)) {
                int cnt = 0;
                const cJSON *it = NULL;
                cJSON_ArrayForEach(it, arr) {
                    if (cnt >= RB_MAX_ROWS) break;
                    rb_row_t *r = &s_rb_rows[cnt];
                    memset(r, 0, sizeof(*r));
                    const cJSON *ju = cJSON_GetObjectItem(it, "stationuuid");
                    const cJSON *jn = cJSON_GetObjectItem(it, "name");
                    const cJSON *jc = cJSON_GetObjectItem(it, "countrycode");
                    const cJSON *jb = cJSON_GetObjectItem(it, "bitrate");
                    const cJSON *jf = cJSON_GetObjectItem(it, "codec");
                    const cJSON *jla = cJSON_GetObjectItem(it, "geo_lat");
                    const cJSON *jlo = cJSON_GetObjectItem(it, "geo_long");
                    parse_uuid16(cJSON_IsString(ju) ? ju->valuestring : NULL, r->uuid);
                    if (cJSON_IsNumber(jla) && cJSON_IsNumber(jlo)) {
                        r->lat_cdeg = (int16_t)(jla->valuedouble * 100.0);
                        r->lon_cdeg = (int16_t)(jlo->valuedouble * 100.0);
                    } else {
                        r->lat_cdeg = 0x7FFF; r->lon_cdeg = 0x7FFF;
                    }
                    int br = cJSON_IsNumber(jb) ? jb->valueint : 0;
                    r->kbps_div8 = (uint8_t)(br / 8);
                    const char *cd = cJSON_IsString(jf) ? jf->valuestring : "";
                    if (strcasecmp(cd, "MP3") == 0) r->fmt = 1;
                    else if (strstr(cd, "AAC") || strstr(cd, "aac")) r->fmt = 2;
                    else r->fmt = 0;
                    if (cJSON_IsString(jc) && strlen(jc->valuestring) >= 2) {
                        r->cc[0] = jc->valuestring[0]; r->cc[1] = jc->valuestring[1];
                    }
                    if (cJSON_IsString(jn)) {
                        strncpy(r->name, jn->valuestring, 36);
                        r->name[36] = '\0';
                    }
                    cnt++;
                }
                s_rb_count = cnt;
            }
            if (arr) cJSON_Delete(arr);
        }
    }
    if (buf) free(buf);
    s_rb_searching = false;
    vTaskDelete(NULL);
}

/* ---- Tarea push audio 0x78 (espaciada >= 14 ms) + barrido 0x75 ---- */
static void sdr_bus_worker_task(void *arg)
{
    (void)arg;
    uint8_t pkt[64];
    for (;;) {
        int64_t now = esp_timer_get_time();

        /* Keepalive 5 s para audio 0x79 */
        if (s_audio_qual > 0 && (now - s_audio_ka_us) > 5000000LL) {
            s_audio_qual = 0;
        }

        /* 1. Enviar trama 0x78 de sonido IMA ADPCM respetando >= 14 ms desde último envío */
        if (s_audio_qual > 0) {
            int need = (s_audio_qual == 2) ? 120 : 240;
            uint32_t avail = (s_aud_w - s_aud_r) & (BUS_AUD_RING_N - 1);
            int64_t since_tx = now - s_last_bus_tx_us;
            int64_t min_gap = (s_audio_qual == 2) ? 14000LL : 28000LL;
            if ((int)avail >= need && since_tx >= min_gap) {
                pkt[0] = s_aud_seq++;
                int16_t start_v = s_aud_ring[s_aud_r];
                s_adp_state.v = start_v;
                pkt[1] = (uint8_t)(start_v & 0xFF);
                pkt[2] = (uint8_t)((start_v >> 8) & 0xFF);
                pkt[3] = (uint8_t)s_adp_state.i;
                if (s_audio_qual == 2) {
                    /* 4 bits: 120 muestras en 60 octetos, mitad baja primero */
                    for (int k = 0; k < 60; k++) {
                        int16_t s0 = s_aud_ring[s_aud_r]; s_aud_r = (s_aud_r + 1) & (BUS_AUD_RING_N - 1);
                        int16_t s1 = s_aud_ring[s_aud_r]; s_aud_r = (s_aud_r + 1) & (BUS_AUD_RING_N - 1);
                        uint32_t c0 = Adp_De4(&s_adp_state, s0);
                        uint32_t c1 = Adp_De4(&s_adp_state, s1);
                        pkt[4 + k] = (uint8_t)((c0 & 0x0F) | ((c1 & 0x0F) << 4));
                    }
                } else {
                    /* 2 bits: 240 muestras en 60 octetos, 4 muestras/octeto bajas primero */
                    for (int k = 0; k < 60; k++) {
                        uint8_t b = 0;
                        for (int m = 0; m < 4; m++) {
                            int16_t sm = s_aud_ring[s_aud_r]; s_aud_r = (s_aud_r + 1) & (BUS_AUD_RING_N - 1);
                            b |= (uint8_t)((Adp_De2(&s_adp_state, sm) & 0x03) << (m * 2));
                        }
                        pkt[4 + k] = b;
                    }
                }
                send_bus_frame(LB_ORD_SDR_AUDIO_PUSH, 0, pkt, 64);
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
        }

        /* 2. Barrido ancho 0x75 (Looking Glass) */
        if (s_sweep_active && s_sweep_f1 > s_sweep_f0) {
            uint32_t span = s_sweep_f1 - s_sweep_f0;
            uint32_t step = 200000UL;
            for (int i = 0; i < 224; i++) s_sweep_bins[i] = -110.0f;
            int8_t max_sig = -110, avg_n = -95;
            for (uint32_t f = s_sweep_f0 + 100000UL; f < s_sweep_f1 && s_sweep_active; f += step) {
                link_rtlsdr_touch_bus_active();
                link_rtlsdr_set_freq(f);
                vTaskDelay(pdMS_TO_TICKS(45));
                float fft[256]; int8_t sg, ns;
                link_rtlsdr_get_fft_snapshot(fft, &sg, &ns);
                if (sg > max_sig) max_sig = sg;
                avg_n = ns;
                for (int k = 16; k < 240; k++) {
                    int64_t fbin = (int64_t)f + (((int64_t)(k - 128) * 250000LL) / 256LL);
                    if (fbin < (int64_t)s_sweep_f0 || fbin >= (int64_t)s_sweep_f1) continue;
                    int idx = (int)(((uint64_t)(fbin - s_sweep_f0) * 224ULL) / span);
                    if (idx >= 0 && idx < 224 && fft[k] > s_sweep_bins[idx]) s_sweep_bins[idx] = fft[k];
                }
            }
            if (s_sweep_active) {
                s_sweep_sig = max_sig; s_sweep_noise = avg_n;
                if (++s_sweep_num == 0 || s_sweep_num > 250) s_sweep_num = 1;
                pack_224_bins(s_sweep_bins, max_sig, avg_n, &s_sweep_base, &s_sweep_step_qdb, s_sweep_packed);
            }
            continue;
        }

        vTaskDelay(pdMS_TO_TICKS(4));
    }
}

/* ---- Manejador de órdenes LINCE-BUS 0x70..0x7F ---- */
bool link_sdr_bus_handle_frame(uint8_t ord, uint8_t seq, const uint8_t *d, uint8_t dlen)
{
    if (ord < 0x70 || ord > 0x7F) return false;
    link_rtlsdr_touch_bus_active();

    uint8_t rsp[64];
    memset(rsp, 0, sizeof(rsp));

    switch (ord) {
    case LB_ORD_SDR_STATUS: {
        link_rtlsdr_status_t st;
        link_rtlsdr_get_status(&st);
        int8_t sig = -95, noise = -95;
        link_rtlsdr_get_fft_snapshot(NULL, &sig, &noise);
        uint8_t bits = (st.streaming ? 0x01 : 0) |
                       (st.tuner_r820t ? 0x02 : 0) |
                       (st.bias_t ? 0x04 : 0) |
                       (st.wfm_stereo ? 0x08 : 0) |
                       (st.tcp_client ? 0x10 : 0) |
                       (link_rtlsdr_has_web_client() ? 0x20 : 0);
        uint16_t caps = 0x0001 | 0x0002 | 0x0004 | 0x0010; /* espectro + barrido + sonido bus + RDS */
        int16_t gain16 = (int16_t)st.gain_tenth_db;
        int16_t ppm16  = (int16_t)st.ppm;
        bool sql_open  = (s_squelch_db == 0) || ((sig - noise) >= (int)s_squelch_db);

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
        rsp[30] = sql_open ? 1 : 0;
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
        send_bus_frame(ord, seq, rsp, 63);
        return true;
    }

    case LB_ORD_SDR_EVENT: {
        if (dlen < 3) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint16_t want = 0; memcpy(&want, d, 2);
        uint8_t off = d[2];
        sdr_event_t found = {0};
        bool ok = false;
        if (xSemaphoreTake(s_ev_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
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
        if (s_sweep_num == 0) { rsp[0] = SB_WAIT; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint8_t chunk = d[0];
        if (chunk > 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        rsp[0] = SB_OK;
        rsp[1] = s_sweep_num;
        rsp[2] = chunk;
        rsp[3] = (uint8_t)s_sweep_sig;
        rsp[4] = (uint8_t)s_sweep_noise;
        rsp[5] = (uint8_t)s_sweep_base;
        rsp[6] = s_sweep_step_qdb;
        memcpy(rsp + 7, s_sweep_packed + (chunk * 56), 56);
        send_bus_frame(ord, seq, rsp, 63);
        return true;
    }

    case LB_ORD_SDR_DECODER: {
        if (dlen < 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint8_t dec = d[0];
        if (dec == 0) {
            s_decoder_id = 0;
            rsp[0] = SB_OK;
        } else if (dec == 1 && dlen >= 13) {
            uint32_t hz = 0, bw = 0; memcpy(&hz, d + 1, 4); memcpy(&bw, d + 5, 4);
            link_rtlsdr_set_demod(SDR_DEMOD_RAW);
            if (bw > 0) link_rtlsdr_set_bw(bw);
            link_rtlsdr_set_freq(hz);
            s_decoder_id = 1;
            rsp[0] = SB_ERR; /* Demodulador LoRa completo en desarrollo; sintonizado */
        } else if ((dec == 2 || dec == 4) && dlen >= 5) {
            uint32_t hz = 0; memcpy(&hz, d + 1, 4);
            link_rtlsdr_set_demod(SDR_DEMOD_NFM);
            link_rtlsdr_set_freq(hz);
            s_decoder_id = dec;
            rsp[0] = SB_ERR;
        } else if (dec == 3) {
            link_rtlsdr_set_demod(SDR_DEMOD_RAW);
            link_rtlsdr_set_freq(162000000UL);
            s_decoder_id = 3;
            rsp[0] = SB_ERR;
        } else {
            rsp[0] = SB_BAD;
        }
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_SDR_AUDIO: {
        if (dlen < 1 || d[0] > 2) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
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
        if (s_rb_searching) { rsp[0] = SB_ERR; send_bus_frame(ord, seq, rsp, 1); return true; }
        memset(&s_rb_req, 0, sizeof(s_rb_req));
        s_rb_req.cls = d[0];
        if (d[0] == 0 && dlen >= 7) {
            memcpy(&s_rb_req.lat, d + 1, 2); memcpy(&s_rb_req.lon, d + 3, 2); memcpy(&s_rb_req.rad, d + 5, 2);
        } else if (d[0] == 1 && dlen >= 3) {
            s_rb_req.q[0] = (char)d[1]; s_rb_req.q[1] = (char)d[2];
        } else if (d[0] == 2 && dlen >= 2) {
            int l = dlen - 1; if (l > 40) l = 40;
            memcpy(s_rb_req.q, d + 1, l); s_rb_req.q[l] = '\0';
        } else {
            rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true;
        }
        s_rb_searching = true;
        s_rb_count = 0;
        xTaskCreatePinnedToCore(rb_find_task, "rb_find", 6144, NULL, 2, NULL, 0);
        rsp[0] = SB_OK;
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_RADIO_ROW: {
        if (dlen < 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (s_rb_searching) { rsp[0] = SB_ERR; send_bus_frame(ord, seq, rsp, 1); return true; }
        uint8_t idx = d[0];
        if (!s_rb_rows || idx >= s_rb_count) { rsp[0] = SB_NOMORE; send_bus_frame(ord, seq, rsp, 1); return true; }
        const rb_row_t *r = &s_rb_rows[idx];
        rsp[0] = SB_OK;
        rsp[1] = (uint8_t)s_rb_count;
        memcpy(rsp + 2, r->uuid, 16);
        memcpy(rsp + 18, &r->lat_cdeg, 2);
        memcpy(rsp + 20, &r->lon_cdeg, 2);
        rsp[22] = r->kbps_div8;
        rsp[23] = r->fmt;
        rsp[24] = (uint8_t)r->cc[0];
        rsp[25] = (uint8_t)r->cc[1];
        size_t nlen = strnlen(r->name, 36);
        memcpy(rsp + 26, r->name, nlen);
        send_bus_frame(ord, seq, rsp, (uint8_t)(26 + nlen));
        return true;
    }

    case LB_ORD_RADIO_PLAY: {
        if (dlen < 1) { rsp[0] = SB_BAD; send_bus_frame(ord, seq, rsp, 1); return true; }
        if (d[0] == 0) {
            s_rad_state = 0; s_rad_err = 0; s_rad_title[0] = '\0';
            rsp[0] = SB_OK;
        } else {
            s_rad_state = 3; s_rad_err = 3; /* Decodificador MP3/AAC pendiente de librería */
            rsp[0] = SB_ERR;
        }
        send_bus_frame(ord, seq, rsp, 1);
        return true;
    }

    case LB_ORD_RADIO_STATE: {
        rsp[0] = SB_OK;
        rsp[1] = s_rad_state;
        rsp[2] = s_rad_err;
        rsp[3] = 0; /* reserva % */
        memcpy(rsp + 4, &s_rad_kbps, 2);
        size_t tlen = strnlen(s_rad_title, 56);
        if (tlen > 0) memcpy(rsp + 6, s_rad_title, tlen);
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

esp_err_t link_sdr_bus_init(void)
{
    s_ev_mux = xSemaphoreCreateMutex();
    s_rb_rows = heap_caps_calloc(RB_MAX_ROWS, sizeof(rb_row_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    link_rtlsdr_set_bus_pcm_callback(on_sdr_pcm_16k);
    link_rtlsdr_set_rds_callback(on_rds_event);
    xTaskCreatePinnedToCore(sdr_bus_worker_task, "sdr_bus", 4096, NULL, 3, NULL, 0);
    ESP_LOGI(TAG, "Puente LINCE-BUS SDR (0x70..0x7D) + IMA ADPCM 0x78 inicializado");
    return ESP_OK;
}
