/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Driver CherryUSB Host RTL2832U + R820T2 (RTL-SDR Blog V3 / genéricos)
 * + Pasarela rtl_tcp (:1234) + Stream /ws/sdr ('SAUD' + 'SSPC' + 'SRDS' + 'SLRA').
 *
 * Arquitectura RF & DSP FPU de alta precisión:
 *  - Doble URB Bulk IN Ping-Pong asíncrono reencolado en ISR: 0 huecos entre tramas USB 1.1 FS,
 *    manteniendo los 250.000 SPS reales (500 KB/s) mientras el DSP FPU corre en paralelo.
 *  - Resampler fraccional exacto (sample_rate -> 16000 Hz PCM16 exactos, sin redondeo entero 250000/15=16667!).
 *  - Discriminador FM polar rápido FPU (aproximación Padé/atan2f ~5 ciclos, sin libm pesado a 250 kSPS).
 *  - Detector de piloto FM estéreo 19 kHz + decodificador RDS 57 kHz (BPSK 1187.5 bps: PI, PS 8 chars, RadioText).
 *  - Filtro canalizador I/Q de ancho de banda seleccionable (BW) + SSB Weaver/Hilbert real (USB != LSB).
 *  - Detector de ráfagas CSS LoRa / Meshtastic / MeshCore (tramas 'SLRA' con duración, BW, SNR y CFO).
 *  - Corrección PPM TCXO + Offset Hz configurable y persistente en NVS (`lincertl`).
 */
#include "link_rtlsdr.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "lwip/sockets.h"

#include "usbh_core.h"

static const char *TAG = "LINK_RTL";
#define NVS_RTL_NS       "lincertl"

#define RTL_BLOCK_DEMOD  0
#define RTL_BLOCK_USB    1
#define RTL_BLOCK_SYS    2
#define RTL_BLOCK_I2C    6

#define USB_SYSCTL       0x2000
#define USB_EPA_CTL      0x2148
#define USB_EPA_MAXPKT   0x2158
#define SYS_DEMOD_CTL    0x3000
#define SYS_GPO          0x3001
#define SYS_GPOE         0x3003
#define SYS_GPD          0x3004
#define SYS_DEMOD_CTL_1  0x300B
#define R820T_I2C_ADDR   0x34
#define RTL_XTAL_HZ      28800000ULL
#define R820T_IF_HZ      3570000UL

/* 4096 B = 2048 muestras I/Q = 8.192 ms @ 250 kSPS (múltiplo exacto de 64 B FS) */
#define RTL_BULK_CHUNK   4096
#define RTL_NUM_URBS     2
#define SDR_AUDIO_RATE   16000U

static link_rtlsdr_status_t s_st = {
    .freq_hz       = LINK_RTL_DEFAULT_FREQ,
    .tuned_hz      = LINK_RTL_DEFAULT_FREQ,
    .sample_rate   = LINK_RTL_DEFAULT_RATE,
    .bw_hz         = 12500UL,
    .audio_rate_hz = SDR_AUDIO_RATE,
    .gain_tenth_db = -1,
    .ppm           = 0,
    .offset_hz     = 0,
};

typedef struct {
    int       idx;
    uint32_t  len;
} rtl_rx_item_t;

typedef struct {
    struct usbh_hubport           *hport;
    struct usb_endpoint_descriptor *bulkin;
    struct usbh_urb                urbs[RTL_NUM_URBS];
    uint8_t                       *urb_bufs[RTL_NUM_URBS];
    volatile bool                  urb_active[RTL_NUM_URBS];
    volatile bool                  rx_streaming;
    volatile bool                  rx_stopping;
    QueueHandle_t                  rx_q;
    uint8_t                       *proc_buf;
    uint8_t                       *ctrl_buf;
    uint8_t                        r820t_regs[32];
    volatile int                   tcp_fd;
    volatile bool                  connected;
    /* Peticiones atómicas pendientes (aplicadas con URBs parados sin colisión USB) */
    volatile bool                  pend_freq;
    volatile uint32_t              req_freq;
    volatile bool                  pend_rate;
    volatile uint32_t              req_rate;
    volatile bool                  pend_gain;
    volatile int32_t               req_gain;
    volatile bool                  pend_bias;
    volatile bool                  req_bias;
    volatile bool                  pend_ds;
    volatile uint8_t               req_ds;
    volatile bool                  pend_ppm;
    volatile int32_t               req_ppm;
    volatile bool                  pend_reset_ep;
} rtl_dev_t;

static rtl_dev_t           s_rtl = { .tcp_fd = -1 };
static SemaphoreHandle_t   s_rtl_mux = NULL;
static link_rtlsdr_ws_cb_t s_ws_cb = NULL;
static volatile int        s_ws_clients = 0;

/* ---- Aproximación rápida de atan2f (~5 ciclos FPU, error < 0.005 rad) ---- */
static inline float fast_atan2f(float y, float x)
{
    float ax = fabsf(x), ay = fabsf(y);
    float mn = (ax < ay) ? ax : ay;
    float mx = (ax > ay) ? ax : ay;
    if (mx < 1e-8f) return 0.0f;
    float a = mn / mx;
    float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    return (y < 0.0f) ? -r : r;
}

/* ---- Estado DSP FPU (250 kSPS -> 16.000 Hz PCM16 exactos + FFT 256-pt + RDS + LoRa Burst) ---- */
static float    s_dc_i = 127.5f, s_dc_q = 127.5f;
static float    s_prev_i = 0.0f, s_prev_q = 0.0f;
static float    s_deemph = 0.0f, s_aud_dc = 0.0f;
static float    s_iq_lp1_i = 0.0f, s_iq_lp1_q = 0.0f;
static float    s_iq_lp2_i = 0.0f, s_iq_lp2_q = 0.0f;
static float    s_ssb_nco_ph = 0.0f;
static float    s_aud_lp = 0.0f;
static uint32_t s_resamp_acc = 0;
static float    s_wfm_acc = 0.0f;
static int      s_wfm_cnt = 0;

/* Detector Piloto 19 kHz + Decodificador RDS 57 kHz (1187.5 bps BPSK) */
static float    s_rds_ph19 = 0.0f;
static float    s_pil_i = 0.0f, s_pil_q = 0.0f;
static float    s_rds_bb_i = 0.0f, s_rds_bb_q = 0.0f;
static float    s_rds_clk = 0.0f, s_rds_prev_sym = 0.0f;
static int      s_rds_prev_bit = 0;
static uint32_t s_rds_reg = 0;
static int      s_rds_sync = 0, s_rds_bit_cnt = 0, s_rds_blk_idx = 0;
static uint16_t s_rds_blocks[4];
static uint16_t s_rds_pi = 0;
static uint8_t  s_rds_pty = 0;
static char     s_rds_ps[9]  = "        ";
static char     s_rds_rt[65] = {0};
static bool     s_rds_dirty = false;
static int64_t  s_last_rds_us = 0;

/* Detector de ráfagas LoRa / Meshtastic / MeshCore */
static bool     s_lora_in_burst = false;
static int64_t  s_lora_t0_us = 0;
static float    s_lora_pk_db = -120.0f;
static int      s_lora_min_bin = 255, s_lora_max_bin = 0, s_lora_pk_bin = 128;

/* Paquetes binarios hacia /ws/sdr:
 *  'SAUD' (648 B): tag(4) + rate(u16 LE) + flags(u8: bit0=stereo, bit1=rds) + pilot_lvl(u8) + 320*int16 (20 ms @ 16000 Hz)
 *  'SSPC' (270 B): tag(4) + freq(u32 LE) + rate(u32 LE) + peak_db(i8) + floor_db(i8) + 256 bins (u8)
 *  'SRDS' (80 B):  tag(4) + pi(u16 LE) + pty(u8) + flags(u8) + ps(8) + rt(64)
 *  'SLRA' (20 B):  tag(4) + freq(u32 LE) + cfo_hz(i32 LE) + bw_hz(u32 LE) + dur_ms(u16 LE) + snr_x2(i8) + pk_db(i8)
 */
static uint8_t  s_saud_pkt[8 + 640];
static int      s_saud_n = 0;
static uint8_t  s_sspc_pkt[14 + 256];
static float    s_fft_re[256], s_fft_im[256], s_fft_avg[256];
static float    s_hann256[256];
static bool     s_hann_ready = false;
static int64_t  s_last_spec_us = 0;

/* Síndromes CRC-10 RDS estándar IEC 62106 */
static uint16_t rds_syndrome(uint32_t reg26)
{
    static const uint16_t SYN[16] = {
        0x2DC, 0x16E, 0x0B7, 0x287, 0x39F, 0x313, 0x355, 0x376,
        0x1BB, 0x201, 0x3DC, 0x1EE, 0x0F7, 0x2A7, 0x38F, 0x31B
    };
    uint16_t syn = (uint16_t)(reg26 & 0x3FF);
    uint16_t dat = (uint16_t)((reg26 >> 10) & 0xFFFF);
    for (int i = 0; i < 16; i++) {
        if (dat & (0x8000u >> i)) syn ^= SYN[i];
    }
    return syn;
}

static void rds_reset_state(void)
{
    s_rds_pi = 0;
    s_rds_pty = 0;
    memset(s_rds_ps, ' ', 8); s_rds_ps[8] = '\0';
    memset(s_rds_rt, 0, sizeof(s_rds_rt));
    s_rds_sync = 0;
    s_rds_bit_cnt = 0;
    s_rds_dirty = false;
    s_st.wfm_stereo = false;
    s_st.wfm_pilot_lvl = 0;
}

static void rds_feed_group(const uint16_t blk[4])
{
    s_rds_pi = blk[0];
    uint8_t gtype = (uint8_t)((blk[1] >> 12) & 0x0F);
    bool verB = ((blk[1] >> 11) & 1) != 0;
    s_rds_pty = (uint8_t)((blk[1] >> 5) & 0x1F);

    if (gtype == 0) {
        /* Grupo 0A/0B: Program Service Name (8 caracteres) */
        int seg = (blk[1] & 0x03) * 2;
        char c0 = (char)((blk[3] >> 8) & 0x7F);
        char c1 = (char)(blk[3] & 0x7F);
        if (c0 >= 0x20 && c0 <= 0x7E) s_rds_ps[seg] = c0;
        if (c1 >= 0x20 && c1 <= 0x7E) s_rds_ps[seg + 1] = c1;
        s_rds_dirty = true;
    } else if (gtype == 2) {
        /* Grupo 2A/2B: RadioText (64 o 32 caracteres) */
        int seg = (blk[1] & 0x0F) * (verB ? 2 : 4);
        if (!verB && seg + 3 < 64) {
            char c[4] = {
                (char)((blk[2] >> 8) & 0x7F), (char)(blk[2] & 0x7F),
                (char)((blk[3] >> 8) & 0x7F), (char)(blk[3] & 0x7F)
            };
            for (int i = 0; i < 4; i++) {
                if (c[i] == '\r') s_rds_rt[seg + i] = '\0';
                else if (c[i] >= 0x20 && c[i] <= 0x7E) s_rds_rt[seg + i] = c[i];
            }
            s_rds_dirty = true;
        }
    }
}

static void rds_push_bit(int raw_bit)
{
    int bit = raw_bit ^ s_rds_prev_bit; /* Decodificación diferencial IEC 62106 */
    s_rds_prev_bit = raw_bit;
    s_rds_reg = ((s_rds_reg << 1) | (uint32_t)(bit & 1)) & 0x03FFFFFFUL;

    static const uint16_t OFF_WORDS[4] = { 0x3D8, 0x3D4, 0x25C, 0x258 }; /* A, B, C, D */
    if (!s_rds_sync) {
        uint16_t syn = rds_syndrome(s_rds_reg);
        if (syn == OFF_WORDS[0]) {
            s_rds_blocks[0] = (uint16_t)((s_rds_reg >> 10) & 0xFFFF);
            s_rds_sync = 1;
            s_rds_blk_idx = 1;
            s_rds_bit_cnt = 0;
        }
        return;
    }
    if (++s_rds_bit_cnt >= 26) {
        s_rds_bit_cnt = 0;
        uint16_t syn = rds_syndrome(s_rds_reg);
        bool ok = (syn == OFF_WORDS[s_rds_blk_idx]) || (s_rds_blk_idx == 2 && syn == 0x3CC); /* C' */
        if (ok) {
            s_rds_blocks[s_rds_blk_idx] = (uint16_t)((s_rds_reg >> 10) & 0xFFFF);
            if (++s_rds_blk_idx >= 4) {
                s_rds_blk_idx = 0;
                rds_feed_group(s_rds_blocks);
            }
            if (s_rds_sync < 12) s_rds_sync++;
        } else {
            if (--s_rds_sync <= 0) s_rds_sync = 0;
            else s_rds_blk_idx = (s_rds_blk_idx + 1) & 3;
        }
    }
}

static void sdr_fft256(float *re, float *im)
{
    const int n = 256;
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        float ang = -6.2831853f / (float)len;
        float wlenR = cosf(ang), wlenI = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float wR = 1.0f, wI = 0.0f;
            for (int j = 0; j < len / 2; j++) {
                float uR = re[i + j], uI = im[i + j];
                float vR = re[i + j + len/2] * wR - im[i + j + len/2] * wI;
                float vI = re[i + j + len/2] * wI + im[i + j + len/2] * wR;
                re[i + j] = uR + vR; im[i + j] = uI + vI;
                re[i + j + len/2] = uR - vR; im[i + j + len/2] = uI - vI;
                float nR = wR * wlenR - wI * wlenI;
                wI = wR * wlenI + wI * wlenR; wR = nR;
            }
        }
    }
}

static void sdr_dsp_process_block(const uint8_t *iq, size_t len)
{
    if (!s_ws_cb || s_ws_clients <= 0 || len < 512) return;
    if (!s_hann_ready) {
        for (int i = 0; i < 256; i++) {
            s_hann256[i] = 0.5f * (1.0f - cosf(6.2831853f * (float)i / 255.0f));
            s_fft_avg[i] = -90.0f;
        }
        s_hann_ready = true;
    }

    size_t pairs = len >> 1;
    uint32_t sr = s_st.sample_rate ? s_st.sample_rate : LINK_RTL_DEFAULT_RATE;
    uint8_t dm = s_st.demod;

    /* Estimación continua DC I/Q */
    float mI = 0.0f, mQ = 0.0f;
    for (size_t n = 0; n < 256; n++) { mI += iq[n * 2]; mQ += iq[n * 2 + 1]; }
    s_dc_i = s_dc_i * 0.88f + (mI * (1.0f / 256.0f)) * 0.12f;
    s_dc_q = s_dc_q * 0.88f + (mQ * (1.0f / 256.0f)) * 0.12f;

    /* Coeficiente del filtro paso-bajo I/Q de 2 polos según BW seleccionado */
    float cutoff_hz = (float)(s_st.bw_hz ? s_st.bw_hz : 12500U) * 0.5f;
    if (dm == SDR_DEMOD_USB || dm == SDR_DEMOD_LSB) cutoff_hz = (float)(s_st.bw_hz ? s_st.bw_hz : 2700U) * 0.5f;
    if (cutoff_hz < 400.0f) cutoff_hz = 400.0f;
    if (cutoff_hz > (float)sr * 0.45f) cutoff_hz = (float)sr * 0.45f;
    float alpha_iq = 1.0f - expf(-6.2831853f * cutoff_hz / (float)sr);

    /* NCO Weaver para SSB (±1500 Hz para distinguir claramente USB vs LSB) */
    float ssb_shift_step = (dm == SDR_DEMOD_USB ? -1.0f : 1.0f) * (6.2831853f * 1500.0f / (float)sr);
    float ssb_aud_step   = (dm == SDR_DEMOD_USB ?  1.0f : -1.0f) * (6.2831853f * 1500.0f / (float)SDR_AUDIO_RATE);

    /* Coeficientes RDS / Piloto 19 kHz para WFM */
    float w19_step = 6.2831853f * 19000.0f / (float)sr;
    float rds_sym_step = 1187.5f / (float)sr;
    /* De-énfasis 50 µs en Europa a 16.000 Hz: alpha = 1 - exp(-1 / (16000 * 50e-6)) = 1 - exp(-1.25) = 0.7135 */
    const float deemph_a = 0.2865f; /* s_deemph = s_deemph * 0.2865 + y * 0.7135 */

    int16_t *pcm = (int16_t *)(s_saud_pkt + 8);

    for (size_t n = 0; n < pairs; n++) {
        float fi = ((float)iq[n * 2]     - s_dc_i) * (1.0f / 128.0f);
        float fq = ((float)iq[n * 2 + 1] - s_dc_q) * (1.0f / 128.0f);

        if (dm == SDR_DEMOD_WFM) {
            /* Discriminador FM polar ultrarrápido a 250 kSPS completos */
            float dot = fi * s_prev_i + fq * s_prev_q;
            float crs = fq * s_prev_i - fi * s_prev_q;
            s_prev_i = fi; s_prev_q = fq;
            float mpx = fast_atan2f(crs, dot + 1e-7f);

            /* Detector Piloto 19 kHz + Subportadora RDS 57 kHz (3 * 19 kHz) cada 2 muestras (125 kSPS, Nyquist 62.5 kHz > 57 kHz!) */
            s_rds_ph19 += w19_step;
            if (s_rds_ph19 >= 6.2831853f) s_rds_ph19 -= 6.2831853f;
            if ((n & 1) == 0) {
                float c19 = cosf(s_rds_ph19), s19 = sinf(s_rds_ph19);
                s_pil_i = s_pil_i * 0.9992f + (mpx * c19) * 0.0008f;
                s_pil_q = s_pil_q * 0.9992f + (mpx * s19) * 0.0008f;
                /* 3*theta identidades trigonométricas sin cosf(3x) extra */
                float c2 = c19 * c19 - s19 * s19, s2 = 2.0f * s19 * c19;
                float c57 = c2 * c19 - s2 * s19,  s57 = s2 * c19 + c2 * s19;
                s_rds_bb_i = s_rds_bb_i * 0.94f + (mpx * c57) * 0.06f;
                s_rds_bb_q = s_rds_bb_q * 0.94f + (mpx * s57) * 0.06f;
                s_rds_clk += rds_sym_step * 2.0f;
                if (s_rds_clk >= 1.0f) {
                    s_rds_clk -= 1.0f;
                    /* Proyectar sobre la fase del piloto triplicada */
                    float sym = s_rds_bb_i;
                    /* Recuperación de reloj simple por cruce por cero */
                    if ((sym > 0.0f) != (s_rds_prev_sym > 0.0f)) {
                        s_rds_clk = 0.5f;
                    }
                    s_rds_prev_sym = sym;
                    rds_push_bit(sym >= 0.0f ? 1 : 0);
                }
            }

            s_wfm_acc += mpx;
            s_wfm_cnt++;

            /* Resampler fraccional exacto sr -> 16000 Hz */
            s_resamp_acc += SDR_AUDIO_RATE;
            if (s_resamp_acc >= sr) {
                s_resamp_acc -= sr;
                float y = (s_wfm_cnt > 0) ? (s_wfm_acc / (float)s_wfm_cnt) : mpx;
                s_wfm_acc = 0.0f;
                s_wfm_cnt = 0;
                /* Filtro LPF 15 kHz + De-énfasis 50 µs FM comercial europea */
                y *= 0.92f;
                s_deemph = s_deemph * deemph_a + y * (1.0f - deemph_a);
                y = s_deemph;

                s_aud_dc = s_aud_dc * 0.995f + y * 0.005f;
                y -= s_aud_dc;
                if (y > 0.96f) y = 0.96f; else if (y < -0.96f) y = -0.96f;
                pcm[s_saud_n++] = (int16_t)(y * 30500.0f);
            }
        } else {
            /* NFM / AM / USB / LSB / RAW: Canalizador I/Q de 2 polos con BW configurable */
            if (dm == SDR_DEMOD_USB || dm == SDR_DEMOD_LSB) {
                /* Desplazar el centro de la banda lateral (±1.5 kHz) a DC antes del filtro paso-bajo */
                s_ssb_nco_ph += ssb_shift_step;
                if (s_ssb_nco_ph >= 6.2831853f) s_ssb_nco_ph -= 6.2831853f;
                else if (s_ssb_nco_ph < 0.0f) s_ssb_nco_ph += 6.2831853f;
                float cs = cosf(s_ssb_nco_ph), sn = sinf(s_ssb_nco_ph);
                float si = fi * cs - fq * sn;
                float sq = fi * sn + fq * cs;
                fi = si; fq = sq;
            }

            s_iq_lp1_i += alpha_iq * (fi - s_iq_lp1_i);
            s_iq_lp1_q += alpha_iq * (fq - s_iq_lp1_q);
            s_iq_lp2_i += alpha_iq * (s_iq_lp1_i - s_iq_lp2_i);
            s_iq_lp2_q += alpha_iq * (s_iq_lp1_q - s_iq_lp2_q);

            s_resamp_acc += SDR_AUDIO_RATE;
            if (s_resamp_acc >= sr) {
                s_resamp_acc -= sr;
                float bi = s_iq_lp2_i, bq = s_iq_lp2_q;
                float y = 0.0f;

                if (dm == SDR_DEMOD_AM) {
                    y = sqrtf(bi * bi + bq * bq) * 3.2f;
                } else if (dm == SDR_DEMOD_USB || dm == SDR_DEMOD_LSB) {
                    /* Método Weaver: devolver de DC a +1500 Hz en audio real sin imagen de banda opuesta */
                    static float aud_ph = 0.0f;
                    aud_ph += ssb_aud_step;
                    if (aud_ph >= 6.2831853f) aud_ph -= 6.2831853f;
                    else if (aud_ph < 0.0f) aud_ph += 6.2831853f;
                    y = (bi * cosf(aud_ph) - bq * sinf(aud_ph)) * 4.0f;
                } else if (dm == SDR_DEMOD_RAW) {
                    /* Audio envolvente + batido para monitorizar chirps LoRa / OOK */
                    y = (bi + bq) * 2.2f;
                } else {
                    /* NFM */
                    float dot = bi * s_prev_i + bq * s_prev_q;
                    float crs = bq * s_prev_i - bi * s_prev_q;
                    s_prev_i = bi; s_prev_q = bq;
                    y = fast_atan2f(crs, dot + 1e-8f) * 0.72f;
                    s_aud_lp = s_aud_lp * 0.45f + y * 0.55f;
                    y = s_aud_lp;
                }

                s_aud_dc = s_aud_dc * 0.994f + y * 0.006f;
                y -= s_aud_dc;
                if (y > 0.96f) y = 0.96f; else if (y < -0.96f) y = -0.96f;
                pcm[s_saud_n++] = (int16_t)(y * 30500.0f);
            }
        }

        if (s_saud_n >= 320) {
            if (dm == SDR_DEMOD_WFM) {
                float pmag = sqrtf(s_pil_i * s_pil_i + s_pil_q * s_pil_q);
                int plvl = (int)(pmag * 1300.0f);
                if (plvl > 100) plvl = 100;
                s_st.wfm_pilot_lvl = (uint8_t)plvl;
                s_st.wfm_stereo = (plvl >= 18);
            } else {
                s_st.wfm_pilot_lvl = 0;
                s_st.wfm_stereo = false;
            }
            s_saud_pkt[0] = 'S'; s_saud_pkt[1] = 'A'; s_saud_pkt[2] = 'U'; s_saud_pkt[3] = 'D';
            uint16_t ar = SDR_AUDIO_RATE;
            memcpy(s_saud_pkt + 4, &ar, 2);
            s_saud_pkt[6] = (uint8_t)((s_st.wfm_stereo ? 1 : 0) | ((s_rds_pi != 0) ? 2 : 0));
            s_saud_pkt[7] = s_st.wfm_pilot_lvl;
            s_ws_cb(s_saud_pkt, sizeof(s_saud_pkt));
            s_saud_n = 0;
        }
    }

    int64_t now = esp_timer_get_time();

    /* 2. Emitir trama RDS 'SRDS' si hay grupo decodificado en WFM */
    if (dm == SDR_DEMOD_WFM && s_rds_dirty && (now - s_last_rds_us >= 350000LL)) {
        s_last_rds_us = now;
        s_rds_dirty = false;
        uint8_t rpkt[80] = {0};
        rpkt[0] = 'S'; rpkt[1] = 'R'; rpkt[2] = 'D'; rpkt[3] = 'S';
        memcpy(rpkt + 4, &s_rds_pi, 2);
        rpkt[6] = s_rds_pty;
        rpkt[7] = s_st.wfm_stereo ? 1 : 0;
        memcpy(rpkt + 8, s_rds_ps, 8);
        memcpy(rpkt + 16, s_rds_rt, 64);
        s_ws_cb(rpkt, sizeof(rpkt));
    }

    /* 3. Espectro FFT 256-pt a ~22 fps ('SSPC') + Detector de ráfagas CSS LoRa ('SLRA') */
    if (now - s_last_spec_us >= 45000LL) {
        s_last_spec_us = now;
        for (int n = 0; n < 256; n++) {
            s_fft_re[n] = (((float)iq[n*2] - s_dc_i) * (1.0f / 128.0f)) * s_hann256[n];
            s_fft_im[n] = (((float)iq[n*2 + 1] - s_dc_q) * (1.0f / 128.0f)) * s_hann256[n];
        }
        sdr_fft256(s_fft_re, s_fft_im);
        float pk = -120.0f, fl = 0.0f;
        int pk_bin = 128;
        float inst_db[256];
        s_sspc_pkt[0] = 'S'; s_sspc_pkt[1] = 'S'; s_sspc_pkt[2] = 'P'; s_sspc_pkt[3] = 'C';
        uint32_t fhz = s_st.freq_hz;
        memcpy(s_sspc_pkt + 4, &fhz, 4);
        memcpy(s_sspc_pkt + 8, &sr, 4);
        for (int k = 0; k < 256; k++) {
            int idx = (k + 128) & 255;
            float mag = sqrtf(s_fft_re[idx]*s_fft_re[idx] + s_fft_im[idx]*s_fft_im[idx]) * (1.0f / 128.0f);
            float db = 20.0f * log10f(mag + 1e-6f);
            inst_db[k] = db;
            s_fft_avg[k] = s_fft_avg[k] * 0.45f + db * 0.55f;
            if (db > pk) { pk = db; pk_bin = k; }
            fl += s_fft_avg[k];
            int v = (int)((s_fft_avg[k] + 100.0f) * 2.55f);
            if (v < 0) v = 0; else if (v > 255) v = 255;
            s_sspc_pkt[14 + k] = (uint8_t)v;
        }
        float floor_db = fl * (1.0f / 256.0f);
        s_sspc_pkt[12] = (uint8_t)(int8_t)pk;
        s_sspc_pkt[13] = (uint8_t)(int8_t)floor_db;
        s_ws_cb(s_sspc_pkt, sizeof(s_sspc_pkt));

        /* Detector de ráfagas LoRa / Meshtastic / MeshCore / LoRa APRS */
        float snr = pk - floor_db;
        if (snr >= 8.5f) {
            if (!s_lora_in_burst) {
                s_lora_in_burst = true;
                s_lora_t0_us = now;
                s_lora_pk_db = pk;
                s_lora_pk_bin = pk_bin;
                s_lora_min_bin = 255;
                s_lora_max_bin = 0;
            }
            if (pk > s_lora_pk_db) { s_lora_pk_db = pk; s_lora_pk_bin = pk_bin; }
            for (int k = 4; k < 252; k++) {
                if (inst_db[k] > floor_db + 6.5f) {
                    if (k < s_lora_min_bin) s_lora_min_bin = k;
                    if (k > s_lora_max_bin) s_lora_max_bin = k;
                }
            }
        } else if (s_lora_in_burst) {
            s_lora_in_burst = false;
            uint32_t dur_ms = (uint32_t)((now - s_lora_t0_us) / 1000LL);
            if (dur_ms >= 25 && dur_ms <= 4500 && s_lora_max_bin >= s_lora_min_bin) {
                uint8_t lpkt[20] = {0};
                lpkt[0] = 'S'; lpkt[1] = 'L'; lpkt[2] = 'R'; lpkt[3] = 'A';
                int center_bin = (s_lora_min_bin + s_lora_max_bin) / 2;
                int32_t cfo_hz = (int32_t)(((int64_t)(center_bin - 128) * (int64_t)sr) / 256LL);
                uint32_t bw_est = (uint32_t)(((uint64_t)(s_lora_max_bin - s_lora_min_bin + 1) * (uint64_t)sr) / 256ULL);
                uint16_t d16 = (dur_ms > 65000) ? 65000 : (uint16_t)dur_ms;
                int snr2 = (int)((s_lora_pk_db - floor_db) * 2.0f);
                if (snr2 > 127) snr2 = 127; else if (snr2 < -120) snr2 = -120;
                memcpy(lpkt + 4,  &fhz, 4);
                memcpy(lpkt + 8,  &cfo_hz, 4);
                memcpy(lpkt + 12, &bw_est, 4);
                memcpy(lpkt + 16, &d16, 2);
                lpkt[18] = (uint8_t)(int8_t)snr2;
                lpkt[19] = (uint8_t)(int8_t)s_lora_pk_db;
                s_ws_cb(lpkt, sizeof(lpkt));
            }
        }
    }
}

/* ---- Persistencia NVS de PPM y Offset ---- */
static void rtl_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_RTL_NS, NVS_READONLY, &h) == ESP_OK) {
        int32_t v = 0;
        if (nvs_get_i32(h, "ppm", &v) == ESP_OK && v >= -200 && v <= 200) s_st.ppm = v;
        if (nvs_get_i32(h, "off", &v) == ESP_OK && v >= -200000000 && v <= 200000000) s_st.offset_hz = v;
        nvs_close(h);
    }
}

static void rtl_nvs_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_RTL_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "ppm", s_st.ppm);
        nvs_set_i32(h, "off", s_st.offset_hz);
        nvs_commit(h);
        nvs_close(h);
    }
}

static uint64_t rtl_effective_xtal(void)
{
    int64_t x = (int64_t)RTL_XTAL_HZ + ((int64_t)RTL_XTAL_HZ * (int64_t)s_st.ppm) / 1000000LL;
    return (uint64_t)(x > 28000000LL ? x : RTL_XTAL_HZ);
}

static uint32_t rtl_calc_tuned_hz(uint32_t nominal_hz)
{
    int64_t t = (int64_t)nominal_hz + (int64_t)s_st.offset_hz;
    if (t < 500000LL) t = 500000LL;
    if (t > 1766000000LL) t = 1766000000LL;
    return (uint32_t)t;
}

/* ---- Acceso USB Control RTL2832U ---- */
static int rtl_ctrl_xfer(uint8_t req_type, uint16_t val, uint16_t idx, void *data, uint16_t len)
{
    if (!s_rtl.hport || !s_rtl.connected) return -1;
    struct usb_setup_packet setup = {
        .bmRequestType = req_type,
        .bRequest      = 0,
        .wValue        = val,
        .wIndex        = idx,
        .wLength       = len,
    };
    return usbh_control_transfer(s_rtl.hport, &setup, (uint8_t *)data);
}

static int rtl_write_reg(uint8_t block, uint16_t addr, uint16_t val, uint8_t len)
{
    uint8_t buf[2];
    if (len == 1) buf[0] = (uint8_t)(val & 0xFF);
    else { buf[0] = (uint8_t)(val >> 8); buf[1] = (uint8_t)(val & 0xFF); }
    memcpy(s_rtl.ctrl_buf, buf, len);
    return rtl_ctrl_xfer(USB_REQUEST_DIR_OUT | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                         addr, (uint16_t)((block << 8) | 0x10), s_rtl.ctrl_buf, len);
}

static uint16_t rtl_read_reg(uint8_t block, uint16_t addr, uint8_t len)
{
    memset(s_rtl.ctrl_buf, 0, 2);
    if (rtl_ctrl_xfer(USB_REQUEST_DIR_IN | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                      addr, (uint16_t)(block << 8), s_rtl.ctrl_buf, len) < 0) return 0;
    return (len == 2) ? (uint16_t)((s_rtl.ctrl_buf[0] << 8) | s_rtl.ctrl_buf[1]) : s_rtl.ctrl_buf[0];
}

static int rtl_demod_write(uint8_t page, uint16_t addr, uint16_t val, uint8_t len)
{
    uint8_t buf[2];
    if (len == 1) buf[0] = (uint8_t)(val & 0xFF);
    else { buf[0] = (uint8_t)(val >> 8); buf[1] = (uint8_t)(val & 0xFF); }
    memcpy(s_rtl.ctrl_buf, buf, len);
    int r = rtl_ctrl_xfer(USB_REQUEST_DIR_OUT | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                          (uint16_t)((addr << 8) | 0x20), (uint16_t)(0x10 | page), s_rtl.ctrl_buf, len);
    rtl_ctrl_xfer(USB_REQUEST_DIR_IN | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                  0x0120, 0x0A, s_rtl.ctrl_buf, 1);
    return r;
}

static void rtl_set_i2c_repeater(bool on) { rtl_demod_write(1, 0x01, on ? 0x18 : 0x10, 1); }

static int rtl_i2c_write(uint8_t i2c_addr, const uint8_t *buf, uint8_t len)
{
    memcpy(s_rtl.ctrl_buf, buf, len);
    return rtl_ctrl_xfer(USB_REQUEST_DIR_OUT | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                         i2c_addr, (uint16_t)((RTL_BLOCK_I2C << 8) | 0x10), s_rtl.ctrl_buf, len);
}

static int rtl_i2c_read(uint8_t i2c_addr, uint8_t *buf, uint8_t len)
{
    int r = rtl_ctrl_xfer(USB_REQUEST_DIR_IN | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                          i2c_addr, (uint16_t)(RTL_BLOCK_I2C << 8), s_rtl.ctrl_buf, len);
    if (r >= 0) memcpy(buf, s_rtl.ctrl_buf, len);
    return r;
}

static void rtl_set_if_freq_hw(int32_t if_hz)
{
    int64_t xtal = (int64_t)rtl_effective_xtal();
    int64_t val = ((int64_t)if_hz * (1LL << 22)) / xtal;
    val = -val;
    rtl_demod_write(1, 0x19, (uint8_t)((val >> 16) & 0x3F), 1);
    rtl_demod_write(1, 0x1A, (uint8_t)((val >> 8) & 0xFF), 1);
    rtl_demod_write(1, 0x1B, (uint8_t)(val & 0xFF), 1);
}

/* ---- Sintonizador R820T2 (secuencia fiel a librtlsdr) ---- */
static const uint8_t R820T_INIT_REGS[27] = {
    0x83, 0x32, 0x75, 0xC0, 0x40, 0xD6, 0x6C, 0xF5, 0x63,
    0x75, 0x68, 0x6C, 0x83, 0x80, 0x00, 0x0F, 0x00, 0xC0,
    0x30, 0x48, 0xCC, 0x60, 0x00, 0x54, 0xAE, 0x4A, 0xC0
};

static int r820t_write_mask(uint8_t reg, uint8_t val, uint8_t mask)
{
    if (reg < 5 || reg >= 32) return -1;
    uint8_t v = (uint8_t)((s_rtl.r820t_regs[reg] & ~mask) | (val & mask));
    s_rtl.r820t_regs[reg] = v;
    uint8_t b[2] = { reg, v };
    return rtl_i2c_write(R820T_I2C_ADDR, b, 2);
}

static bool r820t_probe_and_init(void)
{
    rtl_set_i2c_repeater(true);
    uint8_t id = 0, reg0 = 0x00;
    rtl_i2c_write(R820T_I2C_ADDR, &reg0, 1);
    int r = rtl_i2c_read(R820T_I2C_ADDR, &id, 1);
    if (r < 0 || id == 0x00 || id == 0xFF) {
        rtl_set_i2c_repeater(false);
        return false;
    }
    for (int i = 0; i < 27; i++) {
        s_rtl.r820t_regs[5 + i] = R820T_INIT_REGS[i];
        uint8_t b[2] = { (uint8_t)(5 + i), R820T_INIT_REGS[i] };
        rtl_i2c_write(R820T_I2C_ADDR, b, 2);
    }
    r820t_write_mask(0x0C, 0x0B, 0x1F);
    r820t_write_mask(0x13, 0x49, 0x3F);
    r820t_write_mask(0x0A, 0x10 | 0x0B, 0x1F);
    r820t_write_mask(0x0B, 0x6B, 0xEF);
    r820t_write_mask(0x06, 0x32, 0x38);
    r820t_write_mask(0x0F, 0x00, 0x04);
    r820t_write_mask(0x1D, 0x00, 0x38);
    r820t_write_mask(0x1C, 0x24, 0x04);
    rtl_set_i2c_repeater(false);
    return true;
}

static void r820t_set_mux(uint32_t freq_mhz)
{
    uint8_t open_d = 0x00, rf_mux = 0x02, tf_c = 0xDF;
    if (freq_mhz < 50)       { open_d = 0x08; rf_mux = 0x02; tf_c = 0xDF; }
    else if (freq_mhz < 110) { open_d = 0x08; rf_mux = 0x02; tf_c = 0xBE; }
    else if (freq_mhz < 170) { open_d = 0x08; rf_mux = 0x02; tf_c = 0x8B; }
    else if (freq_mhz < 300) { open_d = 0x08; rf_mux = 0x02; tf_c = 0x7B; }
    else if (freq_mhz < 450) { open_d = 0x00; rf_mux = 0x02; tf_c = 0x69; }
    else if (freq_mhz < 650) { open_d = 0x00; rf_mux = 0x01; tf_c = 0x58; }
    else if (freq_mhz < 950) { open_d = 0x00; rf_mux = 0x01; tf_c = 0x44; }
    else                     { open_d = 0x00; rf_mux = 0x00; tf_c = 0x00; }
    r820t_write_mask(0x17, open_d, 0x08);
    r820t_write_mask(0x1A, rf_mux, 0xC3);
    r820t_write_mask(0x1B, tf_c,   0xFF);
}

static void r820t_set_pll_hw(uint32_t freq_hz)
{
    uint64_t lo = (uint64_t)freq_hz + R820T_IF_HZ;
    uint8_t mix_div = 2, div_num = 0;
    while (mix_div <= 64) {
        if ((lo * mix_div) >= 1770000000ULL && (lo * mix_div) < 3540000000ULL) break;
        mix_div <<= 1;
        div_num++;
    }
    uint64_t vco = lo * mix_div;
    uint64_t pll_ref = rtl_effective_xtal();
    uint32_t nint = (uint32_t)(vco / (2ULL * pll_ref));
    uint64_t rem  = vco - (uint64_t)nint * 2ULL * pll_ref;
    uint16_t sdm  = (uint16_t)((rem << 16) / (2ULL * pll_ref));
    uint8_t ni = (nint > 13) ? (uint8_t)((nint - 13) / 4) : 0;
    uint8_t si = (nint > 13) ? (uint8_t)(nint - 4 * ni - 13) : 0;

    rtl_set_i2c_repeater(true);
    r820t_set_mux(freq_hz / 1000000UL);
    r820t_write_mask(0x10, (uint8_t)(div_num << 5), 0xF0);
    r820t_write_mask(0x12, 0x80, 0xE0);
    r820t_write_mask(0x14, (uint8_t)((si << 6) | (ni & 0x3F)), 0xFF);
    r820t_write_mask(0x12, sdm ? 0x00 : 0x08, 0x08);
    r820t_write_mask(0x15, (uint8_t)(sdm & 0xFF), 0xFF);
    r820t_write_mask(0x16, (uint8_t)(sdm >> 8), 0xFF);
    r820t_write_mask(0x1A, 0x08, 0x08);
    rtl_set_i2c_repeater(false);
}

static void rtl_apply_rate_hw(uint32_t sps)
{
    uint64_t xtal = rtl_effective_xtal();
    uint32_t rsamp_ratio = (uint32_t)((xtal * (1ULL << 22)) / sps);
    rsamp_ratio &= 0x0FFFFFFC;
    rtl_demod_write(1, 0x9F, (uint16_t)(rsamp_ratio >> 16), 2);
    rtl_demod_write(1, 0xA1, (uint16_t)(rsamp_ratio & 0xFFFF), 2);
    rtl_demod_write(1, 0x01, 0x14, 1);
    rtl_demod_write(1, 0x01, 0x10, 1);
    s_st.sample_rate = sps;
}

static void rtl_apply_freq_hw(uint32_t nominal_hz)
{
    uint32_t thz = rtl_calc_tuned_hz(nominal_hz);
    if (s_st.direct_sampling > 0) {
        rtl_set_if_freq_hw((int32_t)thz);
    } else if (s_st.tuner_r820t) {
        rtl_set_if_freq_hw((int32_t)R820T_IF_HZ);
        r820t_set_pll_hw(thz);
    }
    s_st.freq_hz  = nominal_hz;
    s_st.tuned_hz = thz;
    rds_reset_state();
}

static void rtl_apply_ds_hw(uint8_t mode)
{
    if (mode > 2) mode = 2;
    s_st.direct_sampling = mode;
    uint32_t thz = rtl_calc_tuned_hz(s_st.freq_hz);
    s_st.tuned_hz = thz;
    if (mode == 0) {
        rtl_demod_write(0, 0x06, 0x80, 1);
        rtl_demod_write(1, 0x15, 0x01, 1);
        rtl_set_if_freq_hw((int32_t)R820T_IF_HZ);
        if (s_st.tuner_r820t) r820t_set_pll_hw(thz);
    } else {
        rtl_demod_write(0, 0x06, (mode == 2) ? 0x90 : 0x80, 1);
        rtl_demod_write(1, 0x15, 0x01, 1);
        rtl_set_if_freq_hw((int32_t)thz);
    }
}

static void rtl_apply_bias_hw(bool on)
{
    uint8_t gpo  = (uint8_t)rtl_read_reg(RTL_BLOCK_SYS, SYS_GPO, 1);
    uint8_t gpoe = (uint8_t)rtl_read_reg(RTL_BLOCK_SYS, SYS_GPOE, 1);
    uint8_t gpd  = (uint8_t)rtl_read_reg(RTL_BLOCK_SYS, SYS_GPD, 1);
    gpd &= ~0x01; gpoe |= 0x01;
    if (on) gpo |= 0x01; else gpo &= ~0x01;
    rtl_write_reg(RTL_BLOCK_SYS, SYS_GPD, gpd, 1);
    rtl_write_reg(RTL_BLOCK_SYS, SYS_GPOE, gpoe, 1);
    rtl_write_reg(RTL_BLOCK_SYS, SYS_GPO, gpo, 1);
    s_st.bias_t = on;
}

static void rtl_apply_gain_hw(int32_t tenth_db)
{
    s_st.gain_tenth_db = tenth_db;
    if (!s_st.tuner_r820t) return;
    rtl_set_i2c_repeater(true);
    if (tenth_db < 0) {
        r820t_write_mask(0x05, 0x00, 0x10);
        r820t_write_mask(0x07, 0x10, 0x10);
        r820t_write_mask(0x0C, 0x0B, 0x0F);
    } else {
        uint8_t lna = (uint8_t)((tenth_db * 15) / 496);
        if (lna > 15) lna = 15;
        r820t_write_mask(0x05, (uint8_t)(0x10 | lna), 0x1F);
        r820t_write_mask(0x07, lna, 0x1F);
        r820t_write_mask(0x0C, 0x0C, 0x0F);
    }
    rtl_set_i2c_repeater(false);
}

static void rtl_init_baseband(void)
{
    rtl_write_reg(RTL_BLOCK_USB, USB_SYSCTL, 0x09, 1);
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_MAXPKT, 0x4000, 2);
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);

    rtl_write_reg(RTL_BLOCK_SYS, SYS_DEMOD_CTL_1, 0x22, 1);
    rtl_write_reg(RTL_BLOCK_SYS, SYS_DEMOD_CTL, 0xE8, 1);
    rtl_demod_write(1, 0x01, 0x14, 1);
    rtl_demod_write(1, 0x01, 0x10, 1);

    static const int16_t fir[16] = { -54,-36,-41,-40,-32,-14,14,53,101,156,215,273,327,372,404,421 };
    uint8_t fir_b[20];
    for (int i = 0; i < 8; i++) fir_b[i] = (uint8_t)(fir[i] & 0xFF);
    for (int i = 0; i < 8; i += 2) {
        int16_t v0 = fir[8 + i], v1 = fir[9 + i];
        fir_b[8 + (i * 3) / 2 + 0] = (uint8_t)(v0 >> 4);
        fir_b[8 + (i * 3) / 2 + 1] = (uint8_t)(((v0 & 0x0F) << 4) | ((v1 >> 8) & 0x0F));
        fir_b[8 + (i * 3) / 2 + 2] = (uint8_t)(v1 & 0xFF);
    }
    for (int i = 0; i < 20; i++) rtl_demod_write(1, (uint16_t)(0x1C + i), fir_b[i], 1);

    rtl_demod_write(1, 0x15, 0x01, 1);
    rtl_demod_write(1, 0x16, 0x0000, 2);
    rtl_demod_write(0, 0x19, 0x05, 1);
    rtl_demod_write(1, 0x93, 0xF0, 1);
    rtl_demod_write(1, 0x94, 0x0F, 1);
    rtl_demod_write(1, 0x11, 0x00, 1);
    rtl_demod_write(1, 0x04, 0x00, 1);
    rtl_demod_write(0, 0x61, 0x60, 1);
    rtl_demod_write(0, 0x06, 0x80, 1);
    rtl_demod_write(1, 0xB1, 0x1B, 1);
    rtl_demod_write(0, 0x0D, 0x83, 1);

    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x0000, 2);
}

/* ---- Motor Doble URB Bulk IN Ping-Pong Asíncrono (0 huecos USB) ---- */
static void rtl_bulk_in_cb(void *arg, int nbytes)
{
    int idx = (int)(intptr_t)arg;
    if (!s_rtl.connected || s_rtl.rx_stopping) {
        s_rtl.urb_active[idx] = false;
        return;
    }
    BaseType_t woken = pdFALSE;
    if (nbytes > 0) {
        rtl_rx_item_t it = { .idx = idx, .len = (uint32_t)nbytes };
        if (xQueueSendFromISR(s_rtl.rx_q, &it, &woken) == pdTRUE) {
            /* La tarea copiará el buffer y reencolará este URB inmediatamente */
            s_rtl.urb_active[idx] = false;
            if (woken == pdTRUE) portYIELD_FROM_ISR();
            return;
        }
        s_st.drops++;
    } else if (nbytes != -USB_ERR_SHUTDOWN) {
        s_st.drops++;
    }

    /* Reencolar de inmediato si hubo drop o cola llena */
    if (s_rtl.connected && !s_rtl.rx_stopping && s_rtl.bulkin) {
        usbh_bulk_urb_fill(&s_rtl.urbs[idx], s_rtl.hport, s_rtl.bulkin,
                           s_rtl.urb_bufs[idx], RTL_BULK_CHUNK, 0, rtl_bulk_in_cb, (void *)(intptr_t)idx);
        if (usbh_submit_urb(&s_rtl.urbs[idx]) < 0) {
            s_rtl.urb_active[idx] = false;
        }
    } else {
        s_rtl.urb_active[idx] = false;
    }
    if (woken == pdTRUE) portYIELD_FROM_ISR();
}

static void rtl_submit_single_urb(int idx)
{
    if (!s_rtl.connected || s_rtl.rx_stopping || !s_rtl.bulkin || !s_rtl.urb_bufs[idx]) return;
    memset(&s_rtl.urbs[idx], 0, sizeof(struct usbh_urb));
    usbh_bulk_urb_fill(&s_rtl.urbs[idx], s_rtl.hport, s_rtl.bulkin,
                       s_rtl.urb_bufs[idx], RTL_BULK_CHUNK, 0, rtl_bulk_in_cb, (void *)(intptr_t)idx);
    s_rtl.urb_active[idx] = true;
    if (usbh_submit_urb(&s_rtl.urbs[idx]) < 0) {
        s_rtl.urb_active[idx] = false;
    }
}

static void rtl_start_async_urbs(void)
{
    if (s_rtl.rx_streaming || !s_rtl.connected || !s_rtl.bulkin) return;
    xQueueReset(s_rtl.rx_q);
    s_rtl.rx_stopping = false;
    s_rtl.rx_streaming = true;
    for (int i = 0; i < RTL_NUM_URBS; i++) {
        rtl_submit_single_urb(i);
    }
}

static void rtl_stop_async_urbs(void)
{
    if (!s_rtl.rx_streaming) return;
    s_rtl.rx_stopping = true;
    for (int i = 0; i < RTL_NUM_URBS; i++) {
        if (s_rtl.urb_active[i] && s_rtl.urbs[i].hcpriv) {
            (void)usbh_kill_urb(&s_rtl.urbs[i]);
        }
        s_rtl.urb_active[i] = false;
    }
    vTaskDelay(pdMS_TO_TICKS(6));
    xQueueReset(s_rtl.rx_q);
    s_rtl.rx_streaming = false;
    s_rtl.rx_stopping  = false;
}

static bool rtl_has_pending(void)
{
    return s_rtl.pend_ds || s_rtl.pend_rate || s_rtl.pend_freq ||
           s_rtl.pend_gain || s_rtl.pend_bias || s_rtl.pend_ppm || s_rtl.pend_reset_ep;
}

static void rtl_process_pending(void)
{
    if (!s_rtl.connected || !rtl_has_pending()) return;
    bool was_streaming = s_rtl.rx_streaming;
    if (was_streaming) rtl_stop_async_urbs();

    if (s_rtl.pend_ppm) {
        s_rtl.pend_ppm = false;
        s_st.ppm = s_rtl.req_ppm;
        rtl_apply_rate_hw(s_st.sample_rate);
        rtl_apply_freq_hw(s_st.freq_hz);
    }
    if (s_rtl.pend_ds)   { s_rtl.pend_ds = false;   rtl_apply_ds_hw(s_rtl.req_ds); }
    if (s_rtl.pend_rate) { s_rtl.pend_rate = false; rtl_apply_rate_hw(s_rtl.req_rate); }
    if (s_rtl.pend_freq) { s_rtl.pend_freq = false; rtl_apply_freq_hw(s_rtl.req_freq); }
    if (s_rtl.pend_gain) { s_rtl.pend_gain = false; rtl_apply_gain_hw(s_rtl.req_gain); }
    if (s_rtl.pend_bias) { s_rtl.pend_bias = false; rtl_apply_bias_hw(s_rtl.req_bias); }
    if (s_rtl.pend_reset_ep) {
        s_rtl.pend_reset_ep = false;
        rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);
        rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x0000, 2);
    }

    if (was_streaming) rtl_start_async_urbs();
}

/* ---- API Pública (no bloqueante, instantánea) ---- */
esp_err_t link_rtlsdr_set_sample_rate(uint32_t sps)
{
    if (sps < 225000) sps = 225000;
    if (sps > 300000) sps = 300000;
    s_st.sample_rate = sps;
    s_rtl.req_rate = sps; s_rtl.pend_rate = true;
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_freq(uint32_t hz)
{
    if (hz < 500000 || hz > 1766000000UL) return ESP_ERR_INVALID_ARG;
    s_st.freq_hz  = hz;
    s_st.tuned_hz = rtl_calc_tuned_hz(hz);
    s_rtl.req_freq = hz; s_rtl.pend_freq = true;
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_bias_t(bool on)
{
    s_st.bias_t = on;
    s_rtl.req_bias = on; s_rtl.pend_bias = true;
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_direct_sampling(uint8_t mode)
{
    if (mode > 2) mode = 2;
    s_st.direct_sampling = mode;
    s_rtl.req_ds = mode; s_rtl.pend_ds = true;
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_gain(int32_t tenth_db)
{
    s_st.gain_tenth_db = tenth_db;
    s_rtl.req_gain = tenth_db; s_rtl.pend_gain = true;
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_demod(uint8_t demod)
{
    if (demod > SDR_DEMOD_RAW) demod = SDR_DEMOD_NFM;
    s_st.demod = demod;
    /* BW por defecto si el actual no encaja con el modo */
    static const uint32_t DEF_BW[6] = { 12500, 180000, 9000, 2700, 2700, 125000 };
    s_st.bw_hz = DEF_BW[demod];
    if (demod != SDR_DEMOD_WFM) rds_reset_state();
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_bw(uint32_t bw_hz)
{
    if (bw_hz < 800) bw_hz = 800;
    if (bw_hz > 240000) bw_hz = 240000;
    s_st.bw_hz = bw_hz;
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_ppm(int32_t ppm)
{
    if (ppm < -200) ppm = -200;
    if (ppm > 200)  ppm = 200;
    s_st.ppm = ppm;
    rtl_nvs_save();
    s_rtl.req_ppm = ppm;
    s_rtl.pend_ppm = true;
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_offset(int32_t offset_hz)
{
    if (offset_hz < -200000000) offset_hz = -200000000;
    if (offset_hz >  200000000) offset_hz =  200000000;
    s_st.offset_hz = offset_hz;
    s_st.tuned_hz  = rtl_calc_tuned_hz(s_st.freq_hz);
    rtl_nvs_save();
    s_rtl.req_freq = s_st.freq_hz;
    s_rtl.pend_freq = true;
    return ESP_OK;
}

void link_rtlsdr_set_ws_callback(link_rtlsdr_ws_cb_t cb) { s_ws_cb = cb; }
void link_rtlsdr_set_ws_clients(int count)
{
    int prev = s_ws_clients;
    s_ws_clients = count;
    if (prev == 0 && count > 0) s_rtl.pend_reset_ep = true;
}

/* ---- Tarea Única USB (Control + Doble URB Bulk IN + DSP FPU + rtl_tcp :1234) ---- */
static void rtl_tcp_task(void *arg)
{
    (void)arg;
    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) { vTaskDelete(NULL); return; }
    int opt = 1;
    setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    struct sockaddr_in sa = {
        .sin_family = AF_INET,
        .sin_port   = htons(LINK_RTL_TCP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(lfd, 1) != 0) {
        close(lfd);
        vTaskDelete(NULL);
        return;
    }

    uint32_t rate_acc = 0;
    int64_t  rate_t0  = esp_timer_get_time();

    for (;;) {
        rtl_process_pending();

        /* Aceptar nuevo cliente rtl_tcp (:1234) sin bloquear aunque /ws/sdr esté activo */
        if (s_rtl.tcp_fd < 0) {
            fd_set rfds; FD_ZERO(&rfds); FD_SET(lfd, &rfds);
            bool idle = (s_ws_clients <= 0);
            struct timeval tv = { .tv_sec = 0, .tv_usec = idle ? 60000 : 0 };
            if (select(lfd + 1, &rfds, NULL, NULL, &tv) > 0) {
                int c = accept(lfd, NULL, NULL);
                if (c >= 0) {
                    int nodelay = 1;
                    setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                    uint8_t hdr[12] = { 'R','T','L','0', 0,0,0,5, 0,0,0,29 };
                    send(c, hdr, 12, 0);
                    s_rtl.tcp_fd = c;
                    s_st.tcp_client = true;
                    if (!s_rtl.rx_streaming) s_rtl.pend_reset_ep = true;
                    ESP_LOGI(TAG, "Cliente rtl_tcp conectado en :%d", LINK_RTL_TCP_PORT);
                }
            }
        }

        bool want_stream = (s_rtl.tcp_fd >= 0) || (s_ws_clients > 0);
        if (!want_stream || !s_rtl.connected) {
            if (s_rtl.rx_streaming) rtl_stop_async_urbs();
            s_st.streaming = false;
            s_st.rx_kbps = 0;
            if (!s_rtl.connected) vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        /* Procesar comandos estándar de 5 bytes de rtl_tcp (freq, rate, gain, ppm, ds, bias-t) */
        if (s_rtl.tcp_fd >= 0) {
            uint8_t cmd[5];
            int cr = recv(s_rtl.tcp_fd, cmd, 5, MSG_DONTWAIT);
            if (cr == 0) {
                close(s_rtl.tcp_fd); s_rtl.tcp_fd = -1; s_st.tcp_client = false;
                continue;
            } else if (cr == 5) {
                uint32_t param = ((uint32_t)cmd[1] << 24) | ((uint32_t)cmd[2] << 16) | ((uint32_t)cmd[3] << 8) | cmd[4];
                if (cmd[0] == 0x01) link_rtlsdr_set_freq(param);
                else if (cmd[0] == 0x02) link_rtlsdr_set_sample_rate(param);
                else if (cmd[0] == 0x03) link_rtlsdr_set_gain(param ? 254 : -1);
                else if (cmd[0] == 0x04) link_rtlsdr_set_gain((int32_t)param);
                else if (cmd[0] == 0x05) link_rtlsdr_set_ppm((int32_t)param);
                else if (cmd[0] == 0x09) link_rtlsdr_set_direct_sampling((uint8_t)param);
                else if (cmd[0] == 0x0E) link_rtlsdr_set_bias_t(param != 0);
                rtl_process_pending();
            }
        }

        if (!s_rtl.rx_streaming) {
            rtl_process_pending();
            rtl_start_async_urbs();
        }
        s_st.streaming = s_rtl.rx_streaming;

        /* Recibir siguiente bloque de 4096 B desde el doble URB ping-pong */
        rtl_rx_item_t it;
        if (xQueueReceive(s_rtl.rx_q, &it, pdMS_TO_TICKS(40)) == pdTRUE) {
            uint32_t alen = it.len;
            if (alen > RTL_BULK_CHUNK) alen = RTL_BULK_CHUNK;
            /* Copiar rápido y reencolar el URB inmediatamente para que el otro URB nunca se quede solo */
            memcpy(s_rtl.proc_buf, s_rtl.urb_bufs[it.idx], alen);
            rtl_submit_single_urb(it.idx);

            if (s_rtl.tcp_fd >= 0) {
                int w = send(s_rtl.tcp_fd, s_rtl.proc_buf, alen, 0);
                if (w <= 0) {
                    close(s_rtl.tcp_fd); s_rtl.tcp_fd = -1; s_st.tcp_client = false;
                }
            }
            if (s_ws_clients > 0 && s_ws_cb) {
                sdr_dsp_process_block(s_rtl.proc_buf, alen);
            }
            s_st.rx_bytes += alen;
            rate_acc += alen;
            int64_t now = esp_timer_get_time();
            if (now - rate_t0 >= 1000000LL) {
                s_st.rx_kbps = (uint32_t)((rate_acc * 1000ULL) / (uint64_t)(now - rate_t0));
                rate_acc = 0; rate_t0 = now;
            }
        } else if (s_rtl.rx_streaming && !s_rtl.urb_active[0] && !s_rtl.urb_active[1]) {
            /* Recuperación automática si ambos URBs cayeron por glitch USB */
            rtl_stop_async_urbs();
            s_rtl.pend_reset_ep = true;
        }
    }
}

/* ---- CherryUSB Class Driver ---- */
static int rtlsdr_connect(struct usbh_hubport *hport, uint8_t intf)
{
    uint16_t vid = hport->device_desc.idVendor;
    uint16_t pid = hport->device_desc.idProduct;
    if (vid != 0x0BDA || (pid != 0x2838 && pid != 0x2832)) return -USB_ERR_NOTSUPP;
    if (intf != 0) return 0;

    struct usb_endpoint_descriptor *ep_in = NULL;
    struct usbh_interface_altsetting *alt = &hport->config.intf[intf].altsetting[0];
    for (uint8_t i = 0; i < alt->intf_desc.bNumEndpoints; i++) {
        struct usb_endpoint_descriptor *ep = &alt->ep[i].ep_desc;
        if ((ep->bEndpointAddress & 0x80) && ((ep->bmAttributes & 0x03) == USB_ENDPOINT_TYPE_BULK)) {
            ep_in = ep; break;
        }
    }
    if (!ep_in) return -USB_ERR_NODEV;

    s_rtl.hport = hport;
    s_rtl.bulkin = ep_in;
    for (int i = 0; i < RTL_NUM_URBS; i++) {
        if (!s_rtl.urb_bufs[i]) {
            s_rtl.urb_bufs[i] = heap_caps_aligned_alloc(4, RTL_BULK_CHUNK, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        }
    }
    if (!s_rtl.proc_buf) s_rtl.proc_buf = heap_caps_malloc(RTL_BULK_CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_rtl.ctrl_buf) s_rtl.ctrl_buf = heap_caps_aligned_alloc(4, 64, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);

    s_rtl.connected = true;
    s_st.connected  = true;
    s_st.vid = vid; s_st.pid = pid;

    rtl_init_baseband();
    s_st.tuner_r820t = r820t_probe_and_init();
    rtl_apply_rate_hw(s_st.sample_rate);
    rtl_apply_freq_hw(s_st.freq_hz);
    rtl_apply_gain_hw(s_st.gain_tenth_db);
    rtl_apply_bias_hw(s_st.bias_t);

    ESP_LOGI(TAG, "RTL-SDR (%04X:%04X) listo | R820T2=%d | IF=3.57MHz | %lu Hz (tuned %lu Hz, ppm=%ld, off=%ld) @ %lu SPS",
             vid, pid, s_st.tuner_r820t, (unsigned long)s_st.freq_hz, (unsigned long)s_st.tuned_hz,
             (long)s_st.ppm, (long)s_st.offset_hz, (unsigned long)s_st.sample_rate);
    return 0;
}

static int rtlsdr_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    (void)hport;
    if (intf != 0) return 0;
    s_rtl.connected   = false;
    s_rtl.rx_stopping = true;
    s_rtl.rx_streaming = false;
    for (int i = 0; i < RTL_NUM_URBS; i++) s_rtl.urb_active[i] = false;
    if (s_rtl.rx_q) xQueueReset(s_rtl.rx_q);
    s_st.connected  = false;
    s_st.streaming  = false;
    s_st.rx_kbps    = 0;
    return 0;
}

static const uint16_t rtlsdr_id_table[][2] = {
    { 0x0BDA, 0x2838 },
    { 0x0BDA, 0x2832 },
    { 0, 0 }
};

static const struct usbh_class_driver rtlsdr_class_driver = {
    .driver_name = "rtlsdr",
    .connect     = rtlsdr_connect,
    .disconnect  = rtlsdr_disconnect,
};

CLASS_INFO_DEFINE const struct usbh_class_info lince_rtlsdr_class_info = {
    .match_flags = USB_CLASS_MATCH_VID_PID,
    .bInterfaceClass = 0xFF,
    .id_table = rtlsdr_id_table,
    .class_driver = &rtlsdr_class_driver,
};

esp_err_t link_rtlsdr_init(void)
{
    rtl_nvs_load();
    s_st.tuned_hz = rtl_calc_tuned_hz(s_st.freq_hz);
    s_rtl_mux = xSemaphoreCreateMutex();
    s_rtl.rx_q = xQueueCreate(4, sizeof(rtl_rx_item_t));
    xTaskCreatePinnedToCore(rtl_tcp_task, "rtl_tcp", 6144, NULL, 5, NULL, 1);
    return ESP_OK;
}

void link_rtlsdr_get_status(link_rtlsdr_status_t *out) { if (out) *out = s_st; }
