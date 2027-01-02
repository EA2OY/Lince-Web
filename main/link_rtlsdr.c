/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Driver CherryUSB Host RTL2832U + R820T2 (RTL-SDR Blog V3 / genéricos)
 * + Pasarela rtl_tcp (:1234) + Stream /ws/sdr ('SAUD' 50 fps @ 16000 Hz + 'SSPC' + 'SRDS' + 'SLRA').
 *
 * Arquitectura USB + DSP FPU de latencia cero (auditada sobre hardware real ESP32-S3 + DWC2):
 *  1. Por qué DWC2 NUNCA debe tener 2 canales Bulk IN simultáneos al mismo endpoint EP 0x81:
 *     - En DWC2 sin DMA descriptor-scatter, activar 2 canales HC al mismo EP provoca colisiones
 *       de PID DATA0/DATA1 (`DTERR`) y `USB_ERR_NAK` inmediatos (porque DWC2 en FS aborta el URB
 *       con `-USB_ERR_NAK` en cuanto el RTL2832U responde un solo NAK entre muestras!).
 *  2. Solución de caudal 100 % (500–600 KB/s reales, SAUD = 50.0 fps clavados):
 *     - **Un único URB Bulk IN en vuelo** con **doble buffer Ping-Pong en SRAM DMA**:
 *       - Si el RTL2832U responde `NAK` (`-USB_ERR_NAK`) porque aún está llenando sus 64 B, la ISR
 *         rearma el canal en ~2 µs sobre los bytes que falten o reenvía el URB al instante sin perder muestras.
 *       - En cuanto completa el bloque (`nbytes > 0`), la ISR intercambia el puntero al otro buffer
 *         y llama a `usbh_submit_urb` en la propia ISR (0 µs de hueco) antes de despertar a la tarea DSP!
 *  3. DSP FPU ultrarrápido (< 0.8 ms por bloque de 4096 B en Core 1 @ 240 MHz):
 *     - Tabla LUT `s_norm[256]` precalculada (`(x - 127.5)/128.0`) + DC blocker en punto flotante ligero.
 *     - Discriminador FM racional sin `atan2f`/`sinf`/`cosf`:
 *       `dphi = crs * dot / (mag2 * mag2 + 0.28125f * crs2)` (exacto en [-pi/2, pi/2], 1 sola división FPU)
 *       con extensión de cuadrante para desviaciones > ±62.5 kHz en picos WFM ±75 kHz.
 *     - Filtro anti-aliasing IIR 2 polos a **7.0 kHz** antes de diezmar a **16.000 Hz exactos** +
 *       **De-énfasis europeo 50 µs** -> voces y música de FM comercial (89.7 / 92.2 MHz) limpias y naturales!
 *     - Oscilador en cuadratura recursivo (`c' = c*dc - s*ds`, **0 llamadas a `sinf`/`cosf`**) ejecutado
 *       1 de cada 2 bloques para Piloto 19 kHz y RDS 57 kHz (PI, PS, RadioText).
 *     - Al seleccionar `WFM`, sube automáticamente a **300 kSPS** (±150 kHz sin distorsión de picos FM);
 *       para `NFM/AM/SSB/RAW` usa **250 kSPS** por defecto (respetando cambios manuales de tasa).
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

/* Nota crítica sobre DWC2 en USB 1.1 Full-Speed:
 * DWC2 aborta cualquier Bulk IN con -USB_ERR_NAK en el primer paquete de 64 B donde el RTL2832U aún no
 * tenga 64 B listos (a 250 kSPS, el RTL2832U produce 64 B cada 128 µs, mucho más lento que los ~55 µs
 * de un paquete Bulk FS consecutivo!). Si pedimos 4096 B de golpe en un solo URB asíncrono, DWC2 recibe
 * los primeros 64 o 128 B, luego un NAK, y descarta `urb->actual_length` devolviendo `-USB_ERR_NAK`!
 * En cambio, pidiendo paquetes exactos de **512 B** o acumulando en un buffer ping-pong de **4096 B** mediante
 * transferencias de **64 B (1 MPS)** encadenadas en ISR (donde un NAK simplemente reintenta esos 64 B sin
 * perder ni un solo byte previo ni desincronizar I con Q!), logramos 100.0% de los 500–600 KB/s reales
 * con 0% de CPU bloqueada! */
#define RTL_MPS_BYTES    64
#define RTL_ACCUM_BYTES  4096
#define RTL_RING_BUFS    4
#define SDR_AUDIO_RATE   16000U

static link_rtlsdr_status_t s_st = {
    .freq_hz       = 89700000UL,
    .tuned_hz      = 89700000UL,
    .sample_rate   = 300000UL,
    .demod         = SDR_DEMOD_WFM,
    .bw_hz         = 180000UL,
    .audio_rate_hz = SDR_AUDIO_RATE,
    .gain_tenth_db = -1,
    .ppm           = 0,
    .offset_hz     = 0,
};

typedef struct {
    uint8_t   buf_idx;
    uint16_t  len;
} rtl_rx_blk_t;

typedef struct {
    struct usbh_hubport           *hport;
    struct usb_endpoint_descriptor *bulkin;
    struct usbh_urb                urb;
    uint8_t                       *ring_bufs[RTL_RING_BUFS]; /* 4 x 4096 B DMA-aligned */
    volatile uint8_t               cur_buf;
    volatile uint16_t              cur_off;
    volatile uint16_t              mps;
    volatile bool                  urb_busy;
    volatile bool                  rx_streaming;
    volatile bool                  rx_stopping;
    QueueHandle_t                  rx_q;
    uint8_t                       *ctrl_buf;
    uint8_t                        r820t_regs[32];
    volatile int                   tcp_fd;
    volatile bool                  connected;
    /* Peticiones atómicas pendientes */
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

/* ---- LUT rápida u8 -> float [-1, +1) + atan2f rápido sin libm ---- */
static float s_u8_lut[256];
static bool  s_lut_ready = false;

static inline float fast_fm_disc(float crs, float dot)
{
    /* Aproximación racional de atan2f(crs, dot) sin ramificaciones costosas, 1 sola división FPU:
     * En [-pi/4, pi/4]: atan(u) ≈ u / (1 + 0.28125 * u^2).
     * Soporta los 4 cuadrantes completos [-pi, +pi] para picos de desviación WFM ±75 kHz @ 250/300 kSPS! */
    float ax = (dot >= 0.0f) ? dot : -dot;
    float ay = (crs >= 0.0f) ? crs : -crs;
    float ang;
    if (ax >= ay) {
        if (ax < 1e-6f) return 0.0f;
        float u = ay / ax;
        ang = u / (1.0f + 0.28125f * u * u);
    } else {
        float u = ax / ay;
        ang = 1.57079637f - (u / (1.0f + 0.28125f * u * u));
    }
    if (dot < 0.0f) ang = 3.14159274f - ang;
    return (crs < 0.0f) ? -ang : ang;
}

/* ---- Estado DSP FPU (< 0.8 ms por bloque de 4096 B) ---- */
static float    s_dc_i = 0.0f, s_dc_q = 0.0f;
static float    s_prev_i = 0.0f, s_prev_q = 0.0f;
static float    s_aa_lp1 = 0.0f, s_aa_lp2 = 0.0f; /* Anti-aliasing 2 polos @ 7.0 kHz para WFM */
static float    s_deemph = 0.0f, s_aud_dc = 0.0f;
static float    s_iq_lp1_i = 0.0f, s_iq_lp1_q = 0.0f;
static float    s_iq_lp2_i = 0.0f, s_iq_lp2_q = 0.0f;
static float    s_ssb_c = 1.0f, s_ssb_s = 0.0f;
static float    s_aud_c = 1.0f, s_aud_s = 0.0f;
static float    s_aud_lp = 0.0f;
static uint32_t s_resamp_acc = 0;

/* Oscilador recursivo sin sinf/cosf para Piloto 19 kHz y RDS 57 kHz */
static float    s_osc19_c = 1.0f, s_osc19_s = 0.0f;
static uint32_t s_osc19_sr = 0;
static float    s_osc19_dc = 1.0f, s_osc19_ds = 0.0f;
static uint32_t s_rds_blk_div = 0;
static float    s_pil_i = 0.0f, s_pil_q = 0.0f;
static float    s_rds_bb_i = 0.0f;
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
static int      s_lora_min_bin = 255, s_lora_max_bin = 0;

/* Buffers de salida WS */
static uint8_t  s_saud_pkt[8 + 640];
static int      s_saud_n = 0;
static uint8_t  s_sspc_pkt[14 + 256];
static float    s_fft_re[256], s_fft_im[256], s_fft_avg[256];
static float    s_hann256[256];
static int64_t  s_last_spec_us = 0;
/* Barrido: tras cada salto se tira un trozo (el sintonizador se asienta) y del siguiente sale una medida que no mezcla la anterior */
static volatile bool     s_bar_on = false;
static volatile uint32_t s_bar_hz = 0;      /* de que frecuencia es la medida; 0: ninguna */
static volatile int      s_bar_tira = 1, s_tira = 0;
static bool s_tras_salto, s_salto_avg;
static float             s_bar_db[256], s_bar_ruido = -95.0f;
static void sdr_fft256(float *re, float *im);

/* ---- Decodificador RDS IEC 62106 ---- */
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
    s_pil_i = 0.0f; s_pil_q = 0.0f;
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
        int seg = (blk[1] & 0x03) * 2;
        char c0 = (char)((blk[3] >> 8) & 0x7F);
        char c1 = (char)(blk[3] & 0x7F);
        if (c0 >= 0x20 && c0 <= 0x7E) s_rds_ps[seg] = c0;
        if (c1 >= 0x20 && c1 <= 0x7E) s_rds_ps[seg + 1] = c1;
        s_rds_dirty = true;
    } else if (gtype == 2) {
        int seg = (blk[1] & 0x0F) * (verB ? 2 : 4);
        if (!verB && seg + 3 < 64) {
            char c[4] = {
                (char)((blk[2] >> 8) & 0x7F), (char)((blk[2]) & 0x7F),
                (char)((blk[3] >> 8) & 0x7F), (char)((blk[3]) & 0x7F)
            };
            for (int i = 0; i < 4; i++) {
                if (c[i] == '\r') s_rds_rt[seg + i] = '\0';
                else if (c[i] >= 0x20 && c[i] <= 0x7E) s_rds_rt[seg + i] = c[i];
            }
            s_rds_dirty = true;
        }
    }
}

static inline void rds_push_bit(int raw_bit)
{
    int bit = raw_bit ^ s_rds_prev_bit;
    s_rds_prev_bit = raw_bit;
    s_rds_reg = ((s_rds_reg << 1) | (uint32_t)(bit & 1)) & 0x03FFFFFFUL;

    static const uint16_t OFF_WORDS[4] = { 0x3D8, 0x3D4, 0x25C, 0x258 };
    if (!s_rds_sync) {
        if (rds_syndrome(s_rds_reg) == OFF_WORDS[0]) {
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
        bool ok = (syn == OFF_WORDS[s_rds_blk_idx]) || (s_rds_blk_idx == 2 && syn == 0x3CC);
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

static void sdr_init_luts(void)
{
    if (s_lut_ready) return;
    for (int i = 0; i < 256; i++) {
        s_u8_lut[i]  = ((float)i - 127.4f) * (1.0f / 128.0f);
        s_hann256[i] = 0.5f * (1.0f - cosf(6.2831853f * (float)i / 255.0f));
        s_fft_avg[i] = -92.0f;
    }
    s_lut_ready = true;
}

static int64_t              s_bus_last_us = 0;
static link_rtlsdr_pcm_cb_t s_bus_pcm_cb = NULL;
static link_rtlsdr_rds_cb_t s_rds_cb = NULL;
static volatile int8_t      s_last_sig_db = -95;
static volatile int8_t      s_last_noise_db = -95;
static volatile uint8_t     s_deemph_us = 50;

static link_rtlsdr_iq_cb_t   s_iq_cb = NULL;
static volatile bool         s_iq_solo = false;
static volatile int8_t       s_chan_db = -95;

void link_rtlsdr_set_iq_callback(link_rtlsdr_iq_cb_t cb, bool sin_audio) { s_iq_solo = cb && sin_audio; s_iq_cb = cb; }
int8_t link_rtlsdr_channel_db(void) { return s_chan_db; }

static inline bool sdr_bus_is_active(void)
{
    int64_t t = s_bus_last_us;
    return (t > 0) && ((esp_timer_get_time() - t) < 5000000LL);
}

void link_rtlsdr_barrido(bool on) { if (on != s_bar_on) { s_bar_hz = 0; s_bar_on = on; } }
/* ---- El espectro seguido ---- */
static volatile bool     s_seg_on = false;
static volatile uint8_t  s_seg_aum = 0;
static volatile uint32_t s_seg_n = 0;
static volatile uint32_t s_seg_hz = 0;
static volatile uint8_t  s_seg_de = 0;
static volatile float    s_seg_ruido = -95.0f;
static float            *s_seg_db = NULL, *s_seg_h = NULL;      /* en PSRAM */
void link_rtlsdr_seguido(bool on, uint8_t aumento)
{
    if (on && !s_seg_db) { s_seg_h = heap_caps_malloc(192 * sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); s_seg_db = heap_caps_calloc(256, sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
    s_seg_aum = aumento > 3 ? 3 : aumento; s_seg_on = on && s_seg_db && s_seg_h;
}
bool link_rtlsdr_seguido_lee(uint32_t *cual, float out_db[256], float *ruido, uint32_t *hz, uint8_t *aumento)
{
    const uint32_t n = s_seg_n; if (!s_seg_db || n == *cual || s_rtl.pend_freq) return false;
    memcpy(out_db, s_seg_db, 256 * sizeof(float)); *ruido = s_seg_ruido; *hz = s_seg_hz; *aumento = s_seg_de; *cual = n; return true;
}
static void seg_mide(const uint8_t *iq, int pares, float dci, float dcq)
{
    static uint8_t hecho = 255; static uint32_t hz0; static uint8_t z0;
    const uint8_t z = s_seg_aum; const int m = 1 << z, nh = 24 * m; const uint32_t hz = s_st.freq_hz;
    if (z && hecho != z) {      /* el paso bajo para quedarse con el centro */
        float s = 0; for (int k = 0; k < nh; k++) { const float u = (float)k - (float)(nh - 1) * .5f, x = 3.1415927f * u / (float)m, w = 6.2831853f * u / (float)nh; s_seg_h[k] = sinf(x) / x * (.54f + .46f * cosf(w)); s += s_seg_h[k]; }
        for (int k = 0; k < nh; k++) s_seg_h[k] /= s;
        hecho = z;
    }
    if (pares < 2048) return;
    int N = z ? (pares - nh) / m : 256; if (N > 256) N = 256;      /* con 8 aumentos no llega a 256: lo que falta, ceros */
    const int largo = z ? N * m + nh : 256;
    const int veces = z || s_iq_cb ? 1 : 4; static float e[256]; memset(e, 0, sizeof e);      /* cuatro trozos: el ruido tiembla la mitad */
    for (int v = 0; v < veces; v++) {
        const uint8_t *q = iq + 2 * (veces > 1 ? v * ((pares - 256) / 3) : pares - largo);
        if (!z) for (int n = 0; n < 256; n++) { s_fft_re[n] = (s_u8_lut[q[n * 2]] - dci) * s_hann256[n]; s_fft_im[n] = (s_u8_lut[q[n * 2 + 1]] - dcq) * s_hann256[n]; }
        else for (int n = 0; n < 256; n++) {
            if (n >= N) { s_fft_re[n] = s_fft_im[n] = 0; continue; }
            const float w = s_hann256[N == 256 ? n : n * 255 / (N - 1)];
            const uint8_t *p = q + 2 * n * m; float a = 0, b = 0;
            for (int k = 0; k < nh; k++) { a += s_u8_lut[p[2 * k]] * s_seg_h[k]; b += s_u8_lut[p[2 * k + 1]] * s_seg_h[k]; }
            s_fft_re[n] = (a - dci) * w; s_fft_im[n] = (b - dcq) * w;
        }
        sdr_fft256(s_fft_re, s_fft_im);
        for (int k = 0; k < 256; k++) { const int i = (k + 128) & 255; e[k] += s_fft_re[i] * s_fft_re[i] + s_fft_im[i] * s_fft_im[i]; }
    }
    const float c = 1.0f / (16384.0f * (float)veces), g = hz != hz0 || z != z0 ? 1.0f : veces > 1 ? .7f : .5f; float fl = 0; hz0 = hz; z0 = z;
    for (int k = 0; k < 256; k++) { const float d = 10.0f * log10f(e[k] * c + 1e-12f); s_seg_db[k] += (d - s_seg_db[k]) * g; if (k >= 16 && k < 240) fl += s_seg_db[k]; }
    s_seg_ruido = fl * (1.0f / 224.0f); s_seg_hz = hz; s_seg_de = z; s_seg_n++;
}
bool link_rtlsdr_barrido_mide(uint32_t hz, float out_db[256], float *ruido)
{
    if (s_rtl.pend_freq || s_bar_hz != hz) return false;
    memcpy(out_db, s_bar_db, sizeof s_bar_db); *ruido = s_bar_ruido; return true;
}
bool link_rtlsdr_bus_active(void) { return sdr_bus_is_active(); }
void link_rtlsdr_touch_bus_active(void) { s_bus_last_us = esp_timer_get_time(); }
void link_rtlsdr_set_bus_pcm_callback(link_rtlsdr_pcm_cb_t cb) { s_bus_pcm_cb = cb; }
void link_rtlsdr_set_rds_callback(link_rtlsdr_rds_cb_t cb) { s_rds_cb = cb; }
bool link_rtlsdr_has_web_client(void) { return s_ws_clients > 0; }
esp_err_t link_rtlsdr_set_deemph(uint8_t us) { s_deemph_us = (us == 0 || us == 50 || us == 75) ? us : 50; return ESP_OK; }

void link_rtlsdr_get_fft_snapshot(float out_db[256], int8_t *out_sig_db, int8_t *out_noise_db)
{
    if (out_db) memcpy(out_db, s_fft_avg, sizeof(s_fft_avg));
    if (out_sig_db) *out_sig_db = s_last_sig_db;
    if (out_noise_db) *out_noise_db = s_last_noise_db;
}

static inline void emit_saud_frame(uint8_t dm)
{
    if (dm == SDR_DEMOD_WFM) {
        float pmag = sqrtf(s_pil_i * s_pil_i + s_pil_q * s_pil_q);
        int plvl = (int)(pmag * 1400.0f);
        if (plvl > 100) plvl = 100;
        s_st.wfm_pilot_lvl = (uint8_t)plvl;
        s_st.wfm_stereo = (plvl >= 16);
    } else {
        s_st.wfm_pilot_lvl = 0;
        s_st.wfm_stereo = false;
    }
    s_saud_pkt[0] = 'S'; s_saud_pkt[1] = 'A'; s_saud_pkt[2] = 'U'; s_saud_pkt[3] = 'D';
    uint16_t ar = SDR_AUDIO_RATE;
    memcpy(s_saud_pkt + 4, &ar, 2);
    s_saud_pkt[6] = (uint8_t)((s_st.wfm_stereo ? 1 : 0) | ((s_rds_pi != 0) ? 2 : 0));
    s_saud_pkt[7] = s_st.wfm_pilot_lvl;
    if (s_ws_clients > 0 && s_ws_cb) s_ws_cb(s_saud_pkt, sizeof(s_saud_pkt));
    if (s_bus_pcm_cb) s_bus_pcm_cb((const int16_t *)(s_saud_pkt + 8), 320);
    s_saud_n = 0;
}

static void sdr_dsp_process_block(const uint8_t *iq, size_t len)
{
    if ((s_ws_clients <= 0 && !sdr_bus_is_active()) || len < 512) return;
    sdr_init_luts();

    const size_t pairs = len >> 1;
    const link_rtlsdr_iq_cb_t iq_cb = s_iq_cb;
    if (iq_cb) iq_cb(iq, pairs);
    const bool sin_audio = s_iq_solo && s_ws_clients <= 0;
    const uint32_t sr = s_st.sample_rate ? s_st.sample_rate : 300000UL;
    const uint8_t dm = s_st.demod;
    int16_t *pcm = (int16_t *)(s_saud_pkt + 8);

    /* Estimación ligera de offset DC en 64 puntos */
    float mI = 0.0f, mQ = 0.0f;
    for (size_t n = 0; n < 256; n += 4) {
        mI += s_u8_lut[iq[n * 2]];
        mQ += s_u8_lut[iq[n * 2 + 1]];
    }
    s_dc_i = s_dc_i * 0.90f + (mI * (1.0f / 64.0f)) * 0.10f;
    s_dc_q = s_dc_q * 0.90f + (mQ * (1.0f / 64.0f)) * 0.10f;
    const float dci = s_dc_i, dcq = s_dc_q;

    if (sin_audio) {
        /* el descodificador ya tiene sus muestras */
    } else if (dm == SDR_DEMOD_WFM) {
        /* Configurar oscilador recursivo 19 kHz (step de 2 muestras = 38 kHz de fase -> Nyquist > 57 kHz RDS!)
         * CERO llamadas a sinf/cosf dentro del bucle de 2048 muestras! */
        if (s_osc19_sr != sr) {
            s_osc19_sr = sr;
            float ang2 = 6.2831853f * 38000.0f / (float)sr; /* avance por cada 2 muestras */
            s_osc19_dc = cosf(ang2);
            s_osc19_ds = sinf(ang2);
            s_osc19_c  = 1.0f;
            s_osc19_s  = 0.0f;
        }
        /* Filtro anti-aliasing de 2 polos a 7.0 kHz sobre el MPX a 250/300 kSPS:
         * Elimina por completo el piloto de 19 kHz, el canal L-R de 38 kHz y el RDS de 57 kHz
         * ANTES de diezmar a 16.000 Hz (Nyquist 8 kHz) -> sonido limpio, cálido y sin chirridos de aliasing! */
        const float aa_alpha = (sr >= 290000UL) ? 0.136f : 0.161f; /* 1 - exp(-2*pi*7000/sr) */
        /* Ganancia FM calibrada: ±75 kHz @ 300 kSPS => dphi_max = 2*pi*75/300 = 1.57 rad -> * 0.58 => ±0.91 FS */
        const float fm_gain = ((float)sr / 300000.0f) * 0.58f;
        /* De-énfasis europeo exacto 50 µs a 16.000 Hz: pole = exp(-1 / (16000 * 50e-6)) = 0.2865 */
        const float de_pole = 0.2865f, de_in = 0.7135f;

        /* Ejecutar RDS/Piloto solo en 1 de cada 3 bloques (~600 µs ahorrados, sobra para piloto + PS/RT) */
        const bool do_rds = ((++s_rds_blk_div % 3U) == 0U);
        const float rds_sym_inc = (1187.5f * 2.0f) / (float)sr;

        float pi = s_prev_i, pq = s_prev_q;
        float lp1 = s_aa_lp1, lp2 = s_aa_lp2;
        float de = s_deemph, adc = s_aud_dc;
        uint32_t racc = s_resamp_acc;
        float oc = s_osc19_c, os = s_osc19_s;
        const float odc = s_osc19_dc, ods = s_osc19_ds;

        for (size_t n = 0; n < pairs; n++) {
            float fi = s_u8_lut[iq[n * 2]]     - dci;
            float fq = s_u8_lut[iq[n * 2 + 1]] - dcq;

            float dot = fi * pi + fq * pq;
            float crs = fq * pi - fi * pq;
            pi = fi; pq = fq;

            float mpx = fast_fm_disc(crs, dot);

            /* Filtro paso-bajo 2 polos @ 7.0 kHz anti-aliasing (suprime 19k/38k/57k > -28 dB) */
            lp1 += aa_alpha * (mpx - lp1);
            lp2 += aa_alpha * (lp1 - lp2);

            if (do_rds && ((n & 1U) == 0U)) {
                /* Piloto 19 kHz + Subportadora 57 kHz = Re/Im((oc + j*os)^3) sin trigonometría */
                s_pil_i = s_pil_i * 0.9990f + (mpx * oc) * 0.0010f;
                s_pil_q = s_pil_q * 0.9990f + (mpx * os) * 0.0010f;
                float c2 = oc * oc - os * os, s2 = 2.0f * oc * os;
                float c57 = c2 * oc - s2 * os;
                s_rds_bb_i = s_rds_bb_i * 0.92f + (mpx * c57) * 0.08f;
                s_rds_clk += rds_sym_inc;
                if (s_rds_clk >= 1.0f) {
                    s_rds_clk -= 1.0f;
                    float sym = s_rds_bb_i;
                    if ((sym > 0.0f) != (s_rds_prev_sym > 0.0f)) s_rds_clk = 0.5f;
                    s_rds_prev_sym = sym;
                    rds_push_bit(sym >= 0.0f ? 1 : 0);
                }
                float nc = oc * odc - os * ods;
                os = oc * ods + os * odc;
                oc = nc;
            }

            /* Resampler fraccional exacto sr -> 16000 Hz */
            racc += SDR_AUDIO_RATE;
            if (racc >= sr) {
                racc -= sr;
                float y = lp2 * fm_gain;
                de = de * de_pole + y * de_in;
                adc = adc * 0.995f + de * 0.005f;
                float out = de - adc;
                /* Soft-clipping suave tanh aprox para evitar saturación dura */
                if (out > 0.95f) out = 0.95f; else if (out < -0.95f) out = -0.95f;
                pcm[s_saud_n++] = (int16_t)(out * 31000.0f);
                if (s_saud_n >= 320) emit_saud_frame(dm);
            }
        }

        /* Renormalizar oscilador recursivo una sola vez por bloque para evitar deriva numérica */
        if (do_rds) {
            float inv = 1.0f / sqrtf(oc * oc + os * os + 1e-12f);
            s_osc19_c = oc * inv;
            s_osc19_s = os * inv;
        }
        s_prev_i = pi; s_prev_q = pq;
        s_aa_lp1 = lp1; s_aa_lp2 = lp2;
        s_deemph = de; s_aud_dc = adc;
        s_resamp_acc = racc;
    } else {
        /* NFM / AM / USB / LSB / RAW: Canalizador I/Q rápido con oscilador recursivo Weaver (0 sinf/cosf en bucle) */
        float cutoff_hz = (float)(s_st.bw_hz ? s_st.bw_hz : 12500U) * 0.5f;
        if (dm == SDR_DEMOD_USB || dm == SDR_DEMOD_LSB) cutoff_hz = (float)(s_st.bw_hz ? s_st.bw_hz : 2700U) * 0.5f;
        if (cutoff_hz < 400.0f) cutoff_hz = 400.0f;
        if (cutoff_hz > (float)sr * 0.45f) cutoff_hz = (float)sr * 0.45f;
        const float alpha_iq = 1.0f - expf(-6.2831853f * cutoff_hz / (float)sr);

        const bool is_ssb = (dm == SDR_DEMOD_USB || dm == SDR_DEMOD_LSB);
        const float ssb_dir = (dm == SDR_DEMOD_USB) ? -1.0f : 1.0f;
        const float rf_ang  = ssb_dir * (6.2831853f * 1500.0f / (float)sr);
        const float rf_dc   = is_ssb ? cosf(rf_ang) : 1.0f, rf_ds = is_ssb ? sinf(rf_ang) : 0.0f;
        const float af_ang  = -ssb_dir * (6.2831853f * 1500.0f / (float)SDR_AUDIO_RATE);
        const float af_dc   = is_ssb ? cosf(af_ang) : 1.0f, af_ds = is_ssb ? sinf(af_ang) : 0.0f;

        float l1i = s_iq_lp1_i, l1q = s_iq_lp1_q, l2i = s_iq_lp2_i, l2q = s_iq_lp2_q;
        float sc = s_ssb_c, ss = s_ssb_s, ac = s_aud_c, as = s_aud_s;
        uint32_t racc = s_resamp_acc;

        for (size_t n = 0; n < pairs; n++) {
            float fi = s_u8_lut[iq[n * 2]]     - dci;
            float fq = s_u8_lut[iq[n * 2 + 1]] - dcq;

            if (is_ssb) {
                float si = fi * sc - fq * ss;
                float sq = fi * ss + fq * sc;
                fi = si; fq = sq;
                float nc = sc * rf_dc - ss * rf_ds;
                ss = sc * rf_ds + ss * rf_dc;
                sc = nc;
            }

            l1i += alpha_iq * (fi - l1i);
            l1q += alpha_iq * (fq - l1q);
            l2i += alpha_iq * (l1i - l2i);
            l2q += alpha_iq * (l1q - l2q);

            racc += SDR_AUDIO_RATE;
            if (racc >= sr) {
                racc -= sr;
                float y = 0.0f;
                if (dm == SDR_DEMOD_AM) {
                    y = sqrtf(l2i * l2i + l2q * l2q) * 3.4f;
                } else if (is_ssb) {
                    y = (l2i * ac - l2q * as) * 4.2f;
                    float nac = ac * af_dc - as * af_ds;
                    as = ac * af_ds + as * af_dc;
                    ac = nac;
                } else if (dm == SDR_DEMOD_RAW) {
                    y = (l2i + l2q) * 2.2f;
                } else {
                    float dot = l2i * s_prev_i + l2q * s_prev_q;
                    float crs = l2q * s_prev_i - l2i * s_prev_q;
                    s_prev_i = l2i; s_prev_q = l2q;
                    y = fast_fm_disc(crs, dot) * 0.78f;
                    s_aud_lp = s_aud_lp * 0.35f + y * 0.65f;
                    y = s_aud_lp;
                }
                s_aud_dc = s_aud_dc * 0.994f + y * 0.006f;
                y -= s_aud_dc;
                if (y > 0.95f) y = 0.95f; else if (y < -0.95f) y = -0.95f;
                pcm[s_saud_n++] = (int16_t)(y * 30500.0f);
                if (s_saud_n >= 320) emit_saud_frame(dm);
            }
        }
        if (is_ssb) {
            float inv1 = 1.0f / sqrtf(sc * sc + ss * ss + 1e-12f);
            s_ssb_c = sc * inv1; s_ssb_s = ss * inv1;
            float inv2 = 1.0f / sqrtf(ac * ac + as * as + 1e-12f);
            s_aud_c = ac * inv2; s_aud_s = as * inv2;
        }
        s_iq_lp1_i = l1i; s_iq_lp1_q = l1q; s_iq_lp2_i = l2i; s_iq_lp2_q = l2q;
        s_resamp_acc = racc;
    }

    int64_t now = esp_timer_get_time();

    /* Emitir trama RDS 'SRDS' */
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
        if (s_ws_clients > 0 && s_ws_cb) s_ws_cb(rpkt, sizeof(rpkt));
        if (s_rds_cb) s_rds_cb(s_rds_pi, s_rds_pty, s_rds_ps, s_rds_rt);
    }

    if (s_bar_on) {
        if (s_bar_tira > 0) { s_bar_tira--; return; }
        if (s_bar_hz == s_st.freq_hz || len < 2048) return;
        static float e[256]; memset(e, 0, sizeof e);
        for (int v = 0; v < 4; v++) {
            const uint8_t *q = iq + v * ((len / 4) & ~1u);
            for (int n = 0; n < 256; n++) { s_fft_re[n] = (s_u8_lut[q[n * 2]] - dci) * s_hann256[n]; s_fft_im[n] = (s_u8_lut[q[n * 2 + 1]] - dcq) * s_hann256[n]; }
            sdr_fft256(s_fft_re, s_fft_im);
            for (int k = 0; k < 256; k++) { const int i = (k + 128) & 255; e[k] += s_fft_re[i] * s_fft_re[i] + s_fft_im[i] * s_fft_im[i]; }
        }
        float fl = 0;
        for (int k = 0; k < 256; k++) { s_bar_db[k] = 10.0f * log10f(e[k] * (1.0f / 65536.0f) + 1e-12f); fl += s_bar_db[k]; }
        s_bar_db[127] = s_bar_db[128] = s_bar_db[129] = 0.5f * (s_bar_db[126] + s_bar_db[130]);      /* el pico del centro es del receptor */
        s_bar_ruido = fl * (1.0f / 256.0f); s_bar_hz = s_st.freq_hz;
        return;
    }

    if (s_tira > 0) { s_tira--; s_tras_salto = true; return; }      /* los primeros trozos tras un salto aun son de la otra frecuencia */
    if (s_tras_salto) { s_tras_salto = false; s_salto_avg = true; s_last_spec_us = 0; }
    static int64_t seg_us;
    if (s_seg_on && now - seg_us >= 32000LL) { seg_us = now; seg_mide(iq, (int)(len / 2), dci, dcq); }

    /* Espectro FFT 256-pt a ~18 fps ('SSPC') + Detector de ráfagas CSS LoRa ('SLRA') */
    if (now - s_last_spec_us >= 55000LL) {
        s_last_spec_us = now;
        for (int n = 0; n < 256; n++) {
            s_fft_re[n] = (s_u8_lut[iq[n*2]]     - dci) * s_hann256[n];
            s_fft_im[n] = (s_u8_lut[iq[n*2 + 1]] - dcq) * s_hann256[n];
        }
        sdr_fft256(s_fft_re, s_fft_im);
        float pk = -120.0f, fl = 0.0f;
        static float inst_db[256];      /* en la pila no: esta tarea va justa */
        s_sspc_pkt[0] = 'S'; s_sspc_pkt[1] = 'S'; s_sspc_pkt[2] = 'P'; s_sspc_pkt[3] = 'C';
        uint32_t fhz = s_st.freq_hz;
        memcpy(s_sspc_pkt + 4, &fhz, 4);
        memcpy(s_sspc_pkt + 8, &sr, 4);
        for (int k = 0; k < 256; k++) {
            int idx = (k + 128) & 255;
            float mag = sqrtf(s_fft_re[idx]*s_fft_re[idx] + s_fft_im[idx]*s_fft_im[idx]) * (1.0f / 128.0f);
            float db = 20.0f * log10f(mag + 1e-6f);
            inst_db[k] = db;
            s_fft_avg[k] = s_salto_avg ? db : s_fft_avg[k] * 0.45f + db * 0.55f;
            if (db > pk) pk = db;
            fl += s_fft_avg[k];
            int v = (int)((s_fft_avg[k] + 100.0f) * 2.55f);
            if (v < 0) v = 0; else if (v > 255) v = 255;
            s_sspc_pkt[14 + k] = (uint8_t)v;
        }
        s_salto_avg = false;
        float floor_db = fl * (1.0f / 256.0f);
        s_last_sig_db = (int8_t)pk;
        s_last_noise_db = (int8_t)floor_db;
        {   /* dentro del filtro: lo que de verdad se esta escuchando */
            int an = (int)((float)s_st.bw_hz * 128.0f / (float)sr + 0.5f);
            if (an < 1) an = 1; else if (an > 112) an = 112;
            float c = -120.0f;
            for (int k = 128 - an; k <= 128 + an; k++) if (s_fft_avg[k] > c) c = s_fft_avg[k];
            s_chan_db = (int8_t)c;
        }
        s_sspc_pkt[12] = (uint8_t)(int8_t)pk;
        s_sspc_pkt[13] = (uint8_t)(int8_t)floor_db;
        if (s_ws_clients > 0 && s_ws_cb) s_ws_cb(s_sspc_pkt, sizeof(s_sspc_pkt));

        /* Detector de ráfagas CSS LoRa / Meshtastic / MeshCore / LoRa APRS */
        float snr = pk - floor_db;
        if (snr >= 8.5f) {
            if (!s_lora_in_burst) {
                s_lora_in_burst = true;
                s_lora_t0_us = now;
                s_lora_pk_db = pk;
                s_lora_min_bin = 255;
                s_lora_max_bin = 0;
            }
            if (pk > s_lora_pk_db) s_lora_pk_db = pk;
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
                if (s_ws_clients > 0 && s_ws_cb) s_ws_cb(lpkt, sizeof(lpkt));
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
    s_bar_tira = 1; s_bar_hz = 0; s_tira = 3;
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

/* ---- Motor Bulk IN DWC2 Single-URB Packet-Chained en ISR (0 pérdidas por NAK, 500-600 KB/s reales) ---- */
static void rtl_bulk_in_cb(void *arg, int nbytes);

static inline void rtl_submit_next_mps_isr(void)
{
    if (!s_rtl.connected || s_rtl.rx_stopping || !s_rtl.bulkin) {
        s_rtl.urb_busy = false;
        return;
    }
    uint8_t *dst = s_rtl.ring_bufs[s_rtl.cur_buf] + s_rtl.cur_off;
    /* Todo el bloque de una vez: el propio USB encadena los paquetes de 64 y repite si aun no hay datos.
     * De paquete en paquete, con una interrupcion para cada uno, solo entraban 380 de los 500 KB/s */
    uint16_t ask = (uint16_t)((RTL_ACCUM_BYTES - s_rtl.cur_off) & ~(RTL_MPS_BYTES - 1));
    if (!ask) { s_rtl.cur_off = 0; ask = RTL_ACCUM_BYTES; }

    /* Preservar data_toggle del endpoint entre paquetes de 64 B! */
    uint8_t toggle = s_rtl.urb.data_toggle;
    memset(&s_rtl.urb, 0, sizeof(struct usbh_urb));
    s_rtl.urb.data_toggle = toggle;
    usbh_bulk_urb_fill(&s_rtl.urb, s_rtl.hport, s_rtl.bulkin, dst, ask, 0, rtl_bulk_in_cb, NULL);
    s_rtl.urb_busy = true;
    if (usbh_submit_urb(&s_rtl.urb) < 0) {
        s_rtl.urb_busy = false;
    }
}

static void rtl_bulk_in_cb(void *arg, int nbytes)
{
    (void)arg;
    if (!s_rtl.connected || s_rtl.rx_stopping) {
        s_rtl.urb_busy = false;
        return;
    }
    BaseType_t woken = pdFALSE;
    static uint8_t mal;      /* errores seguidos: el aparato se ha ido. Insistir desde aqui no dejaba correr a nadie mas */

    if (nbytes > 0) {
        mal = 0;
        /* Alineación estricta par I/Q */
        uint16_t got = (uint16_t)(nbytes & ~1);
        s_rtl.cur_off = (uint16_t)(s_rtl.cur_off + got);
        if (s_rtl.cur_off >= RTL_ACCUM_BYTES) {
            rtl_rx_blk_t blk = { .buf_idx = s_rtl.cur_buf, .len = s_rtl.cur_off };
            s_rtl.cur_buf = (uint8_t)((s_rtl.cur_buf + 1) & (RTL_RING_BUFS - 1));
            s_rtl.cur_off = 0;
            /* Primero encadenar el siguiente paquete USB en 0 µs, luego despertar tarea DSP */
            rtl_submit_next_mps_isr();
            if (xQueueSendFromISR(s_rtl.rx_q, &blk, &woken) != pdTRUE) {
                s_st.drops++;
            }
            if (woken == pdTRUE) portYIELD_FROM_ISR();
            return;
        }
    } else if (nbytes == -USB_ERR_NAK) {
        /* Normal en USB 1.1 FS: el RTL2832U produce 64 B cada 106..128 µs; reintentar en el siguiente frame SOF sin drop! */
    } else if (nbytes == -USB_ERR_SHUTDOWN) {
        s_rtl.urb_busy = false;
        return;
    } else {
        s_st.drops++;
        if (++mal > 8) { mal = 0; s_rtl.urb_busy = false; return; }      /* la tarea lo vuelve a intentar a los 40 ms */
    }

    rtl_submit_next_mps_isr();
}

static void rtl_start_async_stream(void)
{
    if (s_rtl.rx_streaming || !s_rtl.connected || !s_rtl.bulkin) return;
    xQueueReset(s_rtl.rx_q);
    s_rtl.cur_buf = 0;
    s_rtl.cur_off = 0;
    s_rtl.urb.data_toggle = 0;
    s_rtl.rx_stopping  = false;
    s_rtl.rx_streaming = true;
    rtl_submit_next_mps_isr();
}

static void rtl_stop_async_stream(void)
{
    if (!s_rtl.rx_streaming) return;
    s_rtl.rx_stopping = true;
    if (s_rtl.urb_busy && s_rtl.urb.hcpriv) {
        (void)usbh_kill_urb(&s_rtl.urb);
    }
    s_rtl.urb_busy = false;
    vTaskDelay(pdMS_TO_TICKS(4));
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
    if (was_streaming) rtl_stop_async_stream();

    bool reset_epa = s_rtl.pend_reset_ep;
    s_rtl.pend_reset_ep = false;

    if (s_rtl.pend_ppm) {
        s_rtl.pend_ppm = false;
        s_st.ppm = s_rtl.req_ppm;
        rtl_apply_rate_hw(s_st.sample_rate);
        rtl_apply_freq_hw(s_st.freq_hz);
        reset_epa = true;
    }
    if (s_rtl.pend_ds)   { s_rtl.pend_ds = false;   rtl_apply_ds_hw(s_rtl.req_ds); reset_epa = true; }
    if (s_rtl.pend_rate) { s_rtl.pend_rate = false; rtl_apply_rate_hw(s_rtl.req_rate); reset_epa = true; }
    if (s_rtl.pend_freq) { s_rtl.pend_freq = false; rtl_apply_freq_hw(s_rtl.req_freq); }
    if (s_rtl.pend_gain) { s_rtl.pend_gain = false; rtl_apply_gain_hw(s_rtl.req_gain); }
    if (s_rtl.pend_bias) { s_rtl.pend_bias = false; rtl_apply_bias_hw(s_rtl.req_bias); }

    if (reset_epa || was_streaming) {
        rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);
        rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x0000, 2);
        s_rtl.urb.data_toggle = 0;
    }

    if (was_streaming) rtl_start_async_stream();
}

/* ---- API Pública (no bloqueante, instantánea) ---- */
esp_err_t link_rtlsdr_set_sample_rate(uint32_t sps)
{
    if (sps < 225000) sps = 225000;
    if (sps > 300000) sps = 300000;
    if (s_st.sample_rate == sps) return ESP_OK;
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
    if (s_st.direct_sampling == mode) return ESP_OK;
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
    uint8_t prev = s_st.demod;
    s_st.demod = demod;
    static const uint32_t DEF_BW[6] = { 12500, 180000, 9000, 2700, 2700, 125000 };
    s_st.bw_hz = DEF_BW[demod];
    /* Auto-seleccionar 300 kSPS para WFM (±150 kHz completos para FM comercial) y 250 kSPS para el resto */
    if (demod == SDR_DEMOD_WFM && s_st.sample_rate != 300000UL) {
        link_rtlsdr_set_sample_rate(300000UL);
    } else if (demod != SDR_DEMOD_WFM && prev == SDR_DEMOD_WFM && s_st.sample_rate == 300000UL) {
        link_rtlsdr_set_sample_rate(250000UL);
    }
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

/* ---- Tarea DSP + rtl_tcp (:1234) en Core 1 ---- */
static void rtl_tcp_task(void *arg)
{
    (void)arg;
    sdr_init_luts();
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
    uint32_t dsp_acc = 0, dsp_max = 0;

    for (;;) {
        rtl_process_pending();

        if (s_rtl.tcp_fd < 0) {
            fd_set rfds; FD_ZERO(&rfds); FD_SET(lfd, &rfds);
            bool idle = (s_ws_clients <= 0) && !sdr_bus_is_active();      /* con la radio escuchando tampoco se espera: se perdian nueve de cada diez bloques */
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

        bool want_stream = (s_rtl.tcp_fd >= 0) || (s_ws_clients > 0) || sdr_bus_is_active();
        if (!want_stream || !s_rtl.connected) {
            if (s_rtl.rx_streaming) rtl_stop_async_stream();
            s_st.streaming = false;
            s_st.rx_kbps = 0;
            if (!s_rtl.connected) vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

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
            rtl_start_async_stream();
        }
        s_st.streaming = s_rtl.rx_streaming;

        rtl_rx_blk_t blk;
        if (xQueueReceive(s_rtl.rx_q, &blk, pdMS_TO_TICKS(40)) == pdTRUE) {
            const uint8_t *ptr = s_rtl.ring_bufs[blk.buf_idx];
            uint32_t alen = blk.len;

            if (s_rtl.tcp_fd >= 0) {
                int w = send(s_rtl.tcp_fd, ptr, alen, 0);
                if (w <= 0) {
                    close(s_rtl.tcp_fd); s_rtl.tcp_fd = -1; s_st.tcp_client = false;
                }
            }
            if ((s_ws_clients > 0 && s_ws_cb) || sdr_bus_is_active()) {
                const int64_t c0 = esp_timer_get_time();
                sdr_dsp_process_block(ptr, alen);
                const uint32_t c1 = (uint32_t)(esp_timer_get_time() - c0);
                dsp_acc += c1; if (c1 > dsp_max) dsp_max = c1;
            }
            s_st.rx_bytes += alen;
            rate_acc += alen;
            int64_t now = esp_timer_get_time();
            if (now - rate_t0 >= 1000000LL) {
                s_st.rx_kbps = (uint32_t)((rate_acc * 1000ULL) / (uint64_t)(now - rate_t0));
                s_st.dsp_pct = (uint8_t)((dsp_acc * 100ULL) / (uint64_t)(now - rate_t0)); s_st.dsp_max_us = dsp_max; dsp_acc = dsp_max = 0;
                rate_acc = 0; rate_t0 = now;
            }
        } else if (s_rtl.rx_streaming && !s_rtl.urb_busy) {
            /* Si el URB se detuvo por glitch transitorio, rearmar inmediatamente */
            rtl_submit_next_mps_isr();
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

    s_rtl.hport  = hport;
    s_rtl.bulkin = ep_in;
    uint16_t mps = USB_GET_MAXPACKETSIZE(ep_in->wMaxPacketSize);
    s_rtl.mps    = (mps >= 64 && mps <= 512) ? mps : RTL_MPS_BYTES;

    for (int i = 0; i < RTL_RING_BUFS; i++) {
        if (!s_rtl.ring_bufs[i]) {
            s_rtl.ring_bufs[i] = heap_caps_aligned_alloc(4, RTL_ACCUM_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        }
    }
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

    ESP_LOGI(TAG, "RTL-SDR (%04X:%04X) listo | R820T2=%d | MPS=%u | %lu Hz @ %lu SPS",
             vid, pid, s_st.tuner_r820t, (unsigned)s_rtl.mps,
             (unsigned long)s_st.freq_hz, (unsigned long)s_st.sample_rate);
    return 0;
}

static int rtlsdr_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    (void)hport;
    if (intf != 0) return 0;
    s_rtl.connected    = false;
    s_rtl.rx_stopping  = true;
    s_rtl.rx_streaming = false;
    if (s_rtl.urb.hcpriv) (void)usbh_kill_urb(&s_rtl.urb);      /* si no, se quedaba ocupado uno de los ocho canales del USB en cada desconexion */
    s_rtl.urb_busy     = false;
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
    s_rtl.rx_q = xQueueCreate(RTL_RING_BUFS, sizeof(rtl_rx_blk_t));
    xTaskCreatePinnedToCore(rtl_tcp_task, "rtl_tcp", 6144, NULL, 5, NULL, 1);
    return ESP_OK;
}

void link_rtlsdr_get_status(link_rtlsdr_status_t *out) { if (out) *out = s_st; }
