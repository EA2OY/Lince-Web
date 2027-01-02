/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Driver CherryUSB Host RTL2832U + R820T2 (RTL-SDR Blog V3 / genéricos)
 * + Pasarela rtl_tcp (:1234) + Stream /ws/sdr (4096 B/trama).
 *
 * Correcciones de precisión RF:
 *  - IF exacta del R820T2 (3.570.000 Hz) programada en el demodulador RTL2832U (registros 0x19..0x1B).
 *  - Secuencia completa R820T2 (mux de banda + PLL fraccional + SDM + filtro IF + LNA/Mixer/VGA).
 *  - Cola atómica de comandos pendientes (s_pend_*) aplicada en rtl_tcp_task entre transferencias Bulk IN:
 *    CERO colisiones USB Control vs Bulk IN y respuesta HTTP /api/sdr/tune instantánea (<5 ms).
 */
#include "link_rtlsdr.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "lwip/sockets.h"

#include "usbh_core.h"

static const char *TAG = "LINK_RTL";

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

/* 4096 B = 2048 muestras I/Q = 8.2 ms @ 250 kSPS (múltiplo exacto de 64 B FS) */
#define RTL_BULK_CHUNK   4096

static link_rtlsdr_status_t s_st = {
    .freq_hz       = LINK_RTL_DEFAULT_FREQ,
    .sample_rate   = LINK_RTL_DEFAULT_RATE,
    .gain_tenth_db = -1,
};

typedef struct {
    struct usbh_hubport           *hport;
    struct usb_endpoint_descriptor *bulkin;
    uint8_t                       *bulk_buf;
    uint8_t                       *ctrl_buf;
    uint8_t                        r820t_regs[32];
    volatile int                   tcp_fd;
    volatile bool                  connected;
    /* Peticiones atómicas pendientes (aplicadas entre Bulk IN sin colisión USB) */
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
    volatile bool                  pend_reset_ep;
} rtl_dev_t;

static rtl_dev_t           s_rtl = { .tcp_fd = -1 };
static SemaphoreHandle_t   s_rtl_mux = NULL;
static link_rtlsdr_ws_cb_t s_ws_cb = NULL;
static volatile int        s_ws_clients = 0;

/* ---- Motor DSP FPU en ESP32-S3: Demodulador 250 kSPS -> 16 kHz PCM16 + FFT 256-pt @ 15 fps ---- */
static float    s_dc_i = 127.5f, s_dc_q = 127.5f, s_prev_i = 0.0f, s_prev_q = 0.0f;
static float    s_deemph = 0.0f, s_aud_dc = 0.0f;
static uint8_t  s_saud_pkt[4 + 640]; /* 'S','A','U','D' + 320 int16 PCM16 (20 ms @ 16 kHz) */
static int      s_saud_n = 0;
static uint8_t  s_sspc_pkt[4 + 4 + 4 + 2 + 256]; /* 'S','S','P','C' + freq + rate + peak/noise + 256 bins */
static float    s_fft_re[256], s_fft_im[256], s_fft_avg[256];
static float    s_hann256[256];
static bool     s_hann_ready = false;
static int64_t  s_last_spec_us = 0;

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
    float mI = 0.0f, mQ = 0.0f;
    for (size_t n = 0; n < 256; n++) { mI += iq[n * 2]; mQ += iq[n * 2 + 1]; }
    s_dc_i = s_dc_i * 0.85f + (mI * (1.0f / 256.0f)) * 0.15f;
    s_dc_q = s_dc_q * 0.85f + (mQ * (1.0f / 256.0f)) * 0.15f;

    /* 1. Demodulador FPU continuo -> 16 kHz PCM16 ('SAUD', solo 32 KB/s) */
    int dec = (int)(s_st.sample_rate / 16000UL);
    if (dec < 8) dec = 8;
    int out_n = (int)(pairs / (size_t)dec);
    uint8_t dm = s_st.demod;
    int16_t *pcm = (int16_t *)(s_saud_pkt + 4);

    for (int n = 0; n < out_n; n++) {
        size_t base = (size_t)(n * dec * 2);
        float y = 0.0f;
        if (dm == SDR_DEMOD_WFM) {
            /* WFM (±75 kHz): discriminador FM a 250 kSPS completos, luego promediado a 16 kHz */
            float accY = 0.0f;
            for (int d = 0; d < dec; d++) {
                float fi = ((float)iq[base + d*2] - s_dc_i) * (1.0f / 128.0f);
                float fq = ((float)iq[base + d*2 + 1] - s_dc_q) * (1.0f / 128.0f);
                float dot = fi * s_prev_i + fq * s_prev_q;
                float crs = fq * s_prev_i - fi * s_prev_q;
                accY += atan2f(crs, dot + 1e-7f);
                s_prev_i = fi; s_prev_q = fq;
            }
            y = (accY / (float)dec) * 0.85f;
            s_deemph = s_deemph * 0.68f + y * 0.32f;
            y = s_deemph;
        } else {
            /* NFM / AM / USB / LSB: decimación paso-bajo I/Q primero */
            float accI = 0.0f, accQ = 0.0f;
            for (int d = 0; d < dec; d++) {
                accI += ((float)iq[base + d*2] - s_dc_i);
                accQ += ((float)iq[base + d*2 + 1] - s_dc_q);
            }
            float fi = accI / ((float)dec * 128.0f);
            float fq = accQ / ((float)dec * 128.0f);
            if (dm == SDR_DEMOD_AM) {
                y = sqrtf(fi * fi + fq * fq) * 3.0f;
            } else if (dm == SDR_DEMOD_USB || dm == SDR_DEMOD_LSB) {
                y = fi * 3.0f;
            } else {
                float dot = fi * s_prev_i + fq * s_prev_q;
                float crs = fq * s_prev_i - fi * s_prev_q;
                y = atan2f(crs, dot + 1e-7f) * 0.65f;
                s_deemph = s_deemph * 0.72f + y * 0.28f;
                y = s_deemph;
            }
            s_prev_i = fi; s_prev_q = fq;
        }
        s_aud_dc = s_aud_dc * 0.994f + y * 0.006f;
        y -= s_aud_dc;
        if (y > 0.95f) y = 0.95f; else if (y < -0.95f) y = -0.95f;
        pcm[s_saud_n++] = (int16_t)(y * 30000.0f);
        if (s_saud_n >= 320) {
            s_saud_pkt[0] = 'S'; s_saud_pkt[1] = 'A'; s_saud_pkt[2] = 'U'; s_saud_pkt[3] = 'D';
            s_ws_cb(s_saud_pkt, sizeof(s_saud_pkt));
            s_saud_n = 0;
        }
    }

    /* 2. Espectro FFT 256-pt a 15 fps exactos ('SSPC', solo 4 KB/s) */
    int64_t now = esp_timer_get_time();
    if (now - s_last_spec_us >= 66000LL) {
        s_last_spec_us = now;
        for (int n = 0; n < 256; n++) {
            s_fft_re[n] = (((float)iq[n*2] - s_dc_i) * (1.0f / 128.0f)) * s_hann256[n];
            s_fft_im[n] = (((float)iq[n*2 + 1] - s_dc_q) * (1.0f / 128.0f)) * s_hann256[n];
        }
        sdr_fft256(s_fft_re, s_fft_im);
        float pk = -120.0f, fl = 0.0f;
        s_sspc_pkt[0] = 'S'; s_sspc_pkt[1] = 'S'; s_sspc_pkt[2] = 'P'; s_sspc_pkt[3] = 'C';
        uint32_t fhz = s_st.freq_hz, sr = s_st.sample_rate;
        memcpy(s_sspc_pkt + 4, &fhz, 4);
        memcpy(s_sspc_pkt + 8, &sr, 4);
        for (int k = 0; k < 256; k++) {
            int idx = (k + 128) & 255;
            float mag = sqrtf(s_fft_re[idx]*s_fft_re[idx] + s_fft_im[idx]*s_fft_im[idx]) * (1.0f / 128.0f);
            float db = 20.0f * log10f(mag + 1e-6f);
            s_fft_avg[k] = s_fft_avg[k] * 0.55f + db * 0.45f;
            if (s_fft_avg[k] > pk) pk = s_fft_avg[k];
            fl += s_fft_avg[k];
            int v = (int)((s_fft_avg[k] + 100.0f) * 2.55f);
            if (v < 0) v = 0; else if (v > 255) v = 255;
            s_sspc_pkt[14 + k] = (uint8_t)v;
        }
        s_sspc_pkt[12] = (uint8_t)(int8_t)pk;
        s_sspc_pkt[13] = (uint8_t)(int8_t)(fl / 256.0f);
        s_ws_cb(s_sspc_pkt, sizeof(s_sspc_pkt));
    }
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

/* Programa la frecuencia IF del demodulador RTL2832U (3.57 MHz para R820T2, o freq directa en HF DS) */
static void rtl_set_if_freq_hw(int32_t if_hz)
{
    int64_t val = ((int64_t)if_hz * (1LL << 22)) / (int64_t)RTL_XTAL_HZ;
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
    /* Configurar modo SDR exacto (librtlsdr tuner_r82xx.c): VGA ON, IF=3.57 MHz */
    r820t_write_mask(0x0C, 0x0B, 0x1F); /* bit4=0 (VGA ON!) + ganancia VGA nominal */
    r820t_write_mask(0x13, 0x49, 0x3F);
    r820t_write_mask(0x0A, 0x10 | 0x0B, 0x1F); /* Filtro IF paso-banda */
    r820t_write_mask(0x0B, 0x6B, 0xEF);        /* HPF/LPF IF */
    r820t_write_mask(0x06, 0x32, 0x38);        /* Power detector */
    r820t_write_mask(0x0F, 0x00, 0x04);        /* Clock out OFF */
    r820t_write_mask(0x1D, 0x00, 0x38);        /* Xtal cap 0pF */
    r820t_write_mask(0x1C, 0x24, 0x04);        /* IMR */
    rtl_set_i2c_repeater(false);
    return true;
}

static void r820t_set_mux(uint32_t freq_mhz)
{
    /* Selección de filtro de entrada RF según banda (tabla librtlsdr) */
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
    /* librtlsdr: refdiv2=0 (28.8 MHz), step = 2 * pll_ref = 57.6 MHz */
    uint64_t pll_ref = RTL_XTAL_HZ;
    uint32_t nint = (uint32_t)(vco / (2ULL * pll_ref));
    uint64_t rem  = vco - (uint64_t)nint * 2ULL * pll_ref;
    uint16_t sdm  = (uint16_t)((rem << 16) / (2ULL * pll_ref));
    uint8_t ni = (nint > 13) ? (uint8_t)((nint - 13) / 4) : 0;
    uint8_t si = (nint > 13) ? (uint8_t)(nint - 4 * ni - 13) : 0;

    rtl_set_i2c_repeater(true);
    r820t_set_mux(freq_hz / 1000000UL);
    r820t_write_mask(0x10, (uint8_t)(div_num << 5), 0xF0); /* refdiv2=0 + mix_div */
    r820t_write_mask(0x12, 0x80, 0xE0); /* VCO current */
    r820t_write_mask(0x14, (uint8_t)((si << 6) | (ni & 0x3F)), 0xFF);
    r820t_write_mask(0x12, sdm ? 0x00 : 0x08, 0x08); /* SDM enable */
    r820t_write_mask(0x15, (uint8_t)(sdm & 0xFF), 0xFF);
    r820t_write_mask(0x16, (uint8_t)(sdm >> 8), 0xFF);
    r820t_write_mask(0x1A, 0x08, 0x08); /* PLL auto-tune */
    rtl_set_i2c_repeater(false);
}

static void rtl_apply_rate_hw(uint32_t sps)
{
    uint32_t rsamp_ratio = (uint32_t)((RTL_XTAL_HZ * (1ULL << 22)) / sps);
    rsamp_ratio &= 0x0FFFFFFC;
    rtl_demod_write(1, 0x9F, (uint16_t)(rsamp_ratio >> 16), 2);
    rtl_demod_write(1, 0xA1, (uint16_t)(rsamp_ratio & 0xFFFF), 2);
    rtl_demod_write(1, 0x01, 0x14, 1);
    rtl_demod_write(1, 0x01, 0x10, 1);
    s_st.sample_rate = sps;
}

static void rtl_apply_freq_hw(uint32_t hz)
{
    if (s_st.direct_sampling > 0) {
        rtl_set_if_freq_hw((int32_t)hz);
    } else if (s_st.tuner_r820t) {
        rtl_set_if_freq_hw((int32_t)R820T_IF_HZ);
        r820t_set_pll_hw(hz);
    }
    s_st.freq_hz = hz;
}

static void rtl_apply_ds_hw(uint8_t mode)
{
    if (mode > 2) mode = 2;
    s_st.direct_sampling = mode;
    if (mode == 0) {
        rtl_demod_write(0, 0x06, 0x80, 1);
        rtl_demod_write(1, 0x15, 0x01, 1); /* Zero-IF off (usamos 3.57 MHz IF) */
        rtl_set_if_freq_hw((int32_t)R820T_IF_HZ);
        if (s_st.tuner_r820t) r820t_set_pll_hw(s_st.freq_hz);
    } else {
        rtl_demod_write(0, 0x06, (mode == 2) ? 0x90 : 0x80, 1);
        rtl_demod_write(1, 0x15, 0x01, 1);
        rtl_set_if_freq_hw((int32_t)s_st.freq_hz);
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
        r820t_write_mask(0x05, 0x00, 0x10); /* LNA auto */
        r820t_write_mask(0x07, 0x10, 0x10); /* Mixer auto */
        r820t_write_mask(0x0C, 0x0B, 0x0F); /* VGA nominal */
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
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_MAXPKT, 0x4000, 2); /* 64 B USB 1.1 FS */
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);

    rtl_write_reg(RTL_BLOCK_SYS, SYS_DEMOD_CTL_1, 0x22, 1);
    rtl_write_reg(RTL_BLOCK_SYS, SYS_DEMOD_CTL, 0xE8, 1);
    rtl_demod_write(1, 0x01, 0x14, 1);
    rtl_demod_write(1, 0x01, 0x10, 1);

    /* Coeficientes FIR estándar librtlsdr (16 coeficientes en página 1: 0x1C..0x33) */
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

    rtl_demod_write(1, 0x15, 0x01, 1); /* Habilitar modo SDR con IF=3.57 MHz */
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

/* Aplica todas las peticiones pendientes en el contexto seguro de rtl_tcp_task (sin colisión USB) */
static void rtl_process_pending(void)
{
    if (!s_rtl.connected) return;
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
    s_st.freq_hz = hz;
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
    return ESP_OK;
}

void link_rtlsdr_set_ws_callback(link_rtlsdr_ws_cb_t cb) { s_ws_cb = cb; }
void link_rtlsdr_set_ws_clients(int count)
{
    int prev = s_ws_clients;
    s_ws_clients = count;
    if (prev == 0 && count > 0) s_rtl.pend_reset_ep = true;
}

/* ---- Tarea Única USB (Control + Bulk IN + rtl_tcp :1234 + /ws/sdr) ---- */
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

        bool want_stream = (s_rtl.tcp_fd >= 0) || (s_ws_clients > 0);
        if (!want_stream) {
            s_st.streaming = false;
            s_st.rx_kbps = 0;
            fd_set rfds; FD_ZERO(&rfds); FD_SET(lfd, &rfds);
            struct timeval tv = { .tv_sec = 0, .tv_usec = 80000 };
            if (select(lfd + 1, &rfds, NULL, NULL, &tv) > 0) {
                int c = accept(lfd, NULL, NULL);
                if (c >= 0) {
                    int nodelay = 1;
                    setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                    uint8_t hdr[12] = { 'R','T','L','0', 0,0,0,5, 0,0,0,29 };
                    send(c, hdr, 12, 0);
                    s_rtl.tcp_fd = c;
                    s_st.tcp_client = true;
                    s_rtl.pend_reset_ep = true;
                    ESP_LOGI(TAG, "Cliente rtl_tcp conectado en :%d", LINK_RTL_TCP_PORT);
                }
            }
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
                else if (cmd[0] == 0x09) link_rtlsdr_set_direct_sampling((uint8_t)param);
                else if (cmd[0] == 0x0E) link_rtlsdr_set_bias_t(param != 0);
                rtl_process_pending();
            }
        }

        if (s_rtl.connected && s_rtl.bulkin && s_rtl.bulk_buf) {
            s_st.streaming = true;
            struct usbh_urb urb = {0};
            usbh_bulk_urb_fill(&urb, s_rtl.hport, s_rtl.bulkin, s_rtl.bulk_buf, RTL_BULK_CHUNK, 250, NULL, NULL);
            int r = usbh_submit_urb(&urb);
            if (r == 0 && urb.actual_length > 0) {
                if (s_rtl.tcp_fd >= 0) {
                    int w = send(s_rtl.tcp_fd, s_rtl.bulk_buf, urb.actual_length, 0);
                    if (w <= 0) {
                        close(s_rtl.tcp_fd); s_rtl.tcp_fd = -1; s_st.tcp_client = false;
                    }
                }
                if (s_ws_clients > 0 && s_ws_cb) {
                    sdr_dsp_process_block(s_rtl.bulk_buf, urb.actual_length);
                }
                s_st.rx_bytes += (uint32_t)urb.actual_length;
                rate_acc += (uint32_t)urb.actual_length;
                int64_t now = esp_timer_get_time();
                if (now - rate_t0 >= 1000000LL) {
                    s_st.rx_kbps = (uint32_t)((rate_acc * 1000ULL) / (uint64_t)(now - rate_t0));
                    rate_acc = 0; rate_t0 = now;
                }
            } else {
                s_st.drops++;
                vTaskDelay(pdMS_TO_TICKS(5));
            }
        } else {
            s_st.streaming = false;
            vTaskDelay(pdMS_TO_TICKS(40));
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
    if (!s_rtl.bulk_buf) s_rtl.bulk_buf = heap_caps_aligned_alloc(4, RTL_BULK_CHUNK, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_rtl.ctrl_buf) s_rtl.ctrl_buf = heap_caps_aligned_alloc(4, 64, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_rtl.connected = true;
    s_st.connected  = true;
    s_st.vid = vid; s_st.pid = pid;

    rtl_init_baseband();
    s_st.tuner_r820t = r820t_probe_and_init();
    rtl_apply_rate_hw(s_st.sample_rate);
    rtl_apply_freq_hw(s_st.freq_hz);
    rtl_apply_gain_hw(s_st.gain_tenth_db);
    rtl_apply_bias_hw(false);

    ESP_LOGI(TAG, "RTL-SDR (%04X:%04X) listo | R820T2=%d | IF=3.57MHz | %lu Hz @ %lu SPS",
             vid, pid, s_st.tuner_r820t, (unsigned long)s_st.freq_hz, (unsigned long)s_st.sample_rate);
    return 0;
}

static int rtlsdr_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    (void)hport;
    if (intf != 0) return 0;
    s_rtl.connected = false;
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
    s_rtl_mux = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(rtl_tcp_task, "rtl_tcp", 4096, NULL, 3, NULL, 0);
    return ESP_OK;
}

void link_rtlsdr_get_status(link_rtlsdr_status_t *out) { if (out) *out = s_st; }
