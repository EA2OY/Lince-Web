/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Driver CherryUSB Host RTL2832U + R820T2 (RTL-SDR Blog V3) + rtl_tcp (:1234).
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

/* Bloques de registros RTL2832U */
#define RTL_BLOCK_DEMOD  0
#define RTL_BLOCK_USB    1
#define RTL_BLOCK_SYS    2
#define RTL_BLOCK_TUN    3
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

/* Buffer Bulk IN en SRAM interna (múltiplo de 64 B para USB 1.1 FS) */
#define RTL_BULK_CHUNK   1024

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
} rtl_dev_t;

static rtl_dev_t        s_rtl = { .tcp_fd = -1 };
static SemaphoreHandle_t s_rtl_mux = NULL;
static link_rtlsdr_iq_cb_t s_ws_cb = NULL;
static volatile int        s_ws_clients = 0;

void link_rtlsdr_set_ws_callback(link_rtlsdr_iq_cb_t cb) { s_ws_cb = cb; }

/* ---- Acceso USB Control a RTL2832U ---- */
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
    uint16_t idx = (uint16_t)((block << 8) | 0x10);
    memcpy(s_rtl.ctrl_buf, buf, len);
    return rtl_ctrl_xfer(USB_REQUEST_DIR_OUT | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                         addr, idx, s_rtl.ctrl_buf, len);
}

static uint16_t rtl_read_reg(uint8_t block, uint16_t addr, uint8_t len)
{
    uint16_t idx = (uint16_t)(block << 8);
    memset(s_rtl.ctrl_buf, 0, 2);
    if (rtl_ctrl_xfer(USB_REQUEST_DIR_IN | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                      addr, idx, s_rtl.ctrl_buf, len) < 0) return 0;
    return (len == 2) ? (uint16_t)((s_rtl.ctrl_buf[0] << 8) | s_rtl.ctrl_buf[1]) : s_rtl.ctrl_buf[0];
}

static int rtl_demod_write(uint8_t page, uint16_t addr, uint16_t val, uint8_t len)
{
    uint8_t buf[2];
    if (len == 1) buf[0] = (uint8_t)(val & 0xFF);
    else { buf[0] = (uint8_t)(val >> 8); buf[1] = (uint8_t)(val & 0xFF); }
    uint16_t idx = (uint16_t)(0x10 | page);
    memcpy(s_rtl.ctrl_buf, buf, len);
    int r = rtl_ctrl_xfer(USB_REQUEST_DIR_OUT | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                          (uint16_t)((addr << 8) | 0x20), idx, s_rtl.ctrl_buf, len);
    /* Lectura dummy requerida por hardware RTL2832U tras escritura demod */
    rtl_ctrl_xfer(USB_REQUEST_DIR_IN | USB_REQUEST_VENDOR | USB_REQUEST_RECIPIENT_DEVICE,
                  0x0120, 0x0A, s_rtl.ctrl_buf, 1);
    return r;
}

static void rtl_set_i2c_repeater(bool on)
{
    rtl_demod_write(1, 0x01, on ? 0x18 : 0x10, 1);
}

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

/* ---- Sintonizador R820T2 (inicialización mínima robusta) ---- */
static const uint8_t R820T_INIT_REGS[27] = {
    0x83, 0x32, 0x75, 0xC0, 0x40, 0xD6, 0x6C, 0xF5, 0x63,
    0x75, 0x68, 0x6C, 0x83, 0x80, 0x00, 0x0F, 0x00, 0xC0,
    0x30, 0x48, 0xCC, 0x60, 0x00, 0x54, 0xAE, 0x4A, 0xC0
};

static int r820t_write_reg(uint8_t reg, uint8_t val)
{
    if (reg >= 5 && reg < 32) s_rtl.r820t_regs[reg] = val;
    uint8_t b[2] = { reg, val };
    return rtl_i2c_write(R820T_I2C_ADDR, b, 2);
}

static bool r820t_probe_and_init(void)
{
    rtl_set_i2c_repeater(true);
    uint8_t id = 0;
    uint8_t reg0 = 0x00;
    rtl_i2c_write(R820T_I2C_ADDR, &reg0, 1);
    int r = rtl_i2c_read(R820T_I2C_ADDR, &id, 1);
    if (r < 0 || id == 0x00 || id == 0xFF) {
        rtl_set_i2c_repeater(false);
        return false;
    }
    for (int i = 0; i < 27; i++) {
        r820t_write_reg((uint8_t)(5 + i), R820T_INIT_REGS[i]);
    }
    rtl_set_i2c_repeater(false);
    return true;
}

static void r820t_set_pll(uint32_t freq_hz)
{
    /* IF fija R820T2 = 3.57 MHz -> LO = freq + 3.57 MHz */
    uint64_t lo = (uint64_t)freq_hz + 3570000ULL;
    uint8_t mix_div = 2, div_num = 0;
    while (mix_div <= 64) {
        if ((lo * mix_div) >= 1770000000ULL && (lo * mix_div) < 3540000000ULL) break;
        mix_div <<= 1;
        div_num++;
    }
    uint64_t vco = lo * mix_div;
    uint64_t pll_ref = RTL_XTAL_HZ / 2ULL; /* 14.4 MHz */
    uint32_t nint = (uint32_t)(vco / (2ULL * pll_ref));
    uint64_t rem  = vco - (uint64_t)nint * 2ULL * pll_ref;
    uint16_t sdm  = (uint16_t)((rem << 16) / (2ULL * pll_ref));
    uint8_t ni = (nint > 13) ? (uint8_t)((nint - 13) / 4) : 0;
    uint8_t si = (nint > 13) ? (uint8_t)(nint - 4 * ni - 13) : 0;

    rtl_set_i2c_repeater(true);
    r820t_write_reg(0x10, (uint8_t)((s_rtl.r820t_regs[0x10] & 0x1F) | ((div_num & 0x07) << 5)));
    r820t_write_reg(0x14, (uint8_t)((si << 6) | (ni & 0x3F)));
    r820t_write_reg(0x12, (uint8_t)((s_rtl.r820t_regs[0x12] & 0xF7) | (sdm ? 0x00 : 0x08)));
    r820t_write_reg(0x15, (uint8_t)(sdm & 0xFF));
    r820t_write_reg(0x16, (uint8_t)(sdm >> 8));
    rtl_set_i2c_repeater(false);
}

/* ---- Inicialización Baseband RTL2832U ---- */
static void rtl_init_baseband(void)
{
    rtl_write_reg(RTL_BLOCK_USB, USB_SYSCTL, 0x09, 1);
    /* USB 1.1 Full-Speed: wMaxPacketSize = 64 bytes (0x0040 LE -> 0x4000 BE) */
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_MAXPKT, 0x4000, 2);
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);

    rtl_write_reg(RTL_BLOCK_SYS, SYS_DEMOD_CTL_1, 0x22, 1);
    rtl_write_reg(RTL_BLOCK_SYS, SYS_DEMOD_CTL, 0xE8, 1);
    rtl_demod_write(1, 0x01, 0x14, 1);
    rtl_demod_write(1, 0x01, 0x10, 1);

    /* Desactivar espectro invertido y configurar SDR mode (8-bit I/Q) */
    rtl_demod_write(1, 0x15, 0x00, 1);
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

    /* Reset endpoint Bulk IN */
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);
    rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x0000, 2);
}

/* ---- API Pública de Control ---- */
esp_err_t link_rtlsdr_set_sample_rate(uint32_t sps)
{
    /* Límite seguro para USB 1.1 Full-Speed del ESP32-S3: 225..300 kSPS */
    if (sps < 225000) sps = 225000;
    if (sps > 300000) sps = 300000;
    s_st.sample_rate = sps;
    if (!s_rtl.connected) return ESP_OK;
    if (xSemaphoreTake(s_rtl_mux, pdMS_TO_TICKS(300)) != pdTRUE) return ESP_ERR_TIMEOUT;
    uint32_t rsamp_ratio = (uint32_t)((RTL_XTAL_HZ * (1ULL << 22)) / sps);
    rsamp_ratio &= 0x0FFFFFFC;
    rtl_demod_write(1, 0x9F, (uint16_t)(rsamp_ratio >> 16), 2);
    rtl_demod_write(1, 0xA1, (uint16_t)(rsamp_ratio & 0xFFFF), 2);
    rtl_demod_write(1, 0x01, 0x14, 1);
    rtl_demod_write(1, 0x01, 0x10, 1);
    xSemaphoreGive(s_rtl_mux);
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_freq(uint32_t hz)
{
    if (hz < 500000 || hz > 1766000000UL) return ESP_ERR_INVALID_ARG;
    s_st.freq_hz = hz;
    if (!s_rtl.connected) return ESP_OK;
    if (xSemaphoreTake(s_rtl_mux, pdMS_TO_TICKS(300)) != pdTRUE) return ESP_ERR_TIMEOUT;
    if (s_st.direct_sampling > 0) {
        /* HF Direct Sampling: ajustar IF del demodulador RTL2832U */
        int32_t if_freq = (int32_t)hz;
        int32_t val = (int32_t)(((int64_t)if_freq * (1LL << 22)) / (int64_t)RTL_XTAL_HZ) * -1;
        rtl_demod_write(1, 0x19, (uint8_t)((val >> 16) & 0x3F), 1);
        rtl_demod_write(1, 0x1A, (uint8_t)((val >> 8) & 0xFF), 1);
        rtl_demod_write(1, 0x1B, (uint8_t)(val & 0xFF), 1);
    } else if (s_st.tuner_r820t) {
        r820t_set_pll(hz);
    }
    xSemaphoreGive(s_rtl_mux);
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_bias_t(bool on)
{
    s_st.bias_t = on;
    if (!s_rtl.connected) return ESP_OK;
    if (xSemaphoreTake(s_rtl_mux, pdMS_TO_TICKS(300)) != pdTRUE) return ESP_ERR_TIMEOUT;
    /* RTL-SDR Blog V3: Bias-T controlado por GPIO0 del RTL2832U */
    uint8_t gpo  = (uint8_t)rtl_read_reg(RTL_BLOCK_SYS, SYS_GPO, 1);
    uint8_t gpoe = (uint8_t)rtl_read_reg(RTL_BLOCK_SYS, SYS_GPOE, 1);
    uint8_t gpd  = (uint8_t)rtl_read_reg(RTL_BLOCK_SYS, SYS_GPD, 1);
    gpd  &= ~0x01;
    gpoe |= 0x01;
    if (on) gpo |= 0x01; else gpo &= ~0x01;
    rtl_write_reg(RTL_BLOCK_SYS, SYS_GPD, gpd, 1);
    rtl_write_reg(RTL_BLOCK_SYS, SYS_GPOE, gpoe, 1);
    rtl_write_reg(RTL_BLOCK_SYS, SYS_GPO, gpo, 1);
    xSemaphoreGive(s_rtl_mux);
    ESP_LOGI(TAG, "Bias-T (4.5V GPIO0): %s", on ? "ON" : "OFF");
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_direct_sampling(uint8_t mode)
{
    if (mode > 2) mode = 2;
    s_st.direct_sampling = mode;
    if (!s_rtl.connected) return ESP_OK;
    if (xSemaphoreTake(s_rtl_mux, pdMS_TO_TICKS(300)) != pdTRUE) return ESP_ERR_TIMEOUT;
    if (mode == 0) {
        rtl_demod_write(0, 0x06, 0x80, 1);
        rtl_demod_write(1, 0x15, 0x00, 1);
    } else {
        /* Q-branch (mode=2) en RTL-SDR Blog V3 para HF 0.5–24 MHz */
        rtl_demod_write(0, 0x06, (mode == 2) ? 0x90 : 0x80, 1);
        rtl_demod_write(1, 0x15, 0x01, 1);
    }
    xSemaphoreGive(s_rtl_mux);
    return ESP_OK;
}

esp_err_t link_rtlsdr_set_gain(int32_t tenth_db)
{
    s_st.gain_tenth_db = tenth_db;
    if (!s_rtl.connected || !s_st.tuner_r820t) return ESP_OK;
    if (xSemaphoreTake(s_rtl_mux, pdMS_TO_TICKS(300)) != pdTRUE) return ESP_ERR_TIMEOUT;
    rtl_set_i2c_repeater(true);
    if (tenth_db < 0) {
        /* AGC automático */
        r820t_write_reg(0x05, (uint8_t)(s_rtl.r820t_regs[0x05] & ~0x10));
        r820t_write_reg(0x07, (uint8_t)(s_rtl.r820t_regs[0x07] | 0x10));
    } else {
        uint8_t idx = (uint8_t)(tenth_db / 33);
        if (idx > 15) idx = 15;
        r820t_write_reg(0x05, (uint8_t)((s_rtl.r820t_regs[0x05] & 0xE0) | 0x10 | idx));
        r820t_write_reg(0x07, (uint8_t)((s_rtl.r820t_regs[0x07] & 0xE0) | idx));
    }
    rtl_set_i2c_repeater(false);
    xSemaphoreGive(s_rtl_mux);
    return ESP_OK;
}

/* ---- Tarea Bulk IN + Servidor rtl_tcp (TCP :1234) ---- */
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
        bool want_stream = (s_rtl.tcp_fd >= 0) || (s_ws_clients > 0);
        if (!want_stream) {
            s_st.streaming = false;
            s_st.rx_kbps = 0;
            fd_set rfds; FD_ZERO(&rfds); FD_SET(lfd, &rfds);
            struct timeval tv = { .tv_sec = 0, .tv_usec = 150000 };
            if (select(lfd + 1, &rfds, NULL, NULL, &tv) > 0) {
                int c = accept(lfd, NULL, NULL);
                if (c >= 0) {
                    int nodelay = 1;
                    setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                    uint8_t hdr[12] = { 'R','T','L','0', 0,0,0,5, 0,0,0,29 };
                    send(c, hdr, 12, 0);
                    s_rtl.tcp_fd = c;
                    s_st.tcp_client = true;
                    s_st.streaming = s_rtl.connected;
                    if (s_rtl.connected && xSemaphoreTake(s_rtl_mux, pdMS_TO_TICKS(300)) == pdTRUE) {
                        rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);
                        rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x0000, 2);
                        xSemaphoreGive(s_rtl_mux);
                    }
                    ESP_LOGI(TAG, "Cliente rtl_tcp conectado en :%d", LINK_RTL_TCP_PORT);
                }
            }
            continue;
        }

        /* Leer comandos rtl_tcp (5 bytes cada uno: [cmd:1][param_be:4]) de forma no bloqueante */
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
                else if (cmd[0] == 0x03) link_rtlsdr_set_gain(param ? 200 : -1);
                else if (cmd[0] == 0x04) link_rtlsdr_set_gain((int32_t)param);
                else if (cmd[0] == 0x09) link_rtlsdr_set_direct_sampling((uint8_t)param);
                else if (cmd[0] == 0x0E) link_rtlsdr_set_bias_t(param != 0);
            }
        }

        /* Si el pincho RTL-SDR está conectado, leer bloque Bulk IN y enviar por TCP y/o WebSocket */
        if (s_rtl.connected && s_rtl.bulkin && s_rtl.bulk_buf) {
            s_st.streaming = true;
            struct usbh_urb urb = {0};
            usbh_bulk_urb_fill(&urb, s_rtl.hport, s_rtl.bulkin, s_rtl.bulk_buf, RTL_BULK_CHUNK, 200, NULL, NULL);
            int r = usbh_submit_urb(&urb);
            if (r == 0 && urb.actual_length > 0) {
                if (s_rtl.tcp_fd >= 0) {
                    int w = send(s_rtl.tcp_fd, s_rtl.bulk_buf, urb.actual_length, 0);
                    if (w <= 0) {
                        close(s_rtl.tcp_fd); s_rtl.tcp_fd = -1; s_st.tcp_client = false;
                    }
                }
                if (s_ws_clients > 0 && s_ws_cb) {
                    s_ws_cb(s_rtl.bulk_buf, urb.actual_length);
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
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

/* ---- CherryUSB Class Driver para RTL2832U (0BDA:2838 / 0BDA:2832) ---- */
static int rtlsdr_connect(struct usbh_hubport *hport, uint8_t intf)
{
    uint16_t vid = hport->device_desc.idVendor;
    uint16_t pid = hport->device_desc.idProduct;
    if (vid != 0x0BDA || (pid != 0x2838 && pid != 0x2832)) return -USB_ERR_NOTSUPP;
    if (intf != 0) return 0; /* Interfaz 1 es IR remoto, ignorar */

    struct usb_endpoint_descriptor *ep_in = NULL;
    struct usbh_interface_altsetting *alt = &hport->config.intf[intf].altsetting[0];
    for (uint8_t i = 0; i < alt->intf_desc.bNumEndpoints; i++) {
        struct usb_endpoint_descriptor *ep = &alt->ep[i].ep_desc;
        if ((ep->bEndpointAddress & 0x80) && ((ep->bmAttributes & 0x03) == USB_ENDPOINT_TYPE_BULK)) {
            ep_in = ep;
            break;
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
    link_rtlsdr_set_sample_rate(s_st.sample_rate);
    link_rtlsdr_set_freq(s_st.freq_hz);
    link_rtlsdr_set_bias_t(false); /* Siempre OFF al arrancar por seguridad */

    ESP_LOGI(TAG, "RTL-SDR detectado (%04X:%04X) | R820T2=%d | %lu Hz @ %lu SPS | rtl_tcp :%d listo",
             vid, pid, s_st.tuner_r820t, (unsigned long)s_st.freq_hz,
             (unsigned long)s_st.sample_rate, LINK_RTL_TCP_PORT);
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
    ESP_LOGW(TAG, "RTL-SDR desconectado");
    return 0;
}

static const uint16_t rtlsdr_id_table[][2] = {
    { 0x0BDA, 0x2838 }, /* RTL-SDR Blog V3 / R820T2 */
    { 0x0BDA, 0x2832 }, /* RTL2832U genérico */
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
    ESP_LOGI(TAG, "Módulo RTL-SDR V3 inicializado (rtl_tcp TCP :%d)", LINK_RTL_TCP_PORT);
    return ESP_OK;
}

void link_rtlsdr_get_status(link_rtlsdr_status_t *out) { if (out) *out = s_st; }

void link_rtlsdr_set_ws_clients(int count)
{
    int prev = s_ws_clients;
    s_ws_clients = count;
    if (prev == 0 && count > 0 && s_rtl.connected && s_rtl.tcp_fd < 0) {
        if (xSemaphoreTake(s_rtl_mux, pdMS_TO_TICKS(300)) == pdTRUE) {
            rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x1002, 2);
            rtl_write_reg(RTL_BLOCK_USB, USB_EPA_CTL, 0x0000, 2);
            xSemaphoreGive(s_rtl_mux);
        }
    }
}
