/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Transporte dual CI-V con CherryUSB Host:
 *   1) USB Host OTG (CherryUSB: hubs en cascada + CP2102 IC-7300 + HID simultáneos
 *      compartiendo dinámicamente los 8 canales DWC2, con DTR=false y RTS=false!).
 *   2) UART1 CI-V half-duplex (GPIO 17 TX, GPIO 18 RX, inversión opcional para NPN).
 */
#include "link_transport.h"
#include "link_audio.h"
#include "link_net.h"
#include "link_cli.h"
#include "link_scope.h"
#include "link_txguard.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#include "usbh_core.h"
#include "usbh_cp210x.h"
#include "usbh_cdc_acm.h"
#include "usbh_ch34x.h"
#include "usbh_ftdi.h"

static const char *TAG = "LINK_IO";

#define NVS_NS              "lincelink"
#define USB_RX_BUF_SIZE     8192
#define UART1_RX_BUF_SIZE   2048

static link_config_t s_cfg = {
    .port        = LINK_PORT_USB,
    .baud        = 115200,
    .radio_addr  = LB_ADDR_RADIO_DEF,
    .uart_tx_inv = false,
    .timeout_ms  = 350,
};

static link_usb_status_t s_usb = {0};
static volatile civ_mon_mode_t s_mon = CIV_MON_OFF;

static SemaphoreHandle_t    s_bus_mux = NULL;
static SemaphoreHandle_t    s_tx_mux  = NULL;   /* cada trama sale entera: el PTT OFF puede ir sin esperar el turno del bus */
static StreamBufferHandle_t s_usb_rx  = NULL;
static lb_client_t          s_lb;

static link_radio_state_t s_rad = {
    .filt      = 1,
    .agc       = 2,
    .af_lvl    = 90,
    .rf_lvl    = 255,
    .rfpwr_lvl = 255,
};
static uint8_t s_poll_slot = 0;
#define POLL_SLOTS 9

/* ---- Estado CherryUSB VCP activo ---- */
typedef enum {
    VCP_NONE = 0,
    VCP_CP210X,
    VCP_CDC_ACM,
    VCP_CH34X,
    VCP_FTDI,
} vcp_type_t;

typedef struct {
    vcp_type_t                     type;
    void                          *cls;
    struct usbh_hubport           *hport;
    struct usbh_urb               *bulkout_urb;
    struct usb_endpoint_descriptor *bulkout;
    uint8_t                       *out_buf;
    struct usbh_urb               *bulkin_urb;
    struct usb_endpoint_descriptor *bulkin;
    uint8_t                       *in_buf;
    volatile bool                  closing;
    volatile bool para;
} vcp_dev_t;

static vcp_dev_t *volatile s_vcp = NULL;

/* ---- NVS helpers ---- */
static void nvs_load_config(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    uint8_t u8 = 0;
    uint32_t u32 = 0;
    if (nvs_get_u8(h, "port", &u8) == ESP_OK && u8 <= LINK_PORT_REMOTE) s_cfg.port = (link_port_t)u8;
    if (nvs_get_u32(h, "baud", &u32) == ESP_OK && u32 >= 1200 && u32 <= 230400) s_cfg.baud = u32;
    if (nvs_get_u8(h, "raddr", &u8) == ESP_OK && u8 != 0) s_cfg.radio_addr = u8;
    if (nvs_get_u8(h, "txinv", &u8) == ESP_OK) s_cfg.uart_tx_inv = (u8 != 0);
    nvs_close(h);
}

static void nvs_save_config(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "port", (uint8_t)s_cfg.port);
    nvs_set_u32(h, "baud", s_cfg.baud);
    nvs_set_u8(h, "raddr", s_cfg.radio_addr);
    nvs_set_u8(h, "txinv", s_cfg.uart_tx_inv ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

/* ---- Decodificador humano de tramas CI-V / LINCE-BUS ---- */
static const char *lb_ord_name(uint8_t ord)
{
    switch (ord) {
    case LB_ORD_PING:   return "PING";
    case LB_ORD_APP:    return "APP";
    case LB_ORD_KEY:    return "KEY";
    case LB_ORD_MOUSE:  return "MOUSE";
    case LB_ORD_PAD:    return "PAD";
    case LB_ORD_DIAL:   return "DIAL";
    case LB_ORD_SD_LS:  return "SD_LS";
    case LB_ORD_SD_RD:  return "SD_RD";
    case LB_ORD_SD_WR:  return "SD_WR";
    case LB_ORD_SD_INF: return "SD_INF";
    case LB_ORD_LEIDO:  return "LEIDO";
    case LB_ORD_TEXTO:  return "TEXTO";
    case LB_ORD_SITIO:  return "SITIO";
    case LB_ORD_DIAG:   return "DIAG";
    default:            return "UNK";
    }
}

static uint64_t bcd_to_freq_hz(const uint8_t b[5])
{
    uint64_t hz = 0, mult = 1;
    for (int i = 0; i < 5; i++) {
        uint8_t lo = b[i] & 0x0Fu;
        uint8_t hi = (b[i] >> 4) & 0x0Fu;
        hz += (uint64_t)lo * mult; mult *= 10;
        hz += (uint64_t)hi * mult; mult *= 10;
    }
    return hz;
}

void link_print_frame_decoded(bool is_tx, const uint8_t *f, int len)
{
    civ_mon_mode_t m = s_mon;
    if (m == CIV_MON_OFF || !f || len <= 0) return;

    char line[384];
    int p = 0;
    uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    p += snprintf(line + p, sizeof(line) - (size_t)p, "[%08" PRIu32 " ms] %s (%2dB): ", ms, is_tx ? "TX" : "RX", len);
    for (int i = 0; i < len && p < (int)sizeof(line) - 64; i++) {
        p += snprintf(line + p, sizeof(line) - (size_t)p, "%02X ", f[i]);
    }

    if (m == CIV_MON_DECODE && len >= 6 && f[0] == 0xFE && f[1] == 0xFE && f[len - 1] == 0xFD) {
        uint8_t dst = f[2], src = f[3], cmd = f[4];
        p += snprintf(line + p, sizeof(line) - (size_t)p, "| %02X->%02X ", src, dst);
        if (cmd == 0xFB) {
            p += snprintf(line + p, sizeof(line) - (size_t)p, "CI-V OK");
        } else if (cmd == 0xFA) {
            p += snprintf(line + p, sizeof(line) - (size_t)p, "CI-V NG/FA");
        } else if ((cmd == 0x00 || cmd == 0x03) && len >= 11) {
            uint64_t hz = bcd_to_freq_hz(f + 5);
            p += snprintf(line + p, sizeof(line) - (size_t)p, "FREQ=%" PRIu64 " Hz (%.6f MHz)", hz, (double)hz / 1e6);
        } else if ((cmd == 0x01 || cmd == 0x04) && len >= 8) {
            static const char *MODES[] = {"LSB","USB","AM","CW","RTTY","FM","WFM","CW-R","RTTY-R"};
            const char *mn = (f[5] < 9) ? MODES[f[5]] : "?";
            p += snprintf(line + p, sizeof(line) - (size_t)p, "MODE=%s FIL%u", mn, (unsigned)f[6]);
        } else if (cmd == 0x15 && len >= 9) {
            uint16_t v = (uint16_t)((f[6] >> 4) * 1000 + (f[6] & 0xF) * 100 + (f[7] >> 4) * 10 + (f[7] & 0xF));
            p += snprintf(line + p, sizeof(line) - (size_t)p, "METER sub=0x%02X val=%u", f[5], (unsigned)v);
        } else if (cmd == 0x1C && len >= 8) {
            p += snprintf(line + p, sizeof(line) - (size_t)p, "PTT sub=0x%02X val=%u", f[5], (unsigned)f[6]);
        } else if (cmd == 0x7F) {
            uint8_t b[4 + LB_MAX_DATOS];
            int k = 0;
            bool ok = true;
            for (int i = 5; i < len - 1; i++) {
                int v = f[i];
                if (v == LB_ESC) {
                    if (++i >= len - 1 || f[i] > 4) { ok = false; break; }
                    v = LB_ESC + f[i];
                }
                if (k < (int)sizeof(b)) b[k++] = (uint8_t)v;
            }
            if (ok && k >= 4 && lb_crc8(b, k) == 0) {
                p += snprintf(line + p, sizeof(line) - (size_t)p, "LBUS %s(0x%02X) seq=%u len=%u CRC=OK", lb_ord_name(b[0]), b[0], b[1], b[2]);
            } else {
                p += snprintf(line + p, sizeof(line) - (size_t)p, "LBUS CRC/ESC ERR");
            }
        } else {
            p += snprintf(line + p, sizeof(line) - (size_t)p, "CMD=0x%02X", cmd);
        }
    }
    link_out_printf("%s\n", line);
}

/* ---- CherryUSB VCP RX / TX ---- */
static void vcp_start_in(vcp_dev_t *v);

static void vcp_in_cb(void *arg, int nbytes)
{
    vcp_dev_t *v = (vcp_dev_t *)arg;
    if (!v || v->closing) return;
    if (nbytes < 0) { if (nbytes != -USB_ERR_SHUTDOWN) v->para = true; return; }      /* un error suelto: lo vuelve a poner en marcha vcp_sigue */

    uint8_t *data = v->in_buf;
    if (v->type == VCP_FTDI) {
        if (nbytes <= 2) { vcp_start_in(v); return; }
        data += 2;
        nbytes -= 2;
    }
    BaseType_t woken = pdFALSE;
    if (nbytes > 0 && s_usb_rx) {
        s_usb.rx_bytes += (uint32_t)nbytes;
        size_t sent = xStreamBufferSendFromISR(s_usb_rx, data, (size_t)nbytes, &woken);
        if (sent < (size_t)nbytes) s_usb.rx_drops += (uint32_t)((size_t)nbytes - sent);
    }
    vcp_start_in(v);
    if (woken == pdTRUE) portYIELD_FROM_ISR();
}

static void vcp_start_in(vcp_dev_t *v)
{
    if (!v || v->closing) return;
    usbh_bulk_urb_fill(v->bulkin_urb, v->hport, v->bulkin, v->in_buf, v->bulkin->wMaxPacketSize, 0, vcp_in_cb, v);
    if (usbh_submit_urb(v->bulkin_urb) < 0) v->para = true;
}

/* Si la lectura se ha parado por un error, se pone otra vez en marcha. Antes habia que desenchufar la radio */
static void vcp_sigue(void)
{
    static int64_t t;
    vcp_dev_t *v = s_vcp;
    if (!v || v->closing || !v->para || v->bulkin_urb->hcpriv) return;
    const int64_t now = esp_timer_get_time();
    if (now - t < 20000) return;
    t = now; v->para = false; s_usb.relanza++;
    vcp_start_in(v);
}

static int vcp_apply_line_coding(vcp_dev_t *v, uint32_t baud)
{
    if (!v || !v->cls) return -1;
    struct cdc_line_coding lc = {
        .dwDTERate   = baud,
        .bCharFormat = 0,
        .bParityType = 0,
        .bDataBits   = 8,
    };
    int rc = 0;
    switch (v->type) {
    case VCP_CP210X:
        rc = usbh_cp210x_set_line_coding((struct usbh_cp210x *)v->cls, &lc);
        /* SEGURIDAD IC-7300: forzar DTR=false y RTS=false para NUNCA activar USB SEND/CW! */
        (void)usbh_cp210x_set_line_state((struct usbh_cp210x *)v->cls, false, false);
        break;
    case VCP_CDC_ACM:
        rc = usbh_cdc_acm_set_line_coding((struct usbh_cdc_acm *)v->cls, &lc);
        (void)usbh_cdc_acm_set_line_state((struct usbh_cdc_acm *)v->cls, false, false);
        break;
    case VCP_CH34X:
        rc = usbh_ch34x_set_line_coding((struct usbh_ch34x *)v->cls, &lc);
        break;
    case VCP_FTDI:
        rc = usbh_ftdi_set_line_coding((struct usbh_ftdi *)v->cls, &lc);
        break;
    default:
        return -1;
    }
    if (rc >= 0) s_usb.vcp_baud = baud;
    return rc;
}

static vcp_dev_t *vcp_attach(vcp_type_t type, void *cls, struct usbh_hubport *hport,
                             struct usbh_urb *out_urb, struct usb_endpoint_descriptor *out_ep,
                             struct usbh_urb *in_urb, struct usb_endpoint_descriptor *in_ep)
{
    if (s_vcp != NULL) {
        ESP_LOGW(TAG, "Ya hay un VCP activo, ignorando nuevo dispositivo");
        return NULL;
    }
    vcp_dev_t *v = heap_caps_calloc(1, sizeof(vcp_dev_t), MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL);
    if (!v) return NULL;
    v->type        = type;
    v->cls         = cls;
    v->hport       = hport;
    v->bulkout_urb = out_urb;
    v->bulkout     = out_ep;
    v->bulkin_urb  = in_urb;
    v->bulkin      = in_ep;
    v->out_buf     = heap_caps_aligned_alloc(CONFIG_USB_ALIGN_SIZE, out_ep->wMaxPacketSize, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    v->in_buf      = heap_caps_aligned_alloc(CONFIG_USB_ALIGN_SIZE, in_ep->wMaxPacketSize, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!v->out_buf || !v->in_buf) {
        if (v->out_buf) heap_caps_free(v->out_buf);
        if (v->in_buf)  heap_caps_free(v->in_buf);
        heap_caps_free(v);
        return NULL;
    }

    int rc = vcp_apply_line_coding(v, s_cfg.baud);
    if (s_usb_rx) xStreamBufferReset(s_usb_rx);
    s_vcp = v;
    s_usb.vcp_connected = true;
    s_usb.vid = hport->device_desc.idVendor;
    s_usb.pid = hport->device_desc.idProduct;
    s_usb.connect_count++;

    vcp_start_in(v);
    ESP_LOGI(TAG, "CherryUSB VCP conectado %04X:%04X @ %" PRIu32 " bps (DTR=0 RTS=0, rc=%d)",
             s_usb.vid, s_usb.pid, s_cfg.baud, rc);
    return v;
}

static void vcp_detach(vcp_dev_t *v)
{
    if (!v) return;
    v->closing = true;
    if (s_vcp == v) {
        s_vcp = NULL;
        s_usb.vcp_connected = false;
        s_usb.disconnect_count++;
    }
    /* quien estuviera mandando acaba antes: usaba esta memoria despues de soltarla */
    const bool mio = s_tx_mux && xSemaphoreTake(s_tx_mux, pdMS_TO_TICKS(1500)) == pdTRUE;
    if (mio) xSemaphoreGive(s_tx_mux);
    if (v->out_buf) heap_caps_free(v->out_buf);
    if (v->in_buf)  heap_caps_free(v->in_buf);
    heap_caps_free(v);
    ESP_LOGW(TAG, "CherryUSB VCP desconectado");
}

/* ---- Callbacks globales de CherryUSB para drivers serie ---- */
void usbh_cp210x_run(struct usbh_cp210x *cls)
{
    cls->user_data = vcp_attach(VCP_CP210X, cls, cls->hport,
                                &cls->bulkout_urb, cls->bulkout,
                                &cls->bulkin_urb, cls->bulkin);
}
void usbh_cp210x_stop(struct usbh_cp210x *cls) { vcp_detach((vcp_dev_t *)cls->user_data); cls->user_data = NULL; }

void usbh_cdc_acm_run(struct usbh_cdc_acm *cls)
{
    cls->user_data = vcp_attach(VCP_CDC_ACM, cls, cls->hport,
                                &cls->bulkout_urb, cls->bulkout,
                                &cls->bulkin_urb, cls->bulkin);
}
void usbh_cdc_acm_stop(struct usbh_cdc_acm *cls) { vcp_detach((vcp_dev_t *)cls->user_data); cls->user_data = NULL; }

void usbh_ch34x_run(struct usbh_ch34x *cls)
{
    cls->user_data = vcp_attach(VCP_CH34X, cls, cls->hport,
                                &cls->bulkout_urb, cls->bulkout,
                                &cls->bulkin_urb, cls->bulkin);
}
void usbh_ch34x_stop(struct usbh_ch34x *cls) { vcp_detach((vcp_dev_t *)cls->user_data); cls->user_data = NULL; }

void usbh_ftdi_run(struct usbh_ftdi *cls)
{
    cls->user_data = vcp_attach(VCP_FTDI, cls, cls->hport,
                                &cls->bulkout_urb, cls->bulkout,
                                &cls->bulkin_urb, cls->bulkin);
}
void usbh_ftdi_stop(struct usbh_ftdi *cls) { vcp_detach((vcp_dev_t *)cls->user_data); cls->user_data = NULL; }

/* ---- UART1 (puerto REMOTE 3,5 mm GPIO 17/18) ---- */
static esp_err_t uart1_apply_config(void)
{
    uart_config_t ucfg = {
        .baud_rate  = (int)s_cfg.baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_param_config(UART_NUM_1, &ucfg);
    if (err != ESP_OK) return err;
    err = uart_set_pin(UART_NUM_1, LINK_UART1_TX_GPIO, LINK_UART1_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;
    uint32_t inv = s_cfg.uart_tx_inv ? UART_SIGNAL_TXD_INV : UART_SIGNAL_INV_DISABLE;
    return uart_set_line_inverse(UART_NUM_1, inv);
}

/* ---- Callbacks para lb_transport_t ---- */
static int io_tx_raw(const uint8_t *data, size_t len)
{
    if (s_cfg.port == LINK_PORT_USB) {
        vcp_dev_t *v = s_vcp;
        if (!v || v->closing) return -1;
        size_t off = 0;
        size_t mps = v->bulkout->wMaxPacketSize;
        if (mps == 0) mps = 64;
        while (off < len) {
            size_t chunk = (len - off > mps) ? mps : (len - off);
            memcpy(v->out_buf, data + off, chunk);
            usbh_bulk_urb_fill(v->bulkout_urb, v->hport, v->bulkout, v->out_buf, (uint32_t)chunk, 300, NULL, NULL);
            int ret = usbh_submit_urb(v->bulkout_urb);
            if (ret < 0) return -1;
            off += chunk;
        }
        s_usb.tx_bytes += (uint32_t)len;
        return (int)len;
    } else {
        int w = uart_write_bytes(UART_NUM_1, data, len);
        uart_wait_tx_done(UART_NUM_1, pdMS_TO_TICKS(100));
        return w;
    }
}

/* La radio guarda una sola trama a la vez: si otra empieza antes de 13 ms, se pierde una. Con sonido por el bus se reparte todo */
#define SOUND_GAP_US 13000
static volatile bool    s_sound = false, s_flujo = false;
static volatile int64_t s_tx_at = 0;
void link_civ_set_sound(bool on) { s_sound = on; }
void link_civ_set_flujo(bool on) { s_flujo = on; }
int64_t link_civ_last_tx_us(void) { return s_tx_at; }

static int io_tx(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (!s_tx_mux || xSemaphoreTake(s_tx_mux, pdMS_TO_TICKS(1000)) != pdTRUE) return -1;
    const bool ptt = len == 8 && data[4] == 0x1C;      /* el PTT no espera nunca */
    while ((s_sound || s_flujo) && !ptt && esp_timer_get_time() - s_tx_at < SOUND_GAP_US) vTaskDelay(1);
    s_tx_at = esp_timer_get_time();
    int r = io_tx_raw(data, len);
    xSemaphoreGive(s_tx_mux);
    return r;
}

static int io_rx_byte(void *ctx, uint8_t *out, uint32_t timeout_ms)
{
    (void)ctx;
    if (s_cfg.port == LINK_PORT_USB) {
        if (!s_vcp || !s_usb_rx) return -1;
        size_t n = xStreamBufferReceive(s_usb_rx, out, 1, pdMS_TO_TICKS(timeout_ms));
        return (n == 1) ? 1 : 0;
    } else {
        int r = uart_read_bytes(UART_NUM_1, out, 1, pdMS_TO_TICKS(timeout_ms));
        return (r == 1) ? 1 : 0;
    }
}

static lb_framer_t        s_scope_framer;
static link_rig_fast_cb_t s_fast_cb = NULL;
static bool               s_lbus_cached_ok = false;
static lb_ping_t          s_lbus_cached_ping = {0};
static lb_diag_t          s_lbus_cached_diag = {0};
static uint8_t            s_lbus_diag_div = 0;

void link_civ_register_fast_cb(link_rig_fast_cb_t cb) { s_fast_cb = cb; }

void link_lbus_get_cached(bool *out_ok, lb_ping_t *out_ping, lb_diag_t *out_diag)
{
    if (out_ok)   *out_ok   = s_lbus_cached_ok;
    if (out_ping) *out_ping = s_lbus_cached_ping;
    if (out_diag) *out_diag = s_lbus_cached_diag;
}

static inline void notify_fast_rig(void)
{
    if (s_fast_cb) s_fast_cb(&s_rad);
}

static void snoop_unsolicited_civ(const uint8_t *f, int flen)
{
    if (flen < 8 || f[0] != 0xFE || f[1] != 0xFE || f[3] != s_cfg.radio_addr) return;
    if (f[4] == 0x00 && flen >= 11) {
        uint64_t hz = bcd_to_freq_hz(f + 5);
        bool changed = (hz != s_rad.freq_hz || !s_rad.ok);
        s_rad.freq_hz = hz;
        s_rad.ok = true;
        if (changed) notify_fast_rig();
    } else if (f[4] == 0x01 && flen >= 8) {
        uint8_t m = f[5];
        uint8_t fl = (f[6] >= 1 && f[6] <= 3) ? f[6] : s_rad.filt;
        bool changed = (m != s_rad.mode || fl != s_rad.filt || !s_rad.ok);
        s_rad.mode = m;
        s_rad.filt = fl;
        s_rad.ok = true;
        if (changed) notify_fast_rig();
    }
}

static uint32_t io_millis(void *ctx);

/* Una trama que llega sin haberla pedido: espectro, aviso de la radio o petición de LINCE-BUS */
static void stray_byte(uint8_t b)
{
    int flen = lb_framer_feed(&s_scope_framer, b);
    const uint8_t *f = s_scope_framer.buf;
    if (flen >= 11 && f[4] == 0x27 && f[5] == 0x00) {
        link_scope_feed_civ_frame(f, flen);
    } else if (flen >= 10 && f[2] == LB_ADDR_ESP32 && f[4] == LB_CMD_BUS && link_net_handle_bus_frame(f, flen)) {
        /* Atendido por puente de Internet LINCE-BUS (0x50..0x56) */
    } else if (flen >= 8) {
        snoop_unsolicited_civ(f, flen);
    }
}

/* Drena bytes pendientes del buffer RX sin descartar tramas 0x27 de la cascada */
static void drain_rx_for_scope(void)
{
    uint8_t chunk[128];
    for (int iter = 0; iter < 16; iter++) {
        size_t n = 0;
        if (s_cfg.port == LINK_PORT_USB) {
            if (!s_vcp || !s_usb_rx) break;
            n = xStreamBufferReceive(s_usb_rx, chunk, sizeof(chunk), 0);
        } else {
            int r = uart_read_bytes(UART_NUM_1, chunk, sizeof(chunk), 0);
            n = (r > 0) ? (size_t)r : 0;
        }
        if (n == 0) break;
        for (size_t i = 0; i < n; i++) stray_byte(chunk[i]);
    }
}

/* Antes de preguntar: se atiende lo que haya llegado y se acaba la trama a medias. Quien pregunta empieza
 * a leer de cero, y un trozo de espectro partido entre los dos se perdía. */
static void io_rx_flush(void *ctx)
{
    (void)ctx;
    drain_rx_for_scope();
    uint32_t t0 = io_millis(NULL);
    uint8_t b;
    while (s_scope_framer.state != 0 && io_millis(NULL) - t0 < 12u) {
        if (io_rx_byte(NULL, &b, 4) != 1) break;
        stray_byte(b);
    }
    if (s_scope_framer.state != 0) lb_framer_reset(&s_scope_framer);
}

static uint32_t io_millis(void *ctx) { (void)ctx; return (uint32_t)(esp_timer_get_time() / 1000ULL); }
static void io_sleep_ms(void *ctx, uint32_t ms) { (void)ctx; vTaskDelay(pdMS_TO_TICKS(ms)); }
static void io_on_raw_frame(void *ctx, bool is_tx, const uint8_t *frame, int len)
{
    (void)ctx;
    if (!is_tx && len >= 11 && frame[4] == 0x27 && frame[5] == 0x00) {
        link_scope_feed_civ_frame(frame, len);
        return; /* no inundar el monitor CLI con 150 tramas/s de cascada */
    }
    if (!is_tx && len >= 10 && frame[2] == LB_ADDR_ESP32 && frame[4] == LB_CMD_BUS) {
        (void)link_net_handle_bus_frame(frame, len);      /* la radio pregunta mientras se espera otra respuesta: antes se perdia */
    }
    if (!is_tx && len >= 8) {
        snoop_unsolicited_civ(frame, len);
    }
    link_print_frame_decoded(is_tx, frame, len);
}

/* Motor CI-V de alta velocidad en Core 1:
 *  - Drena USB RX cada 2 ms SIEMPRE (cascada 0x27 a máxima velocidad + Transceive 0x00/0x01 en <5 ms).
 *  - Encuesta ligera de Freq + S-Meter cada 200 ms (scope ON) o 90 ms (scope OFF) y empuja por WebSocket.
 *  - Encuesta lenta rotativa (DSP/niveles/LINCE-BUS) en segundo plano para que /api/status responda en <2 ms sin frenar la cascada.
 */
static void poll_slot_group(uint8_t slot);
static int  query_freq_to(uint64_t *out_hz, uint32_t timeout_ms);

static void civ_scope_pump_task(void *arg)
{
    (void)arg;
    lb_framer_reset(&s_scope_framer);
    uint32_t last_fast_ms = 0;
    uint32_t last_slow_ms = 0;
    bool     synced_once  = false;
    uint8_t  civ_miss_cnt = 0;

    while (1) {
        bool phys_ready = (s_cfg.port == LINK_PORT_USB) ? s_usb.vcp_connected : true;
        if (!phys_ready) {
            if (s_rad.ok || s_lbus_cached_ok) {
                s_rad.ok = false;
                s_lbus_cached_ok = false;
                synced_once = false;
                civ_miss_cnt = 0;
                notify_fast_rig();
            }
            vTaskDelay(pdMS_TO_TICKS(60));
            continue;
        }

        vcp_sigue();
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
        link_scope_status_t ss;
        link_scope_get_status(&ss);

        if (xSemaphoreTake(s_bus_mux, pdMS_TO_TICKS(4)) == pdTRUE) {
            /* 1. Drenaje inmediato de 0x27 y Transceive 0x00/0x01 */
            drain_rx_for_scope();

            /* 2. Encuesta rápida Freq + S-Meter (histéresis de 4 fallos para evitar falsas desconexiones) */
            const bool son = s_sound && !link_audio_is_tx_armed();      /* cada respuesta de la radio le tapa una trama de sonido */
            uint32_t fast_int = son ? 3000u : s_flujo ? 500u : ss.enabled ? 200u : 90u;
            if (now - last_fast_ms >= fast_int) {
                last_fast_ms = now;
                uint64_t hz = 0;
                if (query_freq_to(&hz, 120) == 1) {
                    civ_miss_cnt = 0;
                    s_rad.ok = true;
                    (void)link_civ_query_ptt(&s_rad.ptt);
                    if (s_rad.ptt) {                 /* transmitiendo: lo que importa, en cada vuelta */
                        (void)link_civ_query_meter(0x11, &s_rad.po);
                        (void)link_civ_query_meter(0x12, &s_rad.swr);
                        (void)link_civ_query_meter(0x13, &s_rad.alc);
                        (void)link_civ_query_meter(0x14, &s_rad.comp_m);
                        (void)link_civ_query_meter(0x16, &s_rad.id_m);
                    } else {
                        s_rad.po = s_rad.alc = s_rad.comp_m = s_rad.id_m = 0;
                        (void)link_civ_query_meter(0x02, &s_rad.smeter);
                    }
                    if (!synced_once) {
                        synced_once = true;
                        (void)link_civ_query_mode(&s_rad.mode, &s_rad.filt);
                        for (uint8_t sl = 0; sl < POLL_SLOTS; sl++) poll_slot_group(sl);
                    }
                    notify_fast_rig();
                } else {
                    if (civ_miss_cnt < 10) civ_miss_cnt++;
                    if (civ_miss_cnt >= 4 && s_rad.ok) {
                        s_rad.ok = false;
                        synced_once = false;
                        notify_fast_rig();
                    }
                }
            }

            /* 3. Encuesta lenta rotativa (1 grupo DSP + LINCE-BUS PING) */
            uint32_t slow_int = son ? 30000u : s_flujo ? 3000u : ss.enabled ? 1200u : 450u;
            if (now - last_slow_ms >= slow_int) {
                last_slow_ms = now;
                if (s_rad.ok) {
                    (void)link_civ_query_mode(&s_rad.mode, &s_rad.filt);
                    poll_slot_group(s_poll_slot);
                    s_poll_slot = (uint8_t)((s_poll_slot + 1) % POLL_SLOTS);
                }
                lb_ping_t pg = {0};
                if (lb_ping(&s_lb, &pg) == LB_RES_OK) {
                    s_lbus_cached_ok   = true;
                    s_lbus_cached_ping = pg;
                    if ((s_lbus_diag_div++ % 3) == 0 || s_lbus_cached_diag.buenas == 0) {
                        lb_diag_t dg = {0};
                        if (lb_diag(&s_lb, &dg) == LB_RES_OK) s_lbus_cached_diag = dg;
                    }
                } else {
                    s_lbus_cached_ok = false;
                }
            }

            xSemaphoreGive(s_bus_mux);
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

/* ---- Inicialización pública ---- */
esp_err_t link_transport_init(void)
{
    nvs_load_config();

    s_bus_mux = xSemaphoreCreateMutex();
    s_usb_rx  = xStreamBufferCreate(USB_RX_BUF_SIZE, 1);
    s_tx_mux  = xSemaphoreCreateMutex();
    if (!s_bus_mux || !s_tx_mux || !s_usb_rx) return ESP_ERR_NO_MEM;

    gpio_config_t gcfg = {
        .pin_bit_mask = (1ULL << LINK_SW0_GPIO) | (1ULL << LINK_SW1_GPIO) |
                        (1ULL << LINK_SW2_GPIO) | (1ULL << LINK_BTN_RESET_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&gcfg);

    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, UART1_RX_BUF_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart1_apply_config());

    lb_transport_t io = {
        .tx           = io_tx,
        .rx_byte      = io_rx_byte,
        .rx_flush     = io_rx_flush,
        .millis       = io_millis,
        .sleep_ms     = io_sleep_ms,
        .on_raw_frame = io_on_raw_frame,
        .ctx          = NULL,
    };
    lb_client_init(&s_lb, &io, s_cfg.radio_addr);
    s_lb.timeout_ms = s_cfg.timeout_ms;

    int rc = usbh_initialize(0, ESP_USB_FS0_BASE);
    s_usb.usb_host_ready = (rc == 0);
    ESP_LOGI(TAG, "CherryUSB Host FS0 inicializado (rc=%d)", rc);
    xTaskCreatePinnedToCore(civ_scope_pump_task, "civ_scope", 5120, NULL, 12, NULL, 1);
    return (rc == 0) ? ESP_OK : ESP_FAIL;
}

bool link_bus_lock(uint32_t timeout_ms)
{
    return s_bus_mux && (xSemaphoreTake(s_bus_mux, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
}
void link_bus_unlock(void) { if (s_bus_mux) xSemaphoreGive(s_bus_mux); }
lb_client_t *link_bus_client(void) { return &s_lb; }
void link_get_config(link_config_t *out) { if (out) *out = s_cfg; }

esp_err_t link_set_port(link_port_t port)
{
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;
    s_cfg.port = port;
    io_rx_flush(NULL);
    nvs_save_config();
    link_bus_unlock();
    return ESP_OK;
}

esp_err_t link_set_baud(uint32_t baud)
{
    if (baud < 1200 || baud > 230400) return ESP_ERR_INVALID_ARG;
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;
    s_cfg.baud = baud;
    uart_set_baudrate(UART_NUM_1, baud);
    if (s_vcp && !s_vcp->closing) (void)vcp_apply_line_coding(s_vcp, baud);
    io_rx_flush(NULL);
    nvs_save_config();
    link_bus_unlock();
    return ESP_OK;
}

esp_err_t link_set_radio_addr(uint8_t addr)
{
    if (addr == 0 || addr == LB_ADDR_ESP32) return ESP_ERR_INVALID_ARG;
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;
    s_cfg.radio_addr = addr;
    s_lb.radio_addr  = addr;
    nvs_save_config();
    link_bus_unlock();
    return ESP_OK;
}

esp_err_t link_set_tx_inv(bool inv)
{
    if (!link_bus_lock(1000)) return ESP_ERR_TIMEOUT;
    s_cfg.uart_tx_inv = inv;
    uart1_apply_config();
    nvs_save_config();
    link_bus_unlock();
    return ESP_OK;
}

void link_get_usb_status(link_usb_status_t *out) { if (out) *out = s_usb; }

void link_usb_print_devices(void)
{
    link_out_printf("CherryUSB Host (lsusb -t en consola UART0; resumen VCP abajo):\n");
    char *argv[] = { "lsusb", "-t" };
    lsusb(2, argv);
    link_out_printf("  VCP activo: %s", s_usb.vcp_connected ? "SI" : "NO");
    if (s_usb.vcp_connected) {
        link_out_printf(" (VID:PID=%04X:%04X @ %" PRIu32 " bps)\n", s_usb.vid, s_usb.pid, s_usb.vcp_baud);
    } else {
        link_out_printf("\n");
    }
}

void link_set_monitor(civ_mon_mode_t mode) { s_mon = mode; }
civ_mon_mode_t link_get_monitor(void) { return s_mon; }

/* ---- Bloqueo centralizado de seguridad RF (NUNCA transmitir hasta Fase 6) ---- */
bool link_civ_is_tx_blocked(const uint8_t *frame, int len)
{
    return txg_is_blocked(frame, len);   /* link_txguard.h */
}

/* ---- Intercambio CI-V estándar ---- */
int link_civ_exchange(const uint8_t *tx_frame, int tx_len,
                      uint8_t *rx_frame, int rx_cap, uint32_t timeout_ms)
{
    if (!tx_frame || tx_len < 6) return -1;
    if (link_civ_is_tx_blocked(tx_frame, tx_len)) {
        ESP_LOGW(TAG, "SEGURIDAD RF: bloqueada trama CI-V TX (cmd=0x%02X)", tx_frame[4]);
        return -99;
    }
    io_rx_flush(NULL);
    link_print_frame_decoded(true, tx_frame, tx_len);

    uint32_t t0 = io_millis(NULL);
    if (io_tx(NULL, tx_frame, (size_t)tx_len) != tx_len) return -2;

    lb_framer_t fr;
    lb_framer_reset(&fr);
    uint8_t src_expected = tx_frame[2];
    uint8_t dst_expected = tx_frame[3];

    while (1) {
        uint32_t el = io_millis(NULL) - t0;
        if (el >= timeout_ms) return 0;
        uint8_t b = 0;
        int r = io_rx_byte(NULL, &b, timeout_ms - el);
        if (r <= 0) return (r < 0) ? -2 : 0;
        int flen = lb_framer_feed(&fr, b);
        if (flen <= 0) continue;

        if (flen >= 11 && fr.buf[4] == 0x27 && fr.buf[5] == 0x00) {
            link_scope_feed_civ_frame(fr.buf, flen);
            continue;
        }
        if (flen >= 10 && fr.buf[2] == LB_ADDR_ESP32 && fr.buf[4] == LB_CMD_BUS && dst_expected != LB_ADDR_ESP32) {
            (void)link_net_handle_bus_frame(fr.buf, flen);
            continue;
        }
        link_print_frame_decoded(false, fr.buf, flen);
        if (flen == tx_len && memcmp(fr.buf, tx_frame, (size_t)flen) == 0) continue;
        if (flen >= 8 && fr.buf[2] != dst_expected) {
            snoop_unsolicited_civ(fr.buf, flen);
        }
        if (flen >= 6 && fr.buf[2] == dst_expected && fr.buf[3] == src_expected) {
            int copy = (flen < rx_cap) ? flen : rx_cap;
            if (rx_frame && copy > 0) memcpy(rx_frame, fr.buf, (size_t)copy);
            return flen;
        }
    }
}

static int query_freq_to(uint64_t *out_hz, uint32_t to_ms)
{
    uint8_t req[6] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x03, 0xFD };
    uint8_t rsp[32];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), to_ms);
    if (n >= 11 && rsp[4] == 0x03) {
        uint64_t hz = bcd_to_freq_hz(rsp + 5);
        s_rad.freq_hz = hz;
        if (out_hz) *out_hz = hz;
        return 1;
    }
    return n;
}

int link_civ_query_freq_hz(uint64_t *out_hz)
{
    return query_freq_to(out_hz, 350);
}

int link_civ_query_mode(uint8_t *out_mode, uint8_t *out_filt)
{
    uint8_t req[6] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x04, 0xFD };
    uint8_t rsp[32];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 160);
    if (n >= 8 && rsp[4] == 0x04) {
        s_rad.mode = rsp[5];
        if (rsp[6] >= 1 && rsp[6] <= 3) s_rad.filt = rsp[6];
        if (out_mode) *out_mode = rsp[5];
        if (out_filt) *out_filt = rsp[6];
        return 1;
    }
    return n;
}

int link_civ_query_data_mode(uint8_t *out_data, uint8_t *out_filt)
{
    uint8_t req[7] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x1A, 0x06, 0xFD };
    uint8_t rsp[32];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 140);
    if (n >= 9 && rsp[4] == 0x1A && rsp[5] == 0x06) {
        s_rad.data_mode = (rsp[6] != 0) ? 1 : 0;
        if (out_data) *out_data = s_rad.data_mode;
        if (out_filt && rsp[7] >= 1 && rsp[7] <= 3) *out_filt = rsp[7];
        return 1;
    }
    return n;
}

int link_civ_query_meter(uint8_t subcmd, uint16_t *out_val)
{
    uint8_t req[7] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x15, subcmd, 0xFD };
    uint8_t rsp[32];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 140);
    if (n >= 9 && rsp[4] == 0x15 && rsp[5] == subcmd) {
        uint16_t v = (uint16_t)((rsp[6] >> 4) * 1000 + (rsp[6] & 0xF) * 100 +
                                (rsp[7] >> 4) * 10 + (rsp[7] & 0xF));
        if (out_val) *out_val = v;
        return 1;
    }
    return n;
}

int link_civ_query_level(uint8_t subcmd, uint16_t *out_val)
{
    uint8_t req[7] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x14, subcmd, 0xFD };
    uint8_t rsp[32];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 140);
    if (n >= 9 && rsp[4] == 0x14 && rsp[5] == subcmd) {
        uint16_t v = (uint16_t)((rsp[6] >> 4) * 1000 + (rsp[6] & 0xF) * 100 +
                                (rsp[7] >> 4) * 10 + (rsp[7] & 0xF));
        if (v > 255) v = 255;
        if (out_val) *out_val = v;
        return 1;
    }
    return n;
}

int link_civ_query_ptt(uint8_t *out_tx)
{
    uint8_t req[7] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x1C, 0x00, 0xFD };
    uint8_t rsp[32];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 140);
    if (n >= 8 && rsp[4] == 0x1C && rsp[5] == 0x00) {
        s_rad.ptt = rsp[6];
        if (out_tx) *out_tx = rsp[6];
        return 1;
    }
    return n;
}

int link_civ_query_cmd1(uint8_t cmd, uint8_t *out_val)
{
    uint8_t req[6] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, cmd, 0xFD };
    uint8_t rsp[24];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 140);
    if (n >= 7 && rsp[4] == cmd) {
        if (out_val) *out_val = rsp[5];
        return 1;
    }
    return n;
}

int link_civ_query_func(uint8_t cmd, uint8_t subcmd, uint8_t *out_val)
{
    uint8_t req[7] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, cmd, subcmd, 0xFD };
    uint8_t rsp[24];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 140);
    if (n >= 8 && rsp[4] == cmd && rsp[5] == subcmd) {
        if (out_val) *out_val = rsp[6];
        return 1;
    }
    return n;
}

int link_civ_query_rit(uint8_t *out_on, int16_t *out_hz)
{
    uint8_t on = 0;
    int r1 = link_civ_query_func(0x21, 0x01, &on);
    if (r1 == 1) {
        s_rad.rit_on = (on != 0) ? 1 : 0;
        if (out_on) *out_on = s_rad.rit_on;
    }
    uint8_t req[7] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x21, 0x00, 0xFD };
    uint8_t rsp[24];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 140);
    if (n >= 10 && rsp[4] == 0x21 && rsp[5] == 0x00) {
        int mag = ((rsp[7] >> 4) & 0xF) * 1000 + (rsp[7] & 0xF) * 100 +
                  ((rsp[6] >> 4) & 0xF) * 10   + (rsp[6] & 0xF);
        int16_t hz = (rsp[8] != 0) ? (int16_t)(-mag) : (int16_t)mag;
        s_rad.rit_hz = hz;
        if (out_hz) *out_hz = hz;
        return 1;
    }
    return (r1 == 1) ? 1 : n;
}

/* Lee una frecuencia que no es la del VFO en uso: 25 01 (el otro VFO) o 1C 03 (la de transmitir) */
static void query_other_freq(uint8_t cmd, uint8_t sub, uint64_t *out)
{
    uint8_t req[7] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, cmd, sub, 0xFD };
    uint8_t rsp[24];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 140);
    if (n >= 12 && rsp[4] == cmd && rsp[5] == sub) *out = bcd_to_freq_hz(rsp + 6);
}

static void poll_slot_group(uint8_t slot)
{
    switch (slot) {
    case 0:
        (void)link_civ_query_data_mode(&s_rad.data_mode, NULL);
        (void)link_civ_query_meter(0x12, &s_rad.swr);
        (void)link_civ_query_ptt(&s_rad.ptt);
        break;
    case 1:
        (void)link_civ_query_cmd1(0x11, &s_rad.att);
        (void)link_civ_query_func(0x16, 0x02, &s_rad.preamp);
        (void)link_civ_query_func(0x16, 0x12, &s_rad.agc);
        break;
    case 2:
        (void)link_civ_query_func(0x16, 0x22, &s_rad.nb);
        (void)link_civ_query_func(0x16, 0x40, &s_rad.nr);
        (void)link_civ_query_func(0x16, 0x41, &s_rad.anf);
        (void)link_civ_query_func(0x16, 0x48, &s_rad.mn);
        (void)link_civ_query_func(0x16, 0x65, &s_rad.ip_plus);
        break;
    case 3:
        (void)link_civ_query_func(0x1C, 0x01, &s_rad.tuner);
        (void)link_civ_query_cmd1(0x0F, &s_rad.split);
        (void)link_civ_query_rit(&s_rad.rit_on, &s_rad.rit_hz);
        break;
    case 6:
        (void)link_civ_query_level(0x07, &s_rad.pbt1);
        (void)link_civ_query_level(0x08, &s_rad.pbt2);
        (void)link_civ_query_func(0x1A, 0x03, &s_rad.bw);
        (void)link_civ_query_func(0x15, 0x01, &s_rad.sql_open);
        (void)link_civ_query_func(0x15, 0x07, &s_rad.ovf);
        break;
    case 7:
        (void)link_civ_query_func(0x16, 0x44, &s_rad.comp);
        (void)link_civ_query_func(0x16, 0x45, &s_rad.mon);
        (void)link_civ_query_func(0x16, 0x46, &s_rad.vox);
        (void)link_civ_query_func(0x16, 0x47, &s_rad.bkin);
        break;
    case 8:
        query_other_freq(0x25, 0x01, &s_rad.other_hz);
        (void)link_civ_query_func(0x26, 0x01, &s_rad.other_mode);
        query_other_freq(0x1C, 0x03, &s_rad.tx_hz);
        break;
    case 4:
        (void)link_civ_query_level(0x01, &s_rad.af_lvl);
        (void)link_civ_query_level(0x02, &s_rad.rf_lvl);
        (void)link_civ_query_level(0x03, &s_rad.sql_lvl);
        break;
    default:
        (void)link_civ_query_level(0x06, &s_rad.nr_lvl);
        (void)link_civ_query_level(0x12, &s_rad.nb_lvl);
        (void)link_civ_query_level(0x0A, &s_rad.rfpwr_lvl);
        (void)link_civ_query_meter(0x13, &s_rad.alc);
        (void)link_civ_query_meter(0x15, &s_rad.vd);
        break;
    }
}

int link_civ_poll_state_locked(link_radio_state_t *out)
{
    if (s_cfg.port == LINK_PORT_USB && !s_usb.vcp_connected) {
        s_rad.ok = false;
        if (out) *out = s_rad;
        return 0;
    }
    bool was_ok = s_rad.ok;
    uint64_t hz = 0;
    if (query_freq_to(&hz, 140) != 1) {
        s_rad.ok = false;
        if (out) *out = s_rad;
        return 0;
    }
    s_rad.ok = true;
    (void)link_civ_query_mode(&s_rad.mode, &s_rad.filt);
    (void)link_civ_query_meter(0x02, &s_rad.smeter);

    if (!was_ok) {
        /* Primera conexión con la IC-7300: sincronizar estado completo de una vez */
        for (uint8_t sl = 0; sl < POLL_SLOTS; sl++) poll_slot_group(sl);
    } else {
        poll_slot_group(s_poll_slot);
        s_poll_slot = (uint8_t)((s_poll_slot + 1) % POLL_SLOTS);
    }
    if (out) *out = s_rad;
    return 1;
}

void link_civ_get_cached_state(link_radio_state_t *out)
{
    if (out) *out = s_rad;
}

static void freq_hz_to_bcd(uint64_t hz, uint8_t b[5])
{
    for (int i = 0; i < 5; i++) {
        uint8_t lo = (uint8_t)(hz % 10ULL); hz /= 10ULL;
        uint8_t hi = (uint8_t)(hz % 10ULL); hz /= 10ULL;
        b[i] = (uint8_t)((hi << 4) | lo);
    }
}

int link_civ_set_freq_hz(uint64_t hz)
{
    if (hz < 30000ULL || hz > 74800000ULL) return -1;
    uint8_t req[11] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x05, 0,0,0,0,0, 0xFD };
    freq_hz_to_bcd(hz, req + 5);
    uint8_t rsp[16];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 300);
    if (n >= 6 && rsp[4] == 0xFB) {
        s_rad.freq_hz = hz;
        return 1;
    }
    return n;
}

int link_civ_set_mode(uint8_t mode, uint8_t filt, int data_mode)
{
    if (filt < 1 || filt > 3) filt = 1;
    uint8_t req[8] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x06, mode, filt, 0xFD };
    uint8_t rsp[16];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 300);
    bool ok = (n >= 6 && rsp[4] == 0xFB);
    if (ok) {
        s_rad.mode = mode;
        s_rad.filt = filt;
    }
    if (data_mode >= 0) {
        uint8_t dreq[9] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x1A, 0x06,
                            data_mode ? 0x01u : 0x00u, data_mode ? filt : 0x00u, 0xFD };
        int dn = link_civ_exchange(dreq, sizeof(dreq), rsp, sizeof(rsp), 300);
        if (dn >= 6 && rsp[4] == 0xFB) {
            s_rad.data_mode = data_mode ? 1 : 0;
            ok = true;
        }
    }
    return ok ? 1 : n;
}

int link_civ_set_cmd1(uint8_t cmd, uint8_t val)
{
    uint8_t req[7] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, cmd, val, 0xFD };
    if (link_civ_is_tx_blocked(req, sizeof(req))) return -99;
    uint8_t rsp[16];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 300);
    if (n >= 6 && rsp[4] == 0xFB) {
        if (cmd == 0x11) s_rad.att = val;
        else if (cmd == 0x0F) s_rad.split = (val != 0) ? 1 : 0;
        else if (cmd == 0x07) {
            if (val == 0x00) s_rad.vfo = 0;
            else if (val == 0x01) s_rad.vfo = 1;
            else if (val == 0xB0) s_rad.vfo ^= 1;
            (void)query_freq_to(&s_rad.freq_hz, 150);
            (void)link_civ_query_mode(&s_rad.mode, &s_rad.filt);
        }
        return 1;
    }
    return n;
}

int link_civ_set_func(uint8_t cmd, uint8_t subcmd, uint8_t val)
{
    /* Redirigir comandos CI-V de 1 solo octeto de datos (sin subcomando!) */
    if (cmd == 0x07 || cmd == 0x0F || cmd == 0x11) {
        return link_civ_set_cmd1(cmd, val);
    }
    uint8_t req[8] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, cmd, subcmd, val, 0xFD };
    if (link_civ_is_tx_blocked(req, sizeof(req))) return -99;
    uint8_t rsp[16];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 300);
    if (n >= 6 && rsp[4] == 0xFB) {
        if (cmd == 0x16) {
            switch (subcmd) {
            case 0x02: s_rad.preamp  = val; break;
            case 0x12: s_rad.agc     = val; break;
            case 0x22: s_rad.nb      = val ? 1 : 0; break;
            case 0x40: s_rad.nr      = val ? 1 : 0; break;
            case 0x41: s_rad.anf     = val ? 1 : 0; break;
            case 0x48: s_rad.mn      = val ? 1 : 0; break;
            case 0x65: s_rad.ip_plus = val ? 1 : 0; break;
            default: break;
            }
        } else if (cmd == 0x1C && subcmd == 0x01) {
            s_rad.tuner = val ? 1 : 0;
        }
        return 1;
    }
    return n;
}

int link_civ_set_level(uint8_t subcmd, uint16_t val)
{
    if (val > 255) val = 255;
    uint8_t hi = (uint8_t)(((val / 100u) & 0xFu));
    uint8_t lo = (uint8_t)((((val / 10u) % 10u) << 4) | (val % 10u));
    uint8_t req[9] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x14, subcmd, hi, lo, 0xFD };
    uint8_t rsp[16];
    int n = link_civ_exchange(req, sizeof(req), rsp, sizeof(rsp), 300);
    if (n >= 6 && rsp[4] == 0xFB) {
        switch (subcmd) {
        case 0x01: s_rad.af_lvl    = val; break;
        case 0x02: s_rad.rf_lvl    = val; break;
        case 0x03: s_rad.sql_lvl   = val; break;
        case 0x06: s_rad.nr_lvl    = val; break;
        case 0x0A: s_rad.rfpwr_lvl = val; break;
        case 0x12: s_rad.nb_lvl    = val; break;
        default: break;
        }
        return 1;
    }
    return n;
}

int link_civ_set_rit(int rit_on, int set_offset, int16_t offset_hz)
{
    uint8_t rsp[16];
    bool any_ok = false;
    int last_n = 0;

    if (rit_on >= 0) {
        uint8_t r1[8] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x21, 0x01, rit_on ? 0x01u : 0x00u, 0xFD };
        last_n = link_civ_exchange(r1, sizeof(r1), rsp, sizeof(rsp), 300);
        if (last_n >= 6 && rsp[4] == 0xFB) {
            s_rad.rit_on = rit_on ? 1 : 0;
            any_ok = true;
        }
    }
    if (set_offset) {
        if (offset_hz > 9999)  offset_hz = 9999;
        if (offset_hz < -9999) offset_hz = -9999;
        uint8_t sign = (offset_hz < 0) ? 0x01u : 0x00u;
        int mag = (offset_hz < 0) ? -offset_hz : offset_hz;
        uint8_t lo = (uint8_t)((((mag / 10) % 10) << 4) | (mag % 10));
        uint8_t hi = (uint8_t)((((mag / 1000) % 10) << 4) | ((mag / 100) % 10));
        uint8_t r2[10] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x21, 0x00, lo, hi, sign, 0xFD };
        last_n = link_civ_exchange(r2, sizeof(r2), rsp, sizeof(rsp), 300);
        if (last_n >= 6 && rsp[4] == 0xFB) {
            s_rad.rit_hz = offset_hz;
            any_ok = true;
        }
    }
    return any_ok ? 1 : last_n;
}

static inline uint8_t to_bcd2(uint32_t v)
{
    return (uint8_t)((((v / 10u) % 10u) << 4) | (v % 10u));
}

static inline uint8_t from_bcd2(uint8_t b)
{
    return (uint8_t)(((b >> 4) & 0x0Fu) * 10u + (b & 0x0Fu));
}

/* Sincroniza fecha y hora hardware de la IC-7300 vía CI-V 1A 05 00 94 (fecha) y 1A 05 00 95 (hora, resetea seg=00) */
int link_civ_set_datetime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t min)
{
    if (year < 2000 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31 || hour > 23 || min > 59) {
        return -1;
    }
    uint8_t rsp[16] = {0};
    uint8_t fd[13] = {
        0xFE, 0xFE, s_cfg.radio_addr, 0xE0,
        0x1A, 0x05, 0x00, 0x94,
        to_bcd2(year / 100u), to_bcd2(year % 100u), to_bcd2(month), to_bcd2(day),
        0xFD
    };
    int r1 = link_civ_exchange(fd, sizeof(fd), rsp, sizeof(rsp), 300);

    uint8_t ft[11] = {
        0xFE, 0xFE, s_cfg.radio_addr, 0xE0,
        0x1A, 0x05, 0x00, 0x95,
        to_bcd2(hour), to_bcd2(min),
        0xFD
    };
    int r2 = link_civ_exchange(ft, sizeof(ft), rsp, sizeof(rsp), 300);
    return (r1 >= 6 && r2 >= 6 && rsp[4] == 0xFB) ? 1 : ((r2 > 0) ? r2 : r1);
}

int link_civ_query_datetime(uint16_t *year, uint8_t *month, uint8_t *day, uint8_t *hour, uint8_t *min)
{
    uint8_t rsp[24] = {0};
    uint8_t qd[9] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x1A, 0x05, 0x00, 0x94, 0xFD };
    int r1 = link_civ_exchange(qd, sizeof(qd), rsp, sizeof(rsp), 250);
    if (r1 >= 13 && rsp[4] == 0x1A && rsp[5] == 0x05 && rsp[7] == 0x94) {
        if (year)  *year  = (uint16_t)(from_bcd2(rsp[8]) * 100u + from_bcd2(rsp[9]));
        if (month) *month = from_bcd2(rsp[10]);
        if (day)   *day   = from_bcd2(rsp[11]);
    } else {
        return 0;
    }
    uint8_t qt[9] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x1A, 0x05, 0x00, 0x95, 0xFD };
    int r2 = link_civ_exchange(qt, sizeof(qt), rsp, sizeof(rsp), 250);
    if (r2 >= 11 && rsp[4] == 0x1A && rsp[5] == 0x05 && rsp[7] == 0x95) {
        if (hour) *hour = from_bcd2(rsp[8]);
        if (min)  *min  = from_bcd2(rsp[9]);
        return 1;
    }
    return 0;
}

int link_civ_set_ptt_armed(bool on)
{
    if (on && !link_audio_is_tx_armed()) {
        return -99;
    }
    uint8_t f[8] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x1C, 0x00, on ? 0x01 : 0x00, 0xFD };
    link_print_frame_decoded(true, f, sizeof(f));
    if (io_tx(NULL, f, sizeof(f)) != (int)sizeof(f)) return -1;
    s_rad.ptt = on ? 1 : 0;
    return 1;
}

/* PTT OFF sin esperar el turno del bus: una descarga de la SD lo ocupa muchos segundos. */
bool link_civ_ptt_off_now(void)
{
    const uint8_t f[8] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x1C, 0x00, 0x00, 0xFD };
    return io_tx(NULL, f, sizeof(f)) == (int)sizeof(f);
}

/* PTT OFF con el bus en exclusiva. Solo es cierto si la radio contesta FB. */
bool link_civ_ptt_off_confirm(void)
{
    const uint8_t f[8] = { 0xFE, 0xFE, s_cfg.radio_addr, 0xE0, 0x1C, 0x00, 0x00, 0xFD };
    uint8_t rsp[16];
    if (!link_bus_lock(50)) return false;
    int n = link_civ_exchange(f, sizeof(f), rsp, sizeof(rsp), 250);
    link_bus_unlock();
    if (n < 6 || rsp[4] != 0xFB) return false;
    s_rad.ptt = 0;
    return true;
}

int link_civ_send_raw(const uint8_t *frame, int len)
{
    if (!frame || len <= 0 || link_civ_is_tx_blocked(frame, len)) return -99;
    link_print_frame_decoded(true, frame, len);
    return io_tx(NULL, frame, len);
}
