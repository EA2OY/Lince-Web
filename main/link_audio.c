/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Driver nativo CherryUSB Host UAC1 para PCM2901 (IC-7300) y códecs USB Audio 1.0.
 * - No requiere IAD ni Feature Unit (100% compatible con TI/Burr-Brown PCM2901 08BB:2901).
 * - RX ISO IN continuo -> filtrado/diezmado limpio a 16 kHz PCM16 mono -> paquetes 652 B (20 ms) a /ws/audio.
 * - TX ISO OUT continuo -> buffer jitter PSRAM -> interpolación limpia -> gated por Interlock + Watchdog 1.5 s + TOT.
 */
#include "link_audio.h"
#include "link_transport.h"

#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "usbh_core.h"

#include "link_txguard.h"

static const char *TAG = "LINK_AUD";

#define USB_CLASS_AUDIO          0x01
#define USB_SUBCLASS_AUDIOCONTROL 0x01
#define USB_SUBCLASS_AUDIOSTREAM 0x02
#define UAC_CS_INTERFACE         0x24
#define UAC_AS_FORMAT_TYPE       0x02
#define UAC_SET_CUR              0x01
#define UAC_EP_SAMPLING_FREQ_CTL 0x01

#define ISO_PKTS_PER_URB         8   /* 8 ms por URB ISO */
#define RX_RING_SAMPLES          8192 /* ~512 ms @ 16 kHz en PSRAM */
#define TX_RING_SAMPLES          8192 /* ~512 ms @ 16 kHz en PSRAM */

typedef struct {
    struct usbh_hubport           *hport;
    uint8_t                        intf;
    uint8_t                        alt;
    struct usb_endpoint_descriptor ep_desc;
    struct usb_endpoint_descriptor *ep;
    uint16_t                       mps;
    uint32_t                       rate;
    uint8_t                        ch;
    bool                           has_freq_ctl;
    struct usbh_urb               *urb;
    uint8_t                       *dma_buf;
    volatile bool                  active;
    volatile bool                  closing;
} uac_stream_t;

static uac_stream_t s_rx = {0};
static uac_stream_t s_tx = {0};

static int16_t *s_rx_ring = NULL;
static volatile bool s_ptt_remote = false;      /* lo ha pedido Hamlib: no manda audio por aquí */
static volatile uint32_t s_rx_wr = 0, s_rx_rd = 0;

static int16_t *s_tx_ring = NULL;
static volatile uint32_t s_tx_wr = 0, s_tx_rd = 0;

static link_audio_rx_cb_t s_rx_cb = NULL;
static volatile int s_rx_clients = 0;

static link_audio_status_t s_st = {
    .tot_sec = 60,
};

static volatile int64_t s_tx_last_pkt_us = 0;
static volatile int64_t s_ptt_start_us   = 0;
static uint16_t s_rx_seq = 0;

static volatile txg_release_t s_release = { .pending = true };   /* al arrancar también se manda PTT OFF: el ESP32 pudo reiniciarse transmitiendo */
static volatile bool     s_release_boot = true;
static SemaphoreHandle_t s_ptt_mux  = NULL;
static TaskHandle_t      s_ptt_task = NULL;

/* Acumuladores de diezmado/interpolación */
static int32_t s_decim_acc = 0;
static uint8_t s_decim_cnt = 0;
static int16_t s_tx_prev_samp = 0;
static int16_t s_tx_curr_samp = 0;
static uint8_t s_interp_pos = 0;

/* ---- Ring buffers lock-free single-producer / single-consumer ---- */
static inline void rx_ring_push(int16_t s)
{
    if (!s_rx_ring) return;
    uint32_t wr = s_rx_wr;
    uint32_t next = (wr + 1) & (RX_RING_SAMPLES - 1);
    if (next == s_rx_rd) {
        s_st.rx_overruns++;
        s_rx_rd = (s_rx_rd + 1) & (RX_RING_SAMPLES - 1);
    }
    s_rx_ring[wr] = s;
    s_rx_wr = next;
}

static inline uint32_t rx_ring_avail(void)
{
    return (s_rx_wr - s_rx_rd) & (RX_RING_SAMPLES - 1);
}

static inline int16_t rx_ring_pop(void)
{
    uint32_t rd = s_rx_rd;
    int16_t v = s_rx_ring[rd];
    s_rx_rd = (rd + 1) & (RX_RING_SAMPLES - 1);
    return v;
}

static inline uint32_t tx_ring_avail(void)
{
    return (s_tx_wr - s_tx_rd) & (TX_RING_SAMPLES - 1);
}

static inline int16_t tx_ring_pop(void)
{
    if (!s_tx_ring || s_tx_wr == s_tx_rd) return 0;
    uint32_t rd = s_tx_rd;
    int16_t v = s_tx_ring[rd];
    s_tx_rd = (rd + 1) & (TX_RING_SAMPLES - 1);
    return v;
}

/* ---- Parser ligero de descriptores UAC1 sobre raw_config_desc ---- */
typedef struct {
    uint8_t  alt;
    uint8_t  ch;
    uint8_t  bits;
    uint32_t best_rate;
    bool     is_in;
    bool     has_freq_ctl;
    uint16_t mps;
    struct usb_endpoint_descriptor ep_desc;
} uac_alt_cand_t;

static uint32_t pick_best_rate(const uint8_t *fmt, uint8_t len)
{
    if (len < 11) return 48000;
    uint8_t nfreq = fmt[7];
    if (nfreq == 0 && len >= 14) {
        /* Rango continuo [min, max] */
        uint32_t fmin = fmt[8] | ((uint32_t)fmt[9] << 8) | ((uint32_t)fmt[10] << 16);
        uint32_t fmax = fmt[11] | ((uint32_t)fmt[12] << 8) | ((uint32_t)fmt[13] << 16);
        if (16000 >= fmin && 16000 <= fmax) return 16000;
        if (48000 >= fmin && 48000 <= fmax) return 48000;
        return fmax;
    }
    uint32_t best = 0;
    for (uint8_t i = 0; i < nfreq && (size_t)(8 + i * 3 + 3) <= len; i++) {
        uint32_t f = fmt[8 + i * 3] | ((uint32_t)fmt[9 + i * 3] << 8) | ((uint32_t)fmt[10 + i * 3] << 16);
        if (f == 16000) return 16000; /* Óptimo 1:1 */
        if (f == 48000) best = 48000;
        else if (f == 32000 && best != 48000) best = 32000;
        else if (best == 0) best = f;
    }
    return best ? best : 48000;
}

static bool find_best_uac1_alt(struct usbh_hubport *hport, uint8_t intf, uac_alt_cand_t *out)
{
    memset(out, 0, sizeof(*out));
    const uint8_t *raw = hport->raw_config_desc;
    if (!raw) return false;
    uint16_t total = (uint16_t)(raw[2] | ((uint16_t)raw[3] << 8));
    uint16_t pos = 0;

    int cur_intf = -1, cur_alt = -1;
    uint8_t cur_ch = 0, cur_bits = 0;
    uint32_t cur_rate = 0;
    int best_score = -1;
    int best_alt_matched = -1;

    while (pos + 2 <= total) {
        uint8_t dlen = raw[pos];
        uint8_t dtype = raw[pos + 1];
        if (dlen < 2 || pos + dlen > total) break;

        if (dtype == USB_DESCRIPTOR_TYPE_INTERFACE && dlen >= 9) {
            cur_intf = raw[pos + 2];
            cur_alt  = raw[pos + 3];
            cur_ch = 0; cur_bits = 0; cur_rate = 0;
        } else if (cur_intf == intf && cur_alt > 0) {
            if (dtype == UAC_CS_INTERFACE && dlen >= 8 && raw[pos + 2] == UAC_AS_FORMAT_TYPE && raw[pos + 3] == 0x01) {
                cur_ch   = raw[pos + 4];
                cur_bits = raw[pos + 6];
                cur_rate = pick_best_rate(raw + pos, dlen);
            } else if (dtype == 0x25 /* CS_ENDPOINT */ && dlen >= 4) {
                if (cur_alt == best_alt_matched && (raw[pos + 3] & 0x01)) {
                    out->has_freq_ctl = true;
                }
            } else if (dtype == USB_DESCRIPTOR_TYPE_ENDPOINT && dlen >= 7) {
                uint8_t ep_addr = raw[pos + 2];
                uint8_t ep_attr = raw[pos + 3];
                if ((ep_attr & 0x03) == 0x01 && cur_bits == 16) {
                    struct usb_endpoint_descriptor epd;
                    memcpy(&epd, raw + pos, sizeof(epd));
                    int score = 0;
                    if (cur_rate == 16000) score += 100;
                    else if (cur_rate == 48000) score += 70;
                    else if (cur_rate == 32000) score += 60;
                    else score += 30;
                    if (cur_ch == 1) score += 20;
                    else if (cur_ch == 2) score += 10;
                    if (score > best_score) {
                        best_score        = score;
                        best_alt_matched  = cur_alt;
                        out->alt          = (uint8_t)cur_alt;
                        out->ch           = cur_ch;
                        out->bits         = cur_bits;
                        out->best_rate    = cur_rate;
                        out->is_in        = (ep_addr & 0x80) != 0;
                        out->has_freq_ctl = false;
                        out->mps          = USB_GET_MAXPACKETSIZE(epd.wMaxPacketSize);
                        out->ep_desc      = epd;
                    }
                }
            }
        }
        pos += dlen;
    }
    return best_score >= 0;
}

static int uac_set_interface_and_rate(uac_stream_t *st, uint8_t alt)
{
    if (!st->hport || !st->hport->setup) return -1;
    struct usb_setup_packet *setup = st->hport->setup;
    setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_STANDARD | USB_REQUEST_RECIPIENT_INTERFACE;
    setup->bRequest      = USB_REQUEST_SET_INTERFACE;
    setup->wValue        = alt;
    setup->wIndex        = st->intf;
    setup->wLength       = 0;
    int ret = usbh_control_transfer(st->hport, setup, NULL);
    if (ret < 0) return ret;

    if (alt > 0 && st->has_freq_ctl && st->ep) {
        uint8_t *fbuf = heap_caps_calloc(1, 32, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (fbuf) {
            fbuf[0] = (uint8_t)(st->rate & 0xFF);
            fbuf[1] = (uint8_t)((st->rate >> 8) & 0xFF);
            fbuf[2] = (uint8_t)((st->rate >> 16) & 0xFF);
            setup->bmRequestType = USB_REQUEST_DIR_OUT | USB_REQUEST_CLASS | USB_REQUEST_RECIPIENT_ENDPOINT;
            setup->bRequest      = UAC_SET_CUR;
            setup->wValue        = (UAC_EP_SAMPLING_FREQ_CTL << 8);
            setup->wIndex        = st->ep->bEndpointAddress;
            setup->wLength       = 3;
            (void)usbh_control_transfer(st->hport, setup, fbuf);
            free(fbuf);
        }
    }
    return 0;
}

/* ---- Callback ISO IN (RX desde IC-7300 PCM2901) ---- */
static void uac_rx_iso_cb(void *arg, int nbytes)
{
    (void)nbytes;
    uac_stream_t *st = (uac_stream_t *)arg;
    if (!st || st->closing || !st->active || !st->urb) return;

    struct usbh_urb *urb = st->urb;
    uint8_t decim = (st->rate >= 44000) ? 3 : ((st->rate >= 30000) ? 2 : 1);
    uint8_t ch = st->ch ? st->ch : 1;

    for (uint32_t p = 0; p < urb->num_of_iso_packets; p++) {
        uint32_t alen = urb->iso_packet[p].actual_length;
        if (urb->iso_packet[p].errorcode == 0 && alen >= (uint32_t)(ch * 2)) {
            const int16_t *pcm = (const int16_t *)urb->iso_packet[p].transfer_buffer;
            uint32_t frames = alen / (ch * 2);
            for (uint32_t i = 0; i < frames; i++) {
                int32_t mono = (ch == 2) ? (((int32_t)pcm[i * 2] + (int32_t)pcm[i * 2 + 1]) >> 1)
                                         : (int32_t)pcm[i];
                if (decim == 1) {
                    rx_ring_push((int16_t)mono);
                } else {
                    s_decim_acc += mono;
                    if (++s_decim_cnt >= decim) {
                        rx_ring_push((int16_t)(s_decim_acc / decim));
                        s_decim_acc = 0;
                        s_decim_cnt = 0;
                    }
                }
            }
        }
        urb->iso_packet[p].actual_length = 0;
        urb->iso_packet[p].errorcode = 0;
    }

    if (!st->closing && st->active) {
        (void)usbh_submit_urb(urb);
    }
}

/* ---- Callback ISO OUT (TX hacia IC-7300 PCM2901 — silencio salvo PTT+Armado+Watchdog OK) ---- */
static void uac_tx_fill_urb(uac_stream_t *st)
{
    struct usbh_urb *urb = st->urb;
    uint8_t interp = (st->rate >= 44000) ? 3 : ((st->rate >= 30000) ? 2 : 1);
    uint8_t ch = st->ch ? st->ch : 1;
    uint32_t frames_per_ms = st->rate / 1000;
    uint32_t bytes_per_ms = frames_per_ms * ch * 2;
    if (bytes_per_ms > st->mps) bytes_per_ms = st->mps;

    bool allow_audio = s_st.tx_armed && s_st.ptt_active && !s_st.watchdog_tripped;
    int16_t peak = 0;

    for (uint32_t p = 0; p < urb->num_of_iso_packets; p++) {
        int16_t *dst = (int16_t *)urb->iso_packet[p].transfer_buffer;
        urb->iso_packet[p].transfer_buffer_length = bytes_per_ms;
        urb->iso_packet[p].actual_length = 0;
        urb->iso_packet[p].errorcode = 0;

        if (!allow_audio) {
            memset(dst, 0, bytes_per_ms);
            continue;
        }
        uint32_t nfrm = bytes_per_ms / (ch * 2);
        for (uint32_t i = 0; i < nfrm; i++) {
            int16_t out_s = 0;
            if (interp == 1) {
                if (tx_ring_avail() > 0) out_s = tx_ring_pop();
                else s_st.tx_underruns++;
            } else {
                if (s_interp_pos == 0) {
                    s_tx_prev_samp = s_tx_curr_samp;
                    if (tx_ring_avail() > 0) s_tx_curr_samp = tx_ring_pop();
                    else { s_tx_curr_samp = 0; s_st.tx_underruns++; }
                }
                int32_t diff = (int32_t)s_tx_curr_samp - (int32_t)s_tx_prev_samp;
                out_s = (int16_t)(s_tx_prev_samp + (diff * (int32_t)s_interp_pos) / (int32_t)interp);
                if (++s_interp_pos >= interp) s_interp_pos = 0;
            }
            int16_t a = out_s < 0 ? (int16_t)(-out_s) : out_s;
            if (a > peak) peak = a;
            if (ch == 2) { dst[i * 2] = out_s; dst[i * 2 + 1] = out_s; }
            else dst[i] = out_s;
        }
    }
    s_st.tx_peak = peak;
}

static void uac_tx_iso_cb(void *arg, int nbytes)
{
    (void)nbytes;
    uac_stream_t *st = (uac_stream_t *)arg;
    if (!st || st->closing || !st->active || !st->urb) return;
    uac_tx_fill_urb(st);
    if (!st->closing && st->active) {
        (void)usbh_submit_urb(st->urb);
    }
}

static bool uac_start_stream(uac_stream_t *st, bool is_rx)
{
    if (!st->hport || !st->ep || st->active) return false;
    if (uac_set_interface_and_rate(st, st->alt) < 0) {
        ESP_LOGW(TAG, "SET_INTERFACE fallo intf=%u alt=%u", st->intf, st->alt);
        return false;
    }

    size_t urb_sz = sizeof(struct usbh_urb) + ISO_PKTS_PER_URB * sizeof(struct usbh_iso_frame_packet);
    st->urb = heap_caps_calloc(1, urb_sz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint32_t pkt_stride = (st->mps + 3u) & ~3u;
    st->dma_buf = heap_caps_calloc(1, pkt_stride * ISO_PKTS_PER_URB, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!st->urb || !st->dma_buf) {
        free(st->urb); st->urb = NULL;
        free(st->dma_buf); st->dma_buf = NULL;
        return false;
    }

    st->urb->hport = st->hport;
    st->urb->ep    = st->ep;
    st->urb->transfer_buffer = st->dma_buf;
    st->urb->transfer_buffer_length = pkt_stride * ISO_PKTS_PER_URB;
    st->urb->num_of_iso_packets = ISO_PKTS_PER_URB;
    st->urb->timeout  = 0;
    st->urb->interval = USBH_GET_URB_INTERVAL(st->ep->bInterval, st->hport->speed);
    st->urb->complete = is_rx ? uac_rx_iso_cb : uac_tx_iso_cb;
    st->urb->arg      = st;

    for (uint32_t p = 0; p < ISO_PKTS_PER_URB; p++) {
        st->urb->iso_packet[p].transfer_buffer = st->dma_buf + p * pkt_stride;
        st->urb->iso_packet[p].transfer_buffer_length = st->mps;
    }

    st->closing = false;
    st->active  = true;
    if (!is_rx) uac_tx_fill_urb(st);

    int rc = usbh_submit_urb(st->urb);
    if (rc < 0) {
        ESP_LOGW(TAG, "usbh_submit_urb(%s) fallo rc=%d", is_rx ? "RX" : "TX", rc);
        st->active = false;
        free(st->urb); st->urb = NULL;
        free(st->dma_buf); st->dma_buf = NULL;
        return false;
    }
    ESP_LOGI(TAG, "Audio USB %s activo: intf=%u alt=%u ep=0x%02X %lu Hz %uch MPS=%u",
             is_rx ? "RX" : "TX", st->intf, st->alt, st->ep->bEndpointAddress,
             (unsigned long)st->rate, st->ch, st->mps);
    return true;
}

static void uac_stop_stream(uac_stream_t *st)
{
    if (!st) return;
    st->closing = true;
    st->active  = false;
    if (st->urb) {
        (void)usbh_kill_urb(st->urb);
        vTaskDelay(pdMS_TO_TICKS(15));
        free(st->urb);
        st->urb = NULL;
    }
    if (st->dma_buf) {
        free(st->dma_buf);
        st->dma_buf = NULL;
    }
    st->hport = NULL;
    st->ep    = NULL;
}

static void lince_uac_attach_stream_intf(struct usbh_hubport *hport, uint8_t intf)
{
    uac_alt_cand_t cand;
    if (!find_best_uac1_alt(hport, intf, &cand)) return;

    s_st.vid = hport->device_desc.idVendor;
    s_st.pid = hport->device_desc.idProduct;

    uac_stream_t *slot = cand.is_in ? &s_rx : &s_tx;
    if (slot->active && slot->hport == hport && slot->intf == intf) return;
    if (slot->active) uac_stop_stream(slot);

    slot->hport        = hport;
    slot->intf         = intf;
    slot->alt          = cand.alt;
    slot->ep_desc      = cand.ep_desc;
    slot->ep           = &slot->ep_desc;
    slot->mps          = cand.mps;
    slot->rate         = cand.best_rate;
    slot->ch           = cand.ch;
    slot->has_freq_ctl = cand.has_freq_ctl;

    if (cand.is_in) {
        s_st.rx_connected = true;
        s_st.rx_hw_rate   = cand.best_rate;
        s_st.rx_hw_ch     = cand.ch;
        s_st.rx_streaming = uac_start_stream(slot, true);
    } else {
        s_st.tx_connected = true;
        s_st.tx_hw_rate   = cand.best_rate;
        s_st.tx_hw_ch     = cand.ch;
        s_st.tx_streaming = uac_start_stream(slot, false);
    }
}

/* ---- CherryUSB Class Driver para Audio Streaming (0x01 / 0x02) ---- */
static int lince_uac_as_connect(struct usbh_hubport *hport, uint8_t intf)
{
    lince_uac_attach_stream_intf(hport, intf);
    return 0;
}

static int lince_uac_as_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    (void)hport; (void)intf;
    return 0;
}

static int lince_uac_ac_connect(struct usbh_hubport *hport, uint8_t intf)
{
    const uint8_t *raw = hport->raw_config_desc;
    uint16_t total = raw ? (uint16_t)(raw[2] | ((uint16_t)raw[3] << 8)) : 0;
    ESP_LOGI(TAG, "UAC1 Audio Control conectado VID=0x%04X PID=0x%04X intf=%u total=%u",
             hport->device_desc.idVendor, hport->device_desc.idProduct, intf, total);
    /* Descubrir TODAS las interfaces AudioStreaming (RX + TX) directamente en raw_config_desc */
    uint32_t seen_mask = 0;
    uint16_t pos = 0;
    while (raw && pos + 2 <= total) {
        uint8_t dlen = raw[pos];
        uint8_t dtype = raw[pos + 1];
        if (dlen < 2 || pos + dlen > total) break;
        if (dtype == USB_DESCRIPTOR_TYPE_INTERFACE && dlen >= 9) {
            uint8_t inum = raw[pos + 2];
            uint8_t icls = raw[pos + 5];
            uint8_t isub = raw[pos + 6];
            if (icls == USB_CLASS_AUDIO && isub == USB_SUBCLASS_AUDIOSTREAM && inum < 32 && !(seen_mask & (1u << inum))) {
                seen_mask |= (1u << inum);
                lince_uac_attach_stream_intf(hport, inum);
            }
        }
        pos += dlen;
    }
    /* Fallback hardware exacto para TI/Burr-Brown PCM2901/2906 (IC-7300: 08BB:2901)
     * si CherryUSB DWC2 truncó raw_config_desc antes de la interfaz 2 (Audio Streaming IN). */
    if (!s_st.rx_connected && hport->device_desc.idVendor == 0x08BB &&
        (hport->device_desc.idProduct == 0x2901 || hport->device_desc.idProduct == 0x2906)) {
        ESP_LOGI(TAG, "PCM2901 (pos=%u/%u): abriendo interfaz 2 RX ISO IN EP 0x84 (alt=1 48kHz 2ch)", pos, total);
        s_rx.hport = hport;
        s_rx.intf  = 2;
        s_rx.alt   = 1;
        memset(&s_rx.ep_desc, 0, sizeof(s_rx.ep_desc));
        s_rx.ep_desc.bLength          = 7;
        s_rx.ep_desc.bDescriptorType  = USB_DESCRIPTOR_TYPE_ENDPOINT;
        s_rx.ep_desc.bEndpointAddress = 0x84;
        s_rx.ep_desc.bmAttributes     = 0x05; /* Isochronous Async */
        s_rx.ep_desc.wMaxPacketSize   = 196;
        s_rx.ep_desc.bInterval        = 1;
        s_rx.ep           = &s_rx.ep_desc;
        s_rx.mps          = 196;
        s_rx.rate         = 48000;
        s_rx.ch           = 2;
        s_rx.has_freq_ctl = false;
        s_st.rx_connected = true;
        s_st.rx_hw_rate   = 48000;
        s_st.rx_hw_ch     = 2;
        s_st.rx_streaming = uac_start_stream(&s_rx, true);
    }
    return 0;
}

static int lince_uac_ac_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    (void)intf;
    if (s_rx.hport == hport) {
        uac_stop_stream(&s_rx);
        s_st.rx_connected = false;
        s_st.rx_streaming = false;
    }
    if (s_tx.hport == hport) {
        if (s_st.ptt_active) (void)link_audio_set_ptt(false);
        uac_stop_stream(&s_tx);
        s_st.tx_connected = false;
        s_st.tx_streaming = false;
    }
    return 0;
}

static const struct usbh_class_driver s_uac_ac_drv = {
    .driver_name = "lince_uac_ac",
    .connect     = lince_uac_ac_connect,
    .disconnect  = lince_uac_ac_disconnect,
};

static const struct usbh_class_driver s_uac_as_drv = {
    .driver_name = "lince_uac_as",
    .connect     = lince_uac_as_connect,
    .disconnect  = lince_uac_as_disconnect,
};

CLASS_INFO_DEFINE const struct usbh_class_info lince_uac_ac_class_info = {
    .match_flags        = USB_CLASS_MATCH_INTF_CLASS | USB_CLASS_MATCH_INTF_SUBCLASS,
    .bInterfaceClass    = USB_CLASS_AUDIO,
    .bInterfaceSubClass = USB_SUBCLASS_AUDIOCONTROL,
    .bInterfaceProtocol = 0x00,
    .id_table           = NULL,
    .class_driver       = &s_uac_ac_drv,
};

CLASS_INFO_DEFINE const struct usbh_class_info lince_uac_as_class_info = {
    .match_flags        = USB_CLASS_MATCH_INTF_CLASS | USB_CLASS_MATCH_INTF_SUBCLASS,
    .bInterfaceClass    = USB_CLASS_AUDIO,
    .bInterfaceSubClass = USB_SUBCLASS_AUDIOSTREAM,
    .bInterfaceProtocol = 0x00,
    .id_table           = NULL,
    .class_driver       = &s_uac_as_drv,
};

/* ---- Tarea Core 1: Empaquetador 20 ms -> WebSocket + Watchdog 1.5s / TOT ---- */
static void audio_pump_task(void *arg)
{
    (void)arg;
    uint8_t *pkt = heap_caps_calloc(1, LINK_AUDIO_PKT_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

    for (;;) {
        /* 1. Watchdog 1.5 s y TOT de seguridad TX */
        if (s_st.ptt_active) {
            int64_t now = esp_timer_get_time();
            bool wd_expired  = !s_ptt_remote && (s_tx_last_pkt_us > 0) && ((now - s_tx_last_pkt_us) > 1500000LL);
            bool tot_expired = (s_ptt_start_us > 0) && ((now - s_ptt_start_us) > (int64_t)s_st.tot_sec * 1000000LL);
            if (wd_expired || tot_expired) {
                s_st.watchdog_tripped = true;
                ESP_LOGW(TAG, "SEGURIDAD RF: %s disparado -> PTT OFF inmediato!",
                         wd_expired ? "Watchdog 1.5s" : "TOT");
                (void)link_audio_set_ptt(false);
            }
        }

        /* 2. Drenar tramas RX de 320 muestras (20 ms @ 16 kHz) */
        if (rx_ring_avail() >= LINK_AUDIO_FRAME_SAMPS) {
            int16_t *pcm = (int16_t *)(pkt + LINK_AUDIO_HDR_BYTES);
            int16_t peak = 0;
            for (int i = 0; i < LINK_AUDIO_FRAME_SAMPS; i++) {
                int16_t s = rx_ring_pop();
                pcm[i] = s;
                int16_t a = s < 0 ? (int16_t)(-s) : s;
                if (a > peak) peak = a;
            }
            s_st.rx_peak = peak;
            s_st.rx_frames++;

            if (s_rx_cb && s_rx_clients > 0) {
                uint16_t seq = s_rx_seq++;
                uint16_t rate = LINK_AUDIO_NET_RATE;
                uint16_t flags = (s_st.tx_armed ? 1u : 0u) |
                                 (s_st.ptt_active ? 2u : 0u) |
                                 (s_st.watchdog_tripped ? 4u : 0u);
                pkt[0] = 'A'; pkt[1] = 'U'; pkt[2] = 'D'; pkt[3] = 1;
                memcpy(pkt + 4,  &seq,   2);
                memcpy(pkt + 6,  &rate,  2);
                memcpy(pkt + 8,  &peak,  2);
                memcpy(pkt + 10, &flags, 2);
                s_rx_cb(pkt, LINK_AUDIO_PKT_BYTES);
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
}

static void ptt_release_task(void *arg);

esp_err_t link_audio_init(void)
{
    if (!s_rx_ring) s_rx_ring = heap_caps_calloc(RX_RING_SAMPLES, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_tx_ring) s_tx_ring = heap_caps_calloc(TX_RING_SAMPLES, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_rx_ring || !s_tx_ring) return ESP_ERR_NO_MEM;

    s_ptt_mux = xSemaphoreCreateMutex();
    if (!s_ptt_mux || xTaskCreatePinnedToCore(ptt_release_task, "ptt_off", 4096, NULL, 8, &s_ptt_task, 0) != pdPASS) return ESP_ERR_NO_MEM;
    xTaskCreatePinnedToCore(audio_pump_task, "audio_pump", 4096, NULL, 7, NULL, 1);
    ESP_LOGI(TAG, "Driver UAC1 PCM2901 inicializado (16 kHz PCM16, Watchdog 1.5s, TX desarmado)");
    return ESP_OK;
}

void link_audio_register_rx_cb(link_audio_rx_cb_t cb) { s_rx_cb = cb; }
void link_audio_set_rx_clients(int count) { s_rx_clients = count; }

void link_audio_push_tx_pcm(const int16_t *samples, size_t count)
{
    if (!s_tx_ring || !samples || count == 0) return;
    s_tx_last_pkt_us = esp_timer_get_time();
    s_st.tx_frames++;
    if (!s_st.tx_armed || !s_st.ptt_active) return;
    for (size_t i = 0; i < count; i++) {
        uint32_t wr = s_tx_wr;
        uint32_t next = (wr + 1) & (TX_RING_SAMPLES - 1);
        if (next == s_tx_rd) {
            s_tx_rd = (s_tx_rd + 1) & (TX_RING_SAMPLES - 1);
        }
        s_tx_ring[wr] = samples[i];
        s_tx_wr = next;
    }
}

void link_audio_set_tx_armed(bool armed, uint16_t tot_sec)
{
    if (tot_sec >= 15 && tot_sec <= 300) s_st.tot_sec = tot_sec;
    s_st.tx_armed = armed;
    if (!armed && s_st.ptt_active) (void)link_audio_set_ptt(false);
    s_st.watchdog_tripped = false;
    ESP_LOGW(TAG, "TX Interlock: %s (TOT=%us)", armed ? "ARMADO (CARGA FANTASMA)" : "BLOQUEADO SOLO RX", s_st.tot_sec);
}

bool link_audio_is_tx_armed(void) { return s_st.tx_armed; }
bool link_audio_is_ptt_active(void) { return s_st.ptt_active || (s_release.pending && !s_release_boot); }

/* Suelta el PTT y no para hasta que la radio lo confirma. Antes, con el bus ocupado, la orden se perdía
 * y además se daba por hecha: la radio podía quedarse transmitiendo. */
static void ptt_release_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t wait = s_release.pending ? txg_release_step((txg_release_t *)&s_release, link_civ_ptt_off_now, link_civ_ptt_off_confirm) : 0;
        if (wait && !s_release_boot && s_release.tries % 25 == 0) ESP_LOGE(TAG, "PTT OFF sin confirmar por la radio; se sigue repitiendo");
        ulTaskNotifyTake(pdTRUE, wait ? pdMS_TO_TICKS(wait) : portMAX_DELAY);
    }
}

/* PTT de un programa (Hamlib). No se le exige audio de la web: lo sueltan el programa, el límite de tiempo o perder la conexión. */
esp_err_t link_audio_set_ptt_remote(bool on)
{
    if (!on && !s_ptt_remote && s_st.ptt_active) return ESP_OK;      /* está hablando la web: no se lo quita */
    esp_err_t e = link_audio_set_ptt(on);
    if (on && e == ESP_OK) s_ptt_remote = true;
    return e;
}
bool link_audio_ptt_is_remote(void) { return s_ptt_remote && s_st.ptt_active; }

esp_err_t link_audio_set_ptt(bool on)
{
    s_ptt_remote = false;
    if (!s_ptt_mux || !s_ptt_task) return ESP_ERR_INVALID_STATE;
    esp_err_t res = ESP_FAIL;
    xSemaphoreTake(s_ptt_mux, portMAX_DELAY);
    if (on) {
        if (!s_st.tx_armed || s_release.pending) {
            res = ESP_ERR_INVALID_STATE;
        } else if (link_bus_lock(250)) {
            s_st.watchdog_tripped = false;
            s_tx_last_pkt_us = esp_timer_get_time();
            s_ptt_start_us   = s_tx_last_pkt_us;
            s_tx_rd = s_tx_wr;                       /* tirar el audio viejo antes de abrir PTT */
            bool ok = (link_civ_set_ptt_armed(true) > 0);
            link_bus_unlock();
            s_st.ptt_active = ok;
            if (ok) res = ESP_OK;
            else { s_release_boot = false; s_release.sent = s_release.tries = 0; s_release.pending = true; xTaskNotifyGive(s_ptt_task); }   /* pudo salir a medias */
        }
    } else {
        s_st.ptt_active = false;                     /* el audio calla ya */
        s_tx_rd = s_tx_wr;
        s_release_boot = false;
        s_release.sent = s_release.tries = 0;
        s_release.pending = true;
        xTaskNotifyGive(s_ptt_task);
        for (int i = 0; i < 40 && s_release.pending && !s_release.sent; i++) vTaskDelay(pdMS_TO_TICKS(10));
        res = (s_release.sent || !s_release.pending) ? ESP_OK : ESP_FAIL;   /* si falla, la tarea sigue intentándolo */
    }
    xSemaphoreGive(s_ptt_mux);
    return res;
}

void link_audio_get_status(link_audio_status_t *out)
{
    if (out) { *out = s_st; out->ptt_releasing = s_release.pending && !s_release_boot; }
}
