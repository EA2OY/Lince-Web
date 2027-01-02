/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) â€” Puente de Internet LINCE-BUS (0x50..0x56) en Core 0 + PSRAM.
 *
 * Seguridad y robustez:
 *  - Verifica periÃ³dicamente salida real a Internet (TCP 1.1.1.1:53 / DNS) cuando hay WiFi.
 *  - Si no hay WiFi o no hay salida a Internet, responde inmediatamente LB_ST_NOENT (0x01).
 *  - Descargas HTTP/HTTPS en PSRAM (hasta 64 KB) en tarea asÃ­ncrona para no bloquear CI-V ni 0x27.
 *  - Modo Reader (method=2): convierte HTML a texto limpio ASCII/UTF-8 para el mini-navegador 480x272.
 *  - Hasta 2 sockets TCP/Telnet no bloqueantes simultÃ¡neos (Cluster, RBN, servicios de texto).
 */
#include "link_net.h"
#include "link_wifi.h"
#include "link_eth.h"
#include "link_sdr_bus.h"
#include "link_remote.h"
#include "link_audio.h"
#include "link_hid.h"
#include "link_web.h"
#include "link_transport.h"
#include "lincebus_client.h"
#include "esp_system.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <time.h>
#include <sys/time.h>
#include <errno.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"

#include "lwip/sockets.h"
#include "lwip/netdb.h"

static const char *TAG = "LINK_NET";

#define NET_HTTP_MAX_BODY   (64 * 1024)
#define NET_TCP_MAX_SOCKS   2
#define NET_TCP_RX_BUF      4096

static link_net_status_t s_st = { .enabled = true };
static SemaphoreHandle_t s_net_mux = NULL;

/* Estado de peticiÃ³n HTTP/HTTPS asÃ­ncrona (en PSRAM) */
static char     s_http_url[384] = {0};
static uint8_t  s_http_req_id   = 0;
static uint8_t  s_http_method   = 0; /* 0=GET, 1=POST, 2=GET_READER */
static volatile bool s_http_busy  = false;
static volatile bool s_http_ready = false;
static volatile bool s_http_err   = false;
static int      s_http_status   = 0;
static uint8_t *s_http_body     = NULL;
static uint32_t s_http_len      = 0;

/* Sockets TCP/Telnet para apps LINCE */
typedef struct {
    int      fd;
    bool     open;
    uint8_t *rx_buf;
    uint32_t rx_head;
    uint32_t rx_tail;
} net_tcp_slot_t;

static net_tcp_slot_t s_tcp[NET_TCP_MAX_SOCKS];

/* ---- Conversor HTML -> Texto limpio (Reader) para pantalla 480x272 ---- */
static uint32_t html_to_reader_text(const uint8_t *in, uint32_t in_len, uint8_t *out, uint32_t out_cap)
{
    uint32_t o = 0;
    bool in_tag = false, skip_block = false, last_sp = true;
    char tag_name[16];
    int tag_pos = 0;

    for (uint32_t i = 0; i < in_len && o + 2 < out_cap; i++) {
        char c = (char)in[i];
        if (!in_tag) {
            if (c == '<') {
                in_tag = true;
                tag_pos = 0;
                tag_name[0] = '\0';
                continue;
            }
            if (skip_block) continue;
            if (c == '&') {
                if (i + 3 < in_len && strncasecmp((const char *)in + i, "&lt;", 4) == 0) { out[o++] = '<'; i += 3; last_sp = false; continue; }
                if (i + 3 < in_len && strncasecmp((const char *)in + i, "&gt;", 4) == 0) { out[o++] = '>'; i += 3; last_sp = false; continue; }
                if (i + 4 < in_len && strncasecmp((const char *)in + i, "&amp;", 5) == 0) { out[o++] = '&'; i += 4; last_sp = false; continue; }
                if (i + 5 < in_len && strncasecmp((const char *)in + i, "&nbsp;", 6) == 0) { if (!last_sp) { out[o++] = ' '; last_sp = true; } i += 5; continue; }
            }
            if (c == '\r' || c == '\n' || c == '\t' || c == ' ') {
                if (!last_sp && o > 0) { out[o++] = ' '; last_sp = true; }
            } else if ((unsigned char)c >= 0x20) {
                out[o++] = (uint8_t)c;
                last_sp = false;
            }
        } else {
            if (c == '>') {
                in_tag = false;
                tag_name[tag_pos] = '\0';
                if (strcasecmp(tag_name, "script") == 0 || strcasecmp(tag_name, "style") == 0) skip_block = true;
                else if (strcasecmp(tag_name, "/script") == 0 || strcasecmp(tag_name, "/style") == 0) skip_block = false;
                else if (!skip_block && (strcasecmp(tag_name, "p") == 0 || strcasecmp(tag_name, "br") == 0 ||
                         strcasecmp(tag_name, "div") == 0 || strcasecmp(tag_name, "li") == 0 ||
                         strcasecmp(tag_name, "tr") == 0 || tag_name[0] == 'h' || tag_name[0] == 'H')) {
                    if (o > 0 && out[o - 1] != '\n') { out[o++] = '\n'; last_sp = true; }
                }
            } else if (tag_pos < (int)sizeof(tag_name) - 1 && !isspace((unsigned char)c)) {
                tag_name[tag_pos++] = c;
            }
        }
    }
    out[o] = '\0';
    return o;
}

/* ---- Descarga HTTP/HTTPS con esp_http_client + bundle TLS ---- */
typedef struct {
    uint8_t *buf;
    uint32_t cap;
    uint32_t len;
} http_acc_t;

static esp_err_t http_ev_cb(esp_http_client_event_t *evt)
{
    http_acc_t *a = (http_acc_t *)evt->user_data;
    if (evt->event_id == HTTP_EVENT_ON_DATA && a && evt->data && evt->data_len > 0) {
        uint32_t avail = (a->len < a->cap) ? (a->cap - a->len) : 0;
        uint32_t cp = ((uint32_t)evt->data_len < avail) ? (uint32_t)evt->data_len : avail;
        if (cp > 0) {
            memcpy(a->buf + a->len, evt->data, cp);
            a->len += cp;
        }
    }
    return ESP_OK;
}

int link_net_http_fetch_sync(const char *url, bool reader_mode, char *out_buf, size_t out_cap, int *out_http_status)
{
    if (!url || !url[0] || !out_buf || out_cap < 16) return -1;
    if (!s_st.internet_ok) return -2;

    uint8_t *raw = heap_caps_calloc(1, NET_HTTP_MAX_BODY + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!raw) return -3;

    http_acc_t acc = { .buf = raw, .cap = NET_HTTP_MAX_BODY, .len = 0 };
    esp_http_client_config_t cfg = {
        .url               = url,
        .timeout_ms        = 6000,
        .event_handler     = http_ev_cb,
        .user_data         = &acc,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .buffer_size       = 2048,
        .buffer_size_tx    = 1024,
        .max_redirection_count = 3,
    };

    esp_http_client_handle_t cli = esp_http_client_init(&cfg);
    if (!cli) { free(raw); return -4; }

    esp_http_client_set_header(cli, "User-Agent", "LINCE-7300/1.0 (ESP32-S3)");
    esp_err_t err = esp_http_client_perform(cli);
    int st = esp_http_client_get_status_code(cli);
    esp_http_client_cleanup(cli);

    if (out_http_status) *out_http_status = st;
    if (err != ESP_OK) {
        free(raw);
        return -5;
    }

    uint32_t final_len = 0;
    if (reader_mode) {
        final_len = html_to_reader_text(raw, acc.len, (uint8_t *)out_buf, (uint32_t)(out_cap - 1));
    } else {
        final_len = (acc.len < out_cap - 1) ? acc.len : (uint32_t)(out_cap - 1);
        memcpy(out_buf, raw, final_len);
        out_buf[final_len] = '\0';
    }
    free(raw);
    s_st.http_reqs++;
    if (st >= 200 && st < 400) s_st.http_ok++;
    s_st.rx_bytes += final_len;
    return (int)final_len;
}

static void net_http_worker_task(void *arg)
{
    (void)arg;
    char url_cp[384];
    uint8_t method;
    xSemaphoreTake(s_net_mux, portMAX_DELAY);
    strncpy(url_cp, s_http_url, sizeof(url_cp) - 1);
    url_cp[sizeof(url_cp) - 1] = '\0';
    method = s_http_method;
    xSemaphoreGive(s_net_mux);

    int hst = 0;
    int n = link_net_http_fetch_sync(url_cp, method == 2, (char *)s_http_body, NET_HTTP_MAX_BODY, &hst);
    xSemaphoreTake(s_net_mux, portMAX_DELAY);
    s_http_status = hst;
    if (n >= 0) {
        s_http_len   = (uint32_t)n;
        s_http_ready = true;
        s_http_err   = false;
    } else {
        s_http_len   = 0;
        s_http_ready = false;
        s_http_err   = true;
    }
    s_http_busy = false;
    xSemaphoreGive(s_net_mux);
    vTaskDeleteWithCaps(NULL);
}
/* Con s_net_mux cogido. La pila, en PSRAM: con el SDR en marcha no quedaban 6 KB seguidos de la interna, la tarea no nacia y "ocupado" se quedaba puesto para siempre */
static void http_lanza(void)
{
    s_http_busy = true;
    if (xTaskCreatePinnedToCoreWithCaps(net_http_worker_task, "net_http", 10240, NULL, 3, NULL, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS) return;
    s_http_busy = false; s_http_ready = false; s_http_err = true;
    ESP_LOGW(TAG, "No cabe la tarea que baja la pagina");
}
int link_net_prueba(const char *url, int *estado, int *ms)      /* consola: por el mismo camino que la radio */
{
    xSemaphoreTake(s_net_mux, portMAX_DELAY);
    if (s_http_busy) { xSemaphoreGive(s_net_mux); return -100; }
    strlcpy(s_http_url, url, sizeof s_http_url); s_http_method = 0; s_http_ready = s_http_err = false; http_lanza();
    xSemaphoreGive(s_net_mux);
    const int64_t t = esp_timer_get_time(); while (s_http_busy && esp_timer_get_time() - t < 20000000LL) vTaskDelay(pdMS_TO_TICKS(20));
    *ms = (int)((esp_timer_get_time() - t) / 1000); *estado = s_http_status;
    return s_http_busy ? -101 : s_http_ready ? (int)s_http_len : -1;
}

/* ---- Sonda periÃ³dica de salida real a Internet (TCP 1.1.1.1:53) ---- */
static bool probe_internet_once(void)
{
    link_wifi_status_t wst;
    link_wifi_get_status(&wst);
    if (!wst.connected) return false;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    struct sockaddr_in sa = {0};
    sa.sin_family = AF_INET;
    sa.sin_port   = htons(53);
    sa.sin_addr.s_addr = inet_addr("1.1.1.1");
    int rc = connect(fd, (struct sockaddr *)&sa, sizeof(sa));
    bool ok = false;
    if (rc == 0) {
        ok = true;
    } else if (errno == EINPROGRESS) {
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
        if (select(fd + 1, NULL, &wfds, NULL, &tv) > 0) {
            int so_err = 0; socklen_t sl = sizeof(so_err);
            getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &sl);
            ok = (so_err == 0);
        }
    }
    close(fd);
    return ok;
}

static void net_monitor_task(void *arg)
{
    (void)arg;
    uint32_t last_probe_s = 0;
    for (;;) {
        uint32_t now_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        uint32_t interval_s = s_st.internet_ok ? 45u : 3u;
        if (last_probe_s == 0 || (now_s - last_probe_s) >= interval_s) {
            bool ok = probe_internet_once();
            if (ok != s_st.internet_ok) {
                ESP_LOGI(TAG, "Puente Internet LINCE-BUS: %s", ok ? "ONLINE (salida real OK)" : "SIN INTERNET");
            }
            s_st.internet_ok = ok;
            last_probe_s = now_s;
        }
        /* Drenar sockets TCP abiertos a sus ring buffers PSRAM */
        uint8_t mask = 0;
        for (int i = 0; i < NET_TCP_MAX_SOCKS; i++) {
            if (!s_tcp[i].open || s_tcp[i].fd < 0) continue;
            mask |= (uint8_t)(1u << i);
            uint8_t tmp[256];
            int r = recv(s_tcp[i].fd, tmp, sizeof(tmp), MSG_DONTWAIT);
            if (r > 0) {
                s_st.rx_bytes += (uint32_t)r;
                xSemaphoreTake(s_net_mux, pdMS_TO_TICKS(20));
                for (int k = 0; k < r; k++) {
                    uint32_t next = (s_tcp[i].rx_head + 1) % NET_TCP_RX_BUF;
                    if (next == s_tcp[i].rx_tail) s_tcp[i].rx_tail = (s_tcp[i].rx_tail + 1) % NET_TCP_RX_BUF;
                    s_tcp[i].rx_buf[s_tcp[i].rx_head] = tmp[k];
                    s_tcp[i].rx_head = next;
                }
                xSemaphoreGive(s_net_mux);
            } else if (r == 0) {
                close(s_tcp[i].fd);
                s_tcp[i].fd = -1;
                s_tcp[i].open = false;
            }
        }
        s_st.tcp_active_mask = mask;
        vTaskDelay(pdMS_TO_TICKS(80));
    }
}

/* ---- Enviar respuesta LINCE-BUS (0xE8 -> 0x94) ---- */
static void send_net_reply(uint8_t ord, uint8_t seq, const uint8_t *pl, int pl_len)
{
    uint8_t frame[LB_TRAMA];
    link_config_t cfg;
    link_get_config(&cfg);
    int n = lb_hace(frame, cfg.radio_addr, ord, seq, pl, pl_len);
    if (n > 0) {
        (void)link_civ_send_raw(frame, n);
    }
}

/* ---- Decodificador de peticiones 0x94 -> 0xE8 cmd=0x7F ord=0x50..0x56 ---- */
bool link_net_handle_bus_frame(const uint8_t *f, int len)
{
    if (!f || len < 10 || f[0] != 0xFE || f[1] != 0xFE || f[len - 1] != 0xFD) return false;
    if (f[2] != LB_ADDR_ESP32 || f[4] != LB_CMD_BUS) return false;

    /* Des-escapar cuerpo 0xFB */
    uint8_t b[4 + LB_MAX_DATOS];
    int k = 0;
    for (int i = 5; i < len - 1; i++) {
        uint8_t v = f[i];
        if (v == LB_ESC) {
            if (++i >= len - 1 || f[i] > 4) return false;
            v = (uint8_t)(LB_ESC + f[i]);
        }
        if (k < (int)sizeof(b)) b[k++] = v;
    }
    if (k < 4 || lb_crc8(b, k) != 0) return false;
    uint8_t ord = b[0], seq = b[1], dlen = b[2];
    bool is_net = (ord >= LB_ORD_NET_STATUS && ord <= LB_ORD_NET_TCP_CLOSE);
    bool is_cfg = (ord >= LB_ORD_CFG_SUMMARY && ord <= LB_ORD_CFG_REMOTE_GET);
    bool is_sdr = (ord >= 0x70 && ord <= 0x7F);
    if ((!is_net && !is_cfg && !is_sdr) || 3 + dlen + 1 != k) return false;
    if (is_sdr) {
        s_st.bus_frames++;
        return link_sdr_bus_handle_frame(ord, seq, b + 3, dlen);
    }

    const uint8_t *d = b + 3;
    s_st.bus_frames++;
    uint8_t rsp[64];

    switch (ord) {
    case LB_ORD_NET_STATUS: {
        link_wifi_status_t wst;
        link_wifi_get_status(&wst);
        struct timeval tv; gettimeofday(&tv, NULL);
        bool ntp_ok = (tv.tv_sec > 1700000000LL);
        uint8_t fl = (wst.connected ? 0x01 : 0) |
                     (s_st.internet_ok ? 0x02 : 0) |
                     (ntp_ok ? 0x04 : 0) |
                     (s_http_ready ? 0x08 : 0) |
                     (s_st.tcp_active_mask ? 0x10 : 0);
        uint32_t ip4 = inet_addr(wst.ip);
        uint64_t ep_s = ntp_ok ? (uint64_t)tv.tv_sec : 0;
        int16_t tz = 0;
        rsp[0] = LB_ST_OK;
        rsp[1] = fl;
        rsp[2] = (uint8_t)(int8_t)wst.rssi;
        memcpy(rsp + 3, &ip4, 4);
        rsp[7] = ntp_ok ? 1 : 0;
        memcpy(rsp + 8, &ep_s, 8);
        memcpy(rsp + 16, &tz, 2);
        send_net_reply(ord, seq, rsp, 18);
        return true;
    }
    case LB_ORD_NET_HTTP_REQ: {
        if (!s_st.internet_ok) { rsp[0] = LB_ST_NOENT; send_net_reply(ord, seq, rsp, 1); return true; }
        if (dlen < 4) { rsp[0] = LB_ST_BAD; send_net_reply(ord, seq, rsp, 1); return true; }
        uint8_t req_id = d[0], method = d[1], cidx = d[3];
        bool is_last = (cidx & 0x80) != 0;
        uint8_t part = cidx & 0x7F;
        xSemaphoreTake(s_net_mux, portMAX_DELAY);
        if (part == 0) {
            s_http_url[0] = '\0';
            s_http_req_id = req_id;
            s_http_method = method;
            s_http_ready  = false;
            s_http_err    = false;
        }
        size_t cur_l = strlen(s_http_url);
        size_t add_l = (size_t)(dlen - 4);
        if (cur_l + add_l < sizeof(s_http_url) - 1) {
            memcpy(s_http_url + cur_l, d + 4, add_l);
            s_http_url[cur_l + add_l] = '\0';
        }
        if (is_last && !s_http_busy) {
            http_lanza();
        }
        xSemaphoreGive(s_net_mux);
        rsp[0] = is_last ? LB_ST_WAIT : LB_ST_OK;
        rsp[1] = req_id;
        send_net_reply(ord, seq, rsp, 2);
        return true;
    }
    case LB_ORD_NET_HTTP_READ: {
        if (dlen < 6) { rsp[0] = LB_ST_BAD; send_net_reply(ord, seq, rsp, 1); return true; }
        uint32_t off = 0; memcpy(&off, d + 1, 4);
        uint8_t maxl = d[5]; if (maxl > 56) maxl = 56;
        xSemaphoreTake(s_net_mux, portMAX_DELAY);
        if (s_http_busy) {
            rsp[0] = LB_ST_WAIT;
            send_net_reply(ord, seq, rsp, 1);
        } else if (s_http_err || !s_http_ready) {
            rsp[0] = LB_ST_ERR;
            send_net_reply(ord, seq, rsp, 1);
        } else if (off >= s_http_len) {
            uint16_t hst = (uint16_t)s_http_status;
            rsp[0] = LB_ST_EOF;
            memcpy(rsp + 1, &hst, 2);
            memcpy(rsp + 3, &s_http_len, 4);
            send_net_reply(ord, seq, rsp, 7);
        } else {
            uint16_t hst = (uint16_t)s_http_status;
            uint32_t rem = s_http_len - off;
            uint8_t cp = (rem < maxl) ? (uint8_t)rem : maxl;
            rsp[0] = LB_ST_OK;
            memcpy(rsp + 1, &hst, 2);
            memcpy(rsp + 3, &s_http_len, 4);
            memcpy(rsp + 7, s_http_body + off, cp);
            send_net_reply(ord, seq, rsp, 7 + cp);
        }
        xSemaphoreGive(s_net_mux);
        return true;
    }
    case LB_ORD_NET_TCP_OPEN: {
        if (!s_st.internet_ok) { rsp[0] = LB_ST_NOENT; send_net_reply(ord, seq, rsp, 1); return true; }
        if (dlen < 4 || d[0] >= NET_TCP_MAX_SOCKS) { rsp[0] = LB_ST_BAD; send_net_reply(ord, seq, rsp, 1); return true; }
        uint8_t sid = d[0];
        uint16_t port = 0; memcpy(&port, d + 1, 2);
        char host[64] = {0};
        size_t hlen = (size_t)(dlen - 3); if (hlen >= sizeof(host)) hlen = sizeof(host) - 1;
        memcpy(host, d + 3, hlen);
        if (s_tcp[sid].open && s_tcp[sid].fd >= 0) { close(s_tcp[sid].fd); s_tcp[sid].fd = -1; s_tcp[sid].open = false; }
        struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM }, *res = NULL;
        char pstr[8]; snprintf(pstr, sizeof(pstr), "%u", port);
        int fd = -1;
        if (getaddrinfo(host, pstr, &hints, &res) == 0 && res) {
            fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
            if (fd >= 0) {
                struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
                setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
                if (connect(fd, res->ai_addr, res->ai_addrlen) != 0) { close(fd); fd = -1; }
            }
            freeaddrinfo(res);
        }
        if (fd >= 0) {
            s_tcp[sid].fd = fd; s_tcp[sid].open = true; s_tcp[sid].rx_head = 0; s_tcp[sid].rx_tail = 0;
            s_st.tcp_opens++;
            rsp[0] = LB_ST_OK; rsp[1] = sid;
        } else {
            rsp[0] = LB_ST_ERR; rsp[1] = sid;
        }
        send_net_reply(ord, seq, rsp, 2);
        return true;
    }
    case LB_ORD_NET_TCP_SEND: {
        if (dlen < 2 || d[0] >= NET_TCP_MAX_SOCKS || !s_tcp[d[0]].open) { rsp[0] = LB_ST_ERR; send_net_reply(ord, seq, rsp, 1); return true; }
        int w = send(s_tcp[d[0]].fd, d + 1, dlen - 1, 0);
        if (w > 0) { s_st.tx_bytes += (uint32_t)w; rsp[0] = LB_ST_OK; rsp[1] = (uint8_t)w; }
        else { rsp[0] = LB_ST_ERR; rsp[1] = 0; }
        send_net_reply(ord, seq, rsp, 2);
        return true;
    }
    case LB_ORD_NET_TCP_RECV: {
        if (dlen < 2 || d[0] >= NET_TCP_MAX_SOCKS) { rsp[0] = LB_ST_BAD; send_net_reply(ord, seq, rsp, 1); return true; }
        uint8_t sid = d[0], maxl = d[1]; if (maxl > 56) maxl = 56;
        xSemaphoreTake(s_net_mux, portMAX_DELAY);
        uint32_t avail = (s_tcp[sid].rx_head - s_tcp[sid].rx_tail + NET_TCP_RX_BUF) % NET_TCP_RX_BUF;
        uint8_t cp = (avail < maxl) ? (uint8_t)avail : maxl;
        for (uint8_t i = 0; i < cp; i++) {
            rsp[3 + i] = s_tcp[sid].rx_buf[s_tcp[sid].rx_tail];
            s_tcp[sid].rx_tail = (s_tcp[sid].rx_tail + 1) % NET_TCP_RX_BUF;
        }
        uint16_t rem = (uint16_t)(avail - cp);
        bool open = s_tcp[sid].open;
        xSemaphoreGive(s_net_mux);
        rsp[0] = (cp == 0 && !open) ? LB_ST_EOF : LB_ST_OK;
        memcpy(rsp + 1, &rem, 2);
        send_net_reply(ord, seq, rsp, 3 + cp);
        return true;
    }
    case LB_ORD_NET_TCP_CLOSE: {
        if (dlen >= 1 && d[0] < NET_TCP_MAX_SOCKS && s_tcp[d[0]].open) {
            close(s_tcp[d[0]].fd);
            s_tcp[d[0]].fd = -1;
            s_tcp[d[0]].open = false;
        }
        rsp[0] = LB_ST_OK;
        send_net_reply(ord, seq, rsp, 1);
        return true;
    }
    case LB_ORD_CFG_SUMMARY: {
        link_wifi_status_t wst; link_wifi_get_status(&wst);
        link_eth_status_t  est; link_eth_get_status(&est);
        link_audio_status_t ast; link_audio_get_status(&ast);
        link_hid_status_t  hst; link_hid_get_status(&hst);
        uint8_t fl = (wst.connected ? 0x01 : 0) | (wst.ap_active ? 0x02 : 0) |
                     (est.link_up ? 0x04 : 0) | (s_st.internet_ok ? 0x08 : 0) |
                     (ast.rx_streaming ? 0x10 : 0) | (hst.enabled ? 0x20 : 0);
        uint32_t wip = wst.connected ? inet_addr(wst.ip) : 0;
        uint32_t eip = est.ip[0] ? inet_addr(est.ip) : 0;
        uint32_t aip = wst.ap_active ? inet_addr(wst.ap_ip) : 0;
        rsp[0] = LB_ST_OK;
        rsp[1] = (uint8_t)wst.mode;
        rsp[2] = fl;
        rsp[3] = (uint8_t)(int8_t)wst.rssi;
        rsp[4] = wst.saved_count;
        memcpy(rsp + 5, &wip, 4);
        memcpy(rsp + 9, &eip, 4);
        memcpy(rsp + 13, &aip, 4);
        rsp[17] = hst.mouse_sens;
        rsp[18] = (uint8_t)hst.layout;
        send_net_reply(ord, seq, rsp, 19);
        return true;
    }
    case LB_ORD_CFG_SCAN_GO: {
        int n = link_wifi_scan_sync(NULL, 0);
        rsp[0] = LB_ST_OK;
        rsp[1] = (uint8_t)(n > 16 ? 16 : n);
        send_net_reply(ord, seq, rsp, 2);
        return true;
    }
    case LB_ORD_CFG_SCAN_GET: {
        link_wifi_scan_item_t items[LINK_WIFI_MAX_SCAN];
        int n = link_wifi_get_last_scan(items, LINK_WIFI_MAX_SCAN);
        uint8_t idx = dlen >= 1 ? d[0] : 0;
        if (idx >= n) { rsp[0] = LB_ST_EOF; send_net_reply(ord, seq, rsp, 1); return true; }
        size_t sl = strlen(items[idx].ssid); if (sl > 32) sl = 32;
        rsp[0] = LB_ST_OK;
        rsp[1] = (uint8_t)items[idx].rssi;
        rsp[2] = items[idx].ch;
        rsp[3] = items[idx].auth;
        memcpy(rsp + 4, items[idx].ssid, sl);
        send_net_reply(ord, seq, rsp, 4 + (int)sl);
        return true;
    }
    case LB_ORD_CFG_SAVED_GET: {
        char ssids[LINK_WIFI_MAX_SAVED][33];
        int n = link_wifi_get_saved_list(ssids);
        uint8_t idx = dlen >= 1 ? d[0] : 0;
        if (idx >= n) { rsp[0] = LB_ST_EOF; rsp[1] = (uint8_t)n; send_net_reply(ord, seq, rsp, 2); return true; }
        size_t sl = strlen(ssids[idx]); if (sl > 32) sl = 32;
        rsp[0] = LB_ST_OK;
        rsp[1] = (uint8_t)n;
        memcpy(rsp + 2, ssids[idx], sl);
        send_net_reply(ord, seq, rsp, 2 + (int)sl);
        return true;
    }
    case LB_ORD_CFG_WIFI_SAVE: {
        /* [ssid_len, ssid..., pass...] */
        if (dlen < 2 || d[0] == 0 || d[0] > 32 || 1 + d[0] > dlen) { rsp[0] = LB_ST_BAD; send_net_reply(ord, seq, rsp, 1); return true; }
        char ssid[33] = {0}, pass[65] = {0};
        uint8_t sl = d[0];
        uint8_t pl = (uint8_t)(dlen - 1 - sl); if (pl > 64) pl = 64;
        memcpy(ssid, d + 1, sl);
        if (pl > 0) memcpy(pass, d + 1 + sl, pl);
        rsp[0] = (link_wifi_save_network(ssid, pass) == ESP_OK) ? LB_ST_OK : LB_ST_ERR;
        send_net_reply(ord, seq, rsp, 1);
        return true;
    }
    case LB_ORD_CFG_WIFI_DEL: {
        if (dlen < 1) { rsp[0] = LB_ST_BAD; send_net_reply(ord, seq, rsp, 1); return true; }
        rsp[0] = (link_wifi_delete_network(d[0]) == ESP_OK) ? LB_ST_OK : LB_ST_ERR;
        send_net_reply(ord, seq, rsp, 1);
        return true;
    }
    case LB_ORD_CFG_SET_OPT: {
        if (dlen < 1) { rsp[0] = LB_ST_BAD; send_net_reply(ord, seq, rsp, 1); return true; }
        uint8_t opt = d[0];
        esp_err_t er = ESP_OK;
        if (opt == 0 && dlen >= 2) er = link_wifi_set_mode((link_wifi_mode_t)d[1]);
        else if (opt == 1 && dlen >= 2) { char p[65] = {0}; memcpy(p, d + 1, dlen - 1 > 64 ? 64 : dlen - 1); er = link_wifi_set_ap_config(NULL, p); }
        else if (opt == 2 && dlen >= 2) link_hid_set_enabled(d[1] != 0);
        else if (opt == 3 && dlen >= 2) link_hid_set_sens(d[1]);
        else if (opt == 4 && dlen >= 2) link_hid_set_layout(d[1] ? HID_LAYOUT_EN : HID_LAYOUT_ES);
        else if (opt == 5 && dlen >= 5) { char p[36] = {0}; memcpy(p, d + 1, dlen - 1 > 35 ? 35 : dlen - 1); er = link_web_set_password(p); }
        else if (opt == 6) { rsp[0] = LB_ST_OK; send_net_reply(ord, seq, rsp, 1); vTaskDelay(pdMS_TO_TICKS(150)); esp_restart(); return true; }
        else if (opt == 7 && dlen >= 2) er = link_remote_set_mask(d[1]);
        else er = ESP_ERR_INVALID_ARG;
        rsp[0] = (er == ESP_OK) ? LB_ST_OK : LB_ST_ERR;
        send_net_reply(ord, seq, rsp, 1);
        return true;
    }
    case LB_ORD_CFG_REMOTE_GET: {
        link_remote_status_t rm;
        link_remote_get_status(&rm);
        uint8_t cli_mask = (rm.rigctld_client ? 1 : 0) | (rm.civ_tcp_client ? 2 : 0) | (rm.icom_lan_client ? 4 : 0);
        rsp[0] = LB_ST_OK;
        rsp[1] = rm.enabled_mask;
        rsp[2] = cli_mask;
        rsp[3] = link_audio_is_tx_armed() ? 1 : 0;
        send_net_reply(ord, seq, rsp, 4);
        return true;
    }
    default:
        return false;
    }
}

esp_err_t link_net_init(void)
{
    s_net_mux = xSemaphoreCreateMutex();
    s_http_body = heap_caps_calloc(1, NET_HTTP_MAX_BODY + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_net_mux || !s_http_body) return ESP_ERR_NO_MEM;
    for (int i = 0; i < NET_TCP_MAX_SOCKS; i++) {
        s_tcp[i].fd = -1;
        s_tcp[i].open = false;
        s_tcp[i].rx_buf = heap_caps_calloc(1, NET_TCP_RX_BUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    xTaskCreatePinnedToCore(net_monitor_task, "net_mon", 4096, NULL, 2, NULL, 0);
    ESP_LOGI(TAG, "Puente Internet LINCE-BUS (0x50..0x56) inicializado (HTTP/HTTPS + Reader + 2x TCP)");
    return ESP_OK;
}

void link_net_get_status(link_net_status_t *out) { if (out) *out = s_st; }
bool link_net_is_internet_ok(void) { return s_st.internet_ok; }
