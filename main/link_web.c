/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Servidor HTTP + WebSocket (puerto 80).
 *
 * Seguridad integrada:
 *  - Contraseña en NVS (`linceweb/pass`, defecto "lince7300"), token de sesión obligatorio
 *    para cualquier acción de control, apps, HID, SD, ajustes o CLI.
 *  - `MOD.DAT`, `7300_143.DAT`, `*.DAT`, `*.ICM`, `*.ICF` ocultos en /api/sd/ls y bloqueados en /api/sd/download.
 *  - Ningún endpoint dispara PTT ON (bloqueado hasta Fase 6 con carga artificial).
 */
#include "link_web.h"
#include "link_transport.h"
#include "link_scope.h"
#include "link_audio.h"
#include "link_net.h"
#include "link_eth.h"
#include "link_rtlsdr.h"
#include "link_remote.h"
#include "link_cluster.h"
#include "link_hid.h"
#include "link_wifi.h"
#include "link_cli.h"
#include "link_sys.h"
#include "lincebus_client.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <ctype.h>
#include <time.h>
#include <sys/time.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_https_server.h"
#include "esp_system.h"
#include "freertos/queue.h"
#include <stdatomic.h>
#include "esp_sntp.h"
#include "nvs.h"
#include "cJSON.h"

static const char *TAG = "LINK_WEB";
#define NVS_WEB_NS "linceweb"

extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");
extern const uint8_t panel_html_start[] asm("_binary_panel_html_start");
extern const uint8_t panel_html_end[]   asm("_binary_panel_html_end");
extern const uint8_t extra_js_start[] asm("_binary_extra_js_start");
extern const uint8_t extra_js_end[]   asm("_binary_extra_js_end");
extern const uint8_t ingles_js_start[] asm("_binary_ingles_js_start");
extern const uint8_t ingles_js_end[]   asm("_binary_ingles_js_end");

#define DEFAULT_PASS "lince7300"
static httpd_handle_t s_httpd = NULL;      /* http, puerto 80 */
static httpd_handle_t s_https = NULL;      /* https, puerto 443: el micrófono del navegador lo exige */
static char           s_pass[36]  = DEFAULT_PASS;
static char           s_token[36] = {0};
#define MAX_WS_CLIENTS 4
static int            s_ws_fds[MAX_WS_CLIENTS] = { -1, -1, -1, -1 };
static httpd_handle_t s_ws_hd[MAX_WS_CLIENTS];       /* por cuál de los dos servidores entró */
static uint32_t       s_ws_sent   = 0;
static uint32_t       s_ws_err    = 0;

/* Buffers para enviar cascada 0x27 (495 B) y telemetría rápida RIG (20 B) por WebSocket sin bloquear Core 1 */
static uint8_t        s_ws_scope_pkt[4 + 8 + 8 + LINK_SCOPE_BINS]; /* 495 B */
static atomic_int     s_ws_scope_busy = 0;      /* servidores a los que les falta enviarlo */
static uint8_t        s_ws_rig_pkt[32]; /* + po, alc, comp, id (u16 LE), sql, ovf, 0, 0 · 'R','I','G', mode, filt, data, ptt, ok, freq_hz(u64 LE), smeter(u16 LE), swr(u16 LE) */
static atomic_int     s_ws_rig_busy = 0;      /* servidores a los que les falta enviarlo */
static uint32_t       s_ws_rig_last_ms = 0;
static uint64_t       s_ws_rig_last_freq = 0;

/* WebSocket dedicado /ws/audio (RX 652 B PCM16 @ 16kHz + TX ATX) */
static int            s_aud_ws_fds[MAX_WS_CLIENTS] = { -1, -1, -1, -1 };
static httpd_handle_t s_aud_ws_hd[MAX_WS_CLIENTS];
static uint8_t        s_aud_ws_err[MAX_WS_CLIENTS] = { 0, 0, 0, 0 };
static uint8_t        s_aud_ws_pkt[LINK_AUDIO_PKT_BYTES];
static atomic_int     s_aud_ws_busy = 0;      /* servidores a los que les falta enviarlo */
static uint32_t       s_aud_ws_sent = 0;

/* Cada conexión la atiende solo la tarea de su servidor: así nunca escriben dos a la vez en la misma (con TLS la rompería) */
static void queue_both(httpd_work_fn_t fn, atomic_int *busy)
{
    httpd_handle_t h[2] = { s_httpd, s_https };
    atomic_store(busy, (h[0] != NULL) + (h[1] != NULL));
    for (int i = 0; i < 2; i++)
        if (h[i] && httpd_queue_work(h[i], fn, h[i]) != ESP_OK) atomic_fetch_sub(busy, 1);
}

static int aud_ws_count(void)
{
    int n = 0;
    for (int i = 0; i < MAX_WS_CLIENTS; i++) if (s_aud_ws_fds[i] >= 0) n++;
    return n;
}
static void aud_ws_add(httpd_handle_t hd, int fd)
{
    for (int i = 0; i < MAX_WS_CLIENTS; i++) if (s_aud_ws_fds[i] == fd) { s_aud_ws_err[i] = 0; link_audio_set_rx_clients(aud_ws_count()); return; }
    for (int i = 0; i < MAX_WS_CLIENTS; i++) if (s_aud_ws_fds[i] < 0) { s_aud_ws_hd[i] = hd; s_aud_ws_fds[i] = fd; s_aud_ws_err[i] = 0; link_audio_set_rx_clients(aud_ws_count()); return; }
    s_aud_ws_hd[0] = hd; s_aud_ws_fds[0] = fd; s_aud_ws_err[0] = 0;
    link_audio_set_rx_clients(aud_ws_count());
}
static bool aud_ws_has(int fd)
{
    for (int i = 0; i < MAX_WS_CLIENTS; i++) if (s_aud_ws_fds[i] == fd) return true;
    return false;
}
static void aud_ws_del(int fd)
{
    for (int i = 0; i < MAX_WS_CLIENTS; i++) if (s_aud_ws_fds[i] == fd) { s_aud_ws_fds[i] = -1; s_aud_ws_err[i] = 0; }
    link_audio_set_rx_clients(aud_ws_count());
}

static void aud_ws_send_work(void *arg)
{
    httpd_handle_t hd = arg;
    httpd_ws_frame_t pkt = {
        .final   = true,
        .type    = HTTPD_WS_TYPE_BINARY,
        .payload = s_aud_ws_pkt,
        .len     = sizeof(s_aud_ws_pkt),
    };
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        int fd = s_aud_ws_fds[i];
        if (fd < 0 || s_aud_ws_hd[i] != hd) continue;
        if (httpd_ws_get_fd_info(hd, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            if (++s_aud_ws_err[i] > 8) { s_aud_ws_fds[i] = -1; s_aud_ws_err[i] = 0; }
            continue;
        }
        if (httpd_ws_send_frame_async(hd, fd, &pkt) == ESP_OK) {
            s_aud_ws_sent++;
            s_aud_ws_err[i] = 0;
        } else if (++s_aud_ws_err[i] > 5) {
            s_aud_ws_fds[i] = -1;
            s_aud_ws_err[i] = 0;
        }
    }
    link_audio_set_rx_clients(aud_ws_count());
    atomic_fetch_sub(&s_aud_ws_busy, 1);
}

static void on_audio_rx_frame(const uint8_t *pkt, size_t len)
{
    if (!s_httpd || !pkt || len != sizeof(s_aud_ws_pkt) || aud_ws_count() == 0 || s_aud_ws_busy) return;
    memcpy(s_aud_ws_pkt, pkt, len);
    queue_both(aud_ws_send_work, &s_aud_ws_busy);
}

/* WebSocket dedicado /ws/sdr ('SAUD' 648 B PCM16 @ 16kHz + 'SSPC' 270 B + 'SRDS' 80 B + 'SLRA' 20 B)
 * Cola circular de 16 tramas (320 ms) sin bloqueo para que 'SSPC' NUNCA descarte paquetes 'SAUD' de audio! */
#define SDR_WS_RING_SLOTS 16
static httpd_handle_t s_sdr_ws_hd = NULL;
static int            s_sdr_ws_fd = -1;
static uint8_t        s_sdr_ws_ring[SDR_WS_RING_SLOTS][664];
static uint16_t       s_sdr_ws_rlen[SDR_WS_RING_SLOTS];
static volatile uint8_t s_sdr_ws_w = 0;
static volatile uint8_t s_sdr_ws_r = 0;
static volatile bool  s_sdr_ws_busy = false;
static uint8_t        s_sdr_ws_err  = 0;

static void sdr_ws_send_work(void *arg)
{
    (void)arg;
    while (s_sdr_ws_r != s_sdr_ws_w) {
        if (!s_sdr_ws_hd || s_sdr_ws_fd < 0) {
            s_sdr_ws_r = s_sdr_ws_w;
            break;
        }
        uint8_t idx = s_sdr_ws_r;
        uint16_t plen = s_sdr_ws_rlen[idx];
        s_sdr_ws_r = (uint8_t)((idx + 1) & (SDR_WS_RING_SLOTS - 1));
        if (plen == 0) continue;

        httpd_ws_frame_t pkt = {
            .final   = true,
            .type    = HTTPD_WS_TYPE_BINARY,
            .payload = s_sdr_ws_ring[idx],
            .len     = plen,
        };
        if (httpd_ws_get_fd_info(s_sdr_ws_hd, s_sdr_ws_fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            if (++s_sdr_ws_err > 8) {
                s_sdr_ws_fd = -1; s_sdr_ws_err = 0; s_sdr_ws_r = s_sdr_ws_w;
                link_rtlsdr_set_ws_clients(0);
                break;
            }
        } else if (httpd_ws_send_frame_async(s_sdr_ws_hd, s_sdr_ws_fd, &pkt) == ESP_OK) {
            s_sdr_ws_err = 0;
        } else if (++s_sdr_ws_err > 5) {
            s_sdr_ws_fd = -1; s_sdr_ws_err = 0; s_sdr_ws_r = s_sdr_ws_w;
            link_rtlsdr_set_ws_clients(0);
            break;
        }
    }
    s_sdr_ws_busy = false;
    if (s_sdr_ws_r != s_sdr_ws_w && s_sdr_ws_hd && s_sdr_ws_fd >= 0 && !s_sdr_ws_busy) {
        s_sdr_ws_busy = true;
        if (httpd_queue_work(s_sdr_ws_hd, sdr_ws_send_work, NULL) != ESP_OK) s_sdr_ws_busy = false;
    }
}

static void on_sdr_iq_frame(const uint8_t *iq, size_t len)
{
    if (!s_sdr_ws_hd || s_sdr_ws_fd < 0 || !iq || len == 0 || len > sizeof(s_sdr_ws_ring[0])) return;
    uint8_t w = s_sdr_ws_w;
    uint8_t nxt = (uint8_t)((w + 1) & (SDR_WS_RING_SLOTS - 1));
    if (nxt == s_sdr_ws_r) {
        /* Si la cola se llena por hipo WiFi, si el nuevo es SAUD pisamos SSPC o avanzamos r */
        if (len >= 4 && iq[0] == 'S' && iq[1] == 'S') return;
        s_sdr_ws_r = (uint8_t)((s_sdr_ws_r + 1) & (SDR_WS_RING_SLOTS - 1));
    }
    memcpy(s_sdr_ws_ring[w], iq, len);
    s_sdr_ws_rlen[w] = (uint16_t)len;
    s_sdr_ws_w = nxt;
    if (!s_sdr_ws_busy) {
        s_sdr_ws_busy = true;
        if (httpd_queue_work(s_sdr_ws_hd, sdr_ws_send_work, NULL) != ESP_OK) s_sdr_ws_busy = false;
    }
}

static esp_err_t h_ws_sdr(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        s_sdr_ws_hd = req->handle;
        s_sdr_ws_fd = httpd_req_to_sockfd(req);
        s_sdr_ws_err = 0;
        s_sdr_ws_r = s_sdr_ws_w;
        link_rtlsdr_set_ws_clients(1);
        return ESP_OK;
    }
    httpd_ws_frame_t f = { .type = HTTPD_WS_TYPE_TEXT };
    if (httpd_ws_recv_frame(req, &f, 0) != ESP_OK) return ESP_FAIL;
    if (f.type == HTTPD_WS_TYPE_CLOSE) {
        s_sdr_ws_fd = -1; link_rtlsdr_set_ws_clients(0);
        return ESP_OK;
    }
    if (f.len > 0 && f.len < 64) {
        uint8_t tmp[64]; f.payload = tmp;
        httpd_ws_recv_frame(req, &f, f.len);
        s_sdr_ws_hd = req->handle;
        s_sdr_ws_fd = httpd_req_to_sockfd(req);
        link_rtlsdr_set_ws_clients(1);
    }
    return ESP_OK;
}

static void ws_add_fd(httpd_handle_t hd, int fd)
{
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_ws_fds[i] == fd) return;
    }
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_ws_fds[i] < 0) { s_ws_hd[i] = hd; s_ws_fds[i] = fd; return; }
    }
    s_ws_hd[0] = hd;
    s_ws_fds[0] = fd;
}

static void ws_del_fd(int fd)
{
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_ws_fds[i] == fd) s_ws_fds[i] = -1;
    }
}

static int ws_count_clients(void)
{
    int n = 0;
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_ws_fds[i] >= 0) n++;
    }
    return n;
}

static void gen_token_and_save(void)
{
    for (int i = 0; i < MAX_WS_CLIENTS; i++) s_aud_ws_fds[i] = -1;      /* cerrar sesiones corta también el audio */
    uint32_t r0 = esp_random(), r1 = esp_random(), r2 = esp_random(), r3 = esp_random();
    snprintf(s_token, sizeof(s_token), "%08" PRIx32 "%08" PRIx32 "%08" PRIx32 "%08" PRIx32, r0, r1, r2, r3);
    nvs_handle_t h;
    if (nvs_open(NVS_WEB_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "tok", s_token);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void web_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_WEB_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_pass);
        (void)nvs_get_str(h, "pass", s_pass, &len);
        size_t tlen = sizeof(s_token);
        (void)nvs_get_str(h, "tok", s_token, &tlen);
        nvs_close(h);
    }
    if (strlen(s_token) < 16) {
        gen_token_and_save();
    }
}

esp_err_t link_web_set_password(const char *new_pass)
{
    if (!new_pass || strlen(new_pass) < 8 || strlen(new_pass) >= sizeof(s_pass)) {
        return ESP_ERR_INVALID_ARG;
    }
    strncpy(s_pass, new_pass, sizeof(s_pass) - 1);
    s_pass[sizeof(s_pass) - 1] = '\0';
    nvs_handle_t h;
    if (nvs_open(NVS_WEB_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "pass", s_pass);
        nvs_commit(h);
        nvs_close(h);
    }
    gen_token_and_save(); /* rota el token en NVS e invalida todas las sesiones recordadas */
    return ESP_OK;
}

bool link_web_check_password(const char *pass) { return pass && s_pass[0] && strcmp(pass, s_pass) == 0; }

bool link_web_is_running(void) { return s_httpd != NULL; }

static void gen_token(void) { gen_token_and_save(); }

static bool is_req_authed(httpd_req_t *req)
{
    if (s_token[0] == '\0') return false;
    char hdr[64] = {0};
    if (httpd_req_get_hdr_value_str(req, "X-Lince-Token", hdr, sizeof(hdr)) == ESP_OK) {
        if (strcmp(hdr, s_token) == 0) return true;
    }
    char q[128] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char tv[48] = {0};
        if (httpd_query_key_value(q, "token", tv, sizeof(tv)) == ESP_OK && strcmp(tv, s_token) == 0) {
            return true;
        }
    }
    return false;
}

static bool check_auth(httpd_req_t *req)
{
    if (is_req_authed(req)) return true;
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"auth_required\"}");
    return false;
}

static cJSON *read_json_body(httpd_req_t *req)
{
    int len = req->content_len;
    if (len <= 0 || len > 2048) return NULL;
    char *buf = malloc((size_t)len + 1);
    if (!buf) return NULL;
    int got = 0;
    while (got < len) {
        int r = httpd_req_recv(req, buf + got, len - got);
        if (r <= 0) { free(buf); return NULL; }
        got += r;
    }
    buf[len] = '\0';
    cJSON *j = cJSON_Parse(buf);
    free(buf);
    return j;
}

static esp_err_t send_json_obj(httpd_req_t *req, cJSON *obj)
{
    char *s = cJSON_PrintUnformatted(obj);
    cJSON_Delete(obj);
    if (!s) return httpd_resp_send_500(req);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, s);
    free(s);
    return err;
}

/* Trabajos largos (tarjeta, actualizar): en su tarea, para que la web y el PTT sigan respondiendo */
typedef struct { httpd_req_t *r; esp_err_t (*fn)(httpd_req_t *); } slow_job_t;
static QueueHandle_t s_slow_q;

static void slow_task(void *arg)
{
    (void)arg;
    slow_job_t w;
    for (;;) {
        if (xQueueReceive(s_slow_q, &w, portMAX_DELAY) != pdTRUE) continue;
        httpd_handle_t hd = w.r->handle;
        int fd = httpd_req_to_sockfd(w.r);
        esp_err_t e = w.fn(w.r);
        httpd_req_async_handler_complete(w.r);
        if (e != ESP_OK) httpd_sess_trigger_close(hd, fd);      /* a medias: que el navegador vea que ha fallado */
    }
}

static esp_err_t run_slow(httpd_req_t *req, esp_err_t (*fn)(httpd_req_t *))
{
    slow_job_t w = { .fn = fn };
    if (!s_slow_q || uxQueueSpacesAvailable(s_slow_q) == 0) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"busy\"}");
    }
    if (httpd_req_async_handler_begin(req, &w.r) != ESP_OK) return ESP_FAIL;
    if (xQueueSend(s_slow_q, &w, 0) != pdTRUE) { httpd_req_async_handler_complete(w.r); return ESP_FAIL; }
    return ESP_OK;
}

static void url_decode(char *dst, size_t cap, const char *src)
{
    size_t k = 0;
    for (size_t i = 0; src[i] && k + 1 < cap; i++) {
        if (src[i] == '%' && isxdigit((unsigned char)src[i + 1]) && isxdigit((unsigned char)src[i + 2])) {
            char hx[3] = { src[i + 1], src[i + 2], 0 };
            dst[k++] = (char)strtoul(hx, NULL, 16);
            i += 2;
        } else if (src[i] == '+') {
            dst[k++] = ' ';
        } else {
            dst[k++] = src[i];
        }
    }
    dst[k] = '\0';
}

/* ---- WebSocket async scope broadcast ---- */
static void ws_send_scope_work(void *arg)
{
    httpd_handle_t hd = arg;
    if (hd) {
        httpd_ws_frame_t pkt = {
            .type    = HTTPD_WS_TYPE_BINARY,
            .payload = s_ws_scope_pkt,
            .len     = sizeof(s_ws_scope_pkt),
        };
        for (int i = 0; i < MAX_WS_CLIENTS; i++) {
            int fd = s_ws_fds[i];
            if (fd < 0 || s_ws_hd[i] != hd) continue;
            if (httpd_ws_get_fd_info(hd, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
                s_ws_fds[i] = -1;
                continue;
            }
            if (httpd_ws_send_frame_async(hd, fd, &pkt) == ESP_OK) {
                s_ws_sent++;
            } else {
                s_ws_err++;
                s_ws_fds[i] = -1;
            }
        }
    }
    atomic_fetch_sub(&s_ws_scope_busy, 1);
}

static void ws_send_rig_work(void *arg)
{
    httpd_handle_t hd = arg;
    if (hd) {
        httpd_ws_frame_t pkt = {
            .type    = HTTPD_WS_TYPE_BINARY,
            .payload = s_ws_rig_pkt,
            .len     = sizeof(s_ws_rig_pkt),
        };
        for (int i = 0; i < MAX_WS_CLIENTS; i++) {
            int fd = s_ws_fds[i];
            if (fd < 0 || s_ws_hd[i] != hd) continue;
            if (httpd_ws_get_fd_info(hd, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
                s_ws_fds[i] = -1;
                continue;
            }
            if (httpd_ws_send_frame_async(hd, fd, &pkt) != ESP_OK) {
                s_ws_err++;
                s_ws_fds[i] = -1;
            }
        }
    }
    atomic_fetch_sub(&s_ws_rig_busy, 1);
}

static void on_fast_rig_update(const link_radio_state_t *st)
{
    if (!st || !s_httpd || ws_count_clients() == 0 || s_ws_rig_busy) return;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
    bool freq_changed = (st->freq_hz != s_ws_rig_last_freq);
    /* Tope 30 Hz (cada 33 ms) para ráfagas de dial; inmediato si cambió la frecuencia tras >20 ms */
    if ((now - s_ws_rig_last_ms) < (freq_changed ? 20u : 50u)) return;
    s_ws_rig_last_ms   = now;
    s_ws_rig_last_freq = st->freq_hz;

    s_ws_rig_pkt[0] = 'R';
    s_ws_rig_pkt[1] = 'I';
    s_ws_rig_pkt[2] = 'G';
    s_ws_rig_pkt[3] = st->mode;
    s_ws_rig_pkt[4] = st->filt;
    s_ws_rig_pkt[5] = st->data_mode;
    s_ws_rig_pkt[6] = st->ptt;
    s_ws_rig_pkt[7] = st->ok ? 1u : 0u;
    memcpy(s_ws_rig_pkt + 8,  &st->freq_hz, 8);
    memcpy(s_ws_rig_pkt + 16, &st->smeter,  2);
    memcpy(s_ws_rig_pkt + 18, &st->swr,     2);
    memcpy(s_ws_rig_pkt + 20, &st->po,      2);
    memcpy(s_ws_rig_pkt + 22, &st->alc,     2);
    memcpy(s_ws_rig_pkt + 24, &st->comp_m,  2);
    memcpy(s_ws_rig_pkt + 26, &st->id_m,    2);
    s_ws_rig_pkt[28] = st->sql_open;
    s_ws_rig_pkt[29] = st->ovf;
    queue_both(ws_send_rig_work, &s_ws_rig_busy);
}

static void on_scope_sweep(uint8_t center_mode, uint64_t start_hz, uint64_t end_hz,
                           const uint8_t bins[LINK_SCOPE_BINS])
{
    if (!s_httpd || ws_count_clients() == 0 || s_ws_scope_busy) return;
    s_ws_scope_pkt[0] = 'S';
    s_ws_scope_pkt[1] = 'C';
    s_ws_scope_pkt[2] = 'P';
    s_ws_scope_pkt[3] = center_mode;
    memcpy(s_ws_scope_pkt + 4,  &start_hz, 8);
    memcpy(s_ws_scope_pkt + 12, &end_hz,   8);
    memcpy(s_ws_scope_pkt + 20, bins, LINK_SCOPE_BINS);
    queue_both(ws_send_scope_work, &s_ws_scope_busy);
}

/* ---- GET / (SPA embebida en Flash) ---- */
static esp_err_t h_panel(httpd_req_t *req)
{
    size_t len = (size_t)(panel_html_end - panel_html_start);
    if (len > 0 && panel_html_start[len - 1] == '\0') len--;
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)panel_html_start, (ssize_t)len);
}

static esp_err_t h_js(httpd_req_t *req)
{
    bool x = req->user_ctx != NULL;
    const uint8_t *a = x ? extra_js_start : ingles_js_start, *b = x ? extra_js_end : ingles_js_end;
    size_t len = (size_t)(b - a);
    if (len > 0 && a[len - 1] == '\0') len--;
    httpd_resp_set_type(req, "text/javascript; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)a, (ssize_t)len);
}

static esp_err_t h_manifest(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/manifest+json");
    return httpd_resp_sendstr(req,
        "{\"name\":\"LINCE Web\",\"short_name\":\"LINCE\",\"start_url\":\"/panel\",\"scope\":\"/\",\"display\":\"fullscreen\","
        "\"background_color\":\"#000000\",\"theme_color\":\"#000000\",\"icons\":[{\"src\":\"/icono.svg\",\"sizes\":\"any\",\"type\":\"image/svg+xml\"}]}");
}

static esp_err_t h_icono(httpd_req_t *req)
{
    httpd_resp_set_type(req, "image/svg+xml");
    return httpd_resp_sendstr(req,
        "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 100 100'><rect width='100' height='100' rx='18' fill='#06121c'/>"
        "<path d='M8 70 L24 66 L34 30 L44 68 L54 50 L64 68 L74 20 L82 66 L92 70' fill='none' stroke='#3fc8ff' stroke-width='6' stroke-linejoin='round'/></svg>");
}

static esp_err_t h_index(httpd_req_t *req)
{
    size_t len = (size_t)(index_html_end - index_html_start);
    if (len > 0 && index_html_start[len - 1] == '\0') len--;
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)index_html_start, (ssize_t)len);
}

/* ---- POST /api/login (y logout) ---- */
static esp_err_t h_login(httpd_req_t *req)
{
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    if (j && cJSON_IsTrue(cJSON_GetObjectItem(j, "logout"))) {
        if (is_req_authed(req) && cJSON_IsTrue(cJSON_GetObjectItem(j, "revoke_all"))) {
            gen_token_and_save();
        }
        cJSON_AddBoolToObject(res, "ok", true);
        cJSON_Delete(j);
        return send_json_obj(req, res);
    }
    /* Probar claves sin parar no vale: a partir del quinto fallo hay que esperar, cada vez más (hasta 5 minutos) */
    static uint32_t fails;
    static int64_t  wait_until;
    int64_t now = esp_timer_get_time();
    if (now < wait_until) {
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "wait");
        cJSON_AddNumberToObject(res, "wait_s", (double)((wait_until - now) / 1000000 + 1));
        if (j) cJSON_Delete(j);
        httpd_resp_set_status(req, "429 Too Many Requests");
        return send_json_obj(req, res);
    }
    const cJSON *pw = j ? cJSON_GetObjectItem(j, "pass") : NULL;
    if (cJSON_IsString(pw) && strcmp(pw->valuestring, s_pass) == 0) {
        if (s_token[0] == '\0') gen_token();
        fails = 0;
        cJSON_AddBoolToObject(res, "ok", true);
        cJSON_AddStringToObject(res, "token", s_token);
    } else {
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "bad_password");
        if (++fails >= 5) {
            uint32_t w = 5u << (fails - 5 > 6 ? 6 : fails - 5);
            wait_until = now + (int64_t)(w > 300 ? 300 : w) * 1000000;
            ESP_LOGW(TAG, "Claves malas seguidas: %u", (unsigned)fails);
        }
    }
    if (j) cJSON_Delete(j);
    return send_json_obj(req, res);
}

/* ---- GET /api/status (telemetría instantánea <2 ms desde caché Core 1, sin frenar 0x27) ---- */
static esp_err_t h_status(httpd_req_t *req)
{
    link_config_t cfg;         link_get_config(&cfg);
    link_usb_status_t ust;     link_get_usb_status(&ust);
    link_hid_status_t hst;     link_hid_get_status(&hst);
    link_wifi_status_t wst;    link_wifi_get_status(&wst);
    link_cluster_status_t cst; link_cluster_get_status(&cst);

    link_radio_state_t rst;
    link_civ_get_cached_state(&rst);
    bool lbus_ok = false;
    lb_ping_t ping = {0};
    lb_diag_t s_last_diag = {0};
    link_lbus_get_cached(&lbus_ok, &ping, &s_last_diag);

    if (cfg.port == LINK_PORT_USB && !ust.vcp_connected) {
        rst.ok = false;
        lbus_ok = false;
    }

    link_scope_status_t sst;
    link_scope_get_status(&sst);
    lb_client_t *c = link_bus_client();

    cJSON *r = cJSON_CreateObject();
    time_t now_t = 0; time(&now_t);
    cJSON_AddBoolToObject(r, "authed", is_req_authed(req));
    if (is_req_authed(req)) cJSON_AddBoolToObject(r, "def_pass", strcmp(s_pass, DEFAULT_PASS) == 0);
    cJSON_AddBoolToObject(r, "https", s_https != NULL);
    cJSON_AddBoolToObject(r, "ntp_ok", now_t > 1700000000L);
    cJSON_AddNumberToObject(r, "ntp_epoch", (double)now_t);
    cJSON_AddNumberToObject(r, "uptime_s", (double)(esp_timer_get_time() / 1000000ULL));
    cJSON_AddNumberToObject(r, "sram_free", (double)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    cJSON_AddNumberToObject(r, "psram_free", (double)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    cJSON *rad = cJSON_AddObjectToObject(r, "radio");
    cJSON_AddBoolToObject(rad, "ok", rst.ok);
    cJSON_AddNumberToObject(rad, "freq", (double)rst.freq_hz);
    cJSON_AddNumberToObject(rad, "mode", rst.mode);
    cJSON_AddNumberToObject(rad, "filt", rst.filt);
    cJSON_AddNumberToObject(rad, "data", rst.data_mode);
    cJSON_AddNumberToObject(rad, "vfo", rst.vfo);
    cJSON_AddNumberToObject(rad, "split", rst.split);
    cJSON_AddNumberToObject(rad, "rit_on", rst.rit_on);
    cJSON_AddNumberToObject(rad, "rit_hz", rst.rit_hz);
    cJSON_AddNumberToObject(rad, "att", rst.att);
    cJSON_AddNumberToObject(rad, "pre", rst.preamp);
    cJSON_AddNumberToObject(rad, "agc", rst.agc);
    cJSON_AddNumberToObject(rad, "nb", rst.nb);
    cJSON_AddNumberToObject(rad, "nr", rst.nr);
    cJSON_AddNumberToObject(rad, "anf", rst.anf);
    cJSON_AddNumberToObject(rad, "mn", rst.mn);
    cJSON_AddNumberToObject(rad, "ip", rst.ip_plus);
    cJSON_AddNumberToObject(rad, "tuner", rst.tuner);
    cJSON_AddNumberToObject(rad, "ptt", rst.ptt);
    cJSON_AddNumberToObject(rad, "smeter", rst.smeter);
    cJSON_AddNumberToObject(rad, "swr", rst.swr);
    cJSON_AddNumberToObject(rad, "po", rst.po);
    cJSON_AddNumberToObject(rad, "alc", rst.alc);
    cJSON_AddNumberToObject(rad, "vd", rst.vd);
    cJSON_AddNumberToObject(rad, "af", rst.af_lvl);
    cJSON_AddNumberToObject(rad, "rf", rst.rf_lvl);
    cJSON_AddNumberToObject(rad, "sql", rst.sql_lvl);
    cJSON_AddNumberToObject(rad, "nr_lvl", rst.nr_lvl);
    cJSON_AddNumberToObject(rad, "nb_lvl", rst.nb_lvl);
    cJSON_AddNumberToObject(rad, "comp_m", rst.comp_m);
    cJSON_AddNumberToObject(rad, "id", rst.id_m);
    cJSON_AddNumberToObject(rad, "pbt1", rst.pbt1);
    cJSON_AddNumberToObject(rad, "pbt2", rst.pbt2);
    cJSON_AddNumberToObject(rad, "bw", rst.bw);
    cJSON_AddNumberToObject(rad, "comp", rst.comp);
    cJSON_AddNumberToObject(rad, "mon", rst.mon);
    cJSON_AddNumberToObject(rad, "vox", rst.vox);
    cJSON_AddNumberToObject(rad, "bkin", rst.bkin);
    cJSON_AddNumberToObject(rad, "sql_open", rst.sql_open);
    cJSON_AddNumberToObject(rad, "ovf", rst.ovf);
    cJSON_AddNumberToObject(rad, "other_freq", (double)rst.other_hz);
    cJSON_AddNumberToObject(rad, "other_mode", rst.other_mode);
    cJSON_AddNumberToObject(rad, "tx_freq", (double)rst.tx_hz);
    cJSON_AddNumberToObject(rad, "rfpwr", rst.rfpwr_lvl);
    cJSON_AddStringToObject(rad, "port", cfg.port == LINK_PORT_USB ? "usb" : "remote");
    cJSON_AddNumberToObject(rad, "baud", cfg.baud);
    cJSON_AddNumberToObject(rad, "addr", cfg.radio_addr);
    cJSON_AddBoolToObject(rad, "txinv", cfg.uart_tx_inv);

    cJSON *lb = cJSON_AddObjectToObject(r, "lbus");
    cJSON_AddBoolToObject(lb, "ok", lbus_ok);
    cJSON_AddNumberToObject(lb, "rtt_ms", c->stats.last_rtt_ms);
    cJSON_AddNumberToObject(lb, "app", lbus_ok ? ping.app_cargada : 255);
    cJSON_AddNumberToObject(lb, "apps", lbus_ok ? ping.num_apps : 0);
    cJSON_AddNumberToObject(lb, "screen", lbus_ok ? ping.en_pantalla : 0);
    cJSON_AddNumberToObject(lb, "ver_maj", lbus_ok ? ping.lince_ver_maj : 0);
    cJSON_AddNumberToObject(lb, "ver_min", lbus_ok ? ping.lince_ver_min : 0);
    cJSON_AddNumberToObject(lb, "buenas", lbus_ok ? s_last_diag.buenas : 0);
    cJSON_AddNumberToObject(lb, "malas", lbus_ok ? s_last_diag.malas : 0);
    cJSON_AddNumberToObject(lb, "lineas", lbus_ok ? s_last_diag.lineas_leidas : 0);

    cJSON *us = cJSON_AddObjectToObject(r, "usb");
    cJSON_AddBoolToObject(us, "ready", ust.usb_host_ready);
    cJSON_AddBoolToObject(us, "vcp", ust.vcp_connected);
    cJSON_AddNumberToObject(us, "vid", ust.vid);
    cJSON_AddNumberToObject(us, "pid", ust.pid);
    cJSON_AddNumberToObject(us, "tx", ust.tx_bytes);
    cJSON_AddNumberToObject(us, "rx", ust.rx_bytes);
    cJSON_AddNumberToObject(us, "drops", ust.rx_drops);

    cJSON *hi = cJSON_AddObjectToObject(r, "hid");
    cJSON_AddBoolToObject(hi, "en", hst.enabled);
    cJSON_AddBoolToObject(hi, "mouse", hst.mouse_connected);
    cJSON_AddBoolToObject(hi, "kbd", hst.kbd_connected);
    cJSON_AddBoolToObject(hi, "pad1", hst.pad_connected[0]);
    cJSON_AddBoolToObject(hi, "pad2", hst.pad_connected[1]);
    cJSON_AddNumberToObject(hi, "sens", hst.mouse_sens);
    cJSON_AddStringToObject(hi, "layout", hst.layout == HID_LAYOUT_ES ? "es" : "en");
    cJSON_AddNumberToObject(hi, "tx_m", hst.tx_mouse);
    cJSON_AddNumberToObject(hi, "tx_k", hst.tx_key);
    cJSON_AddNumberToObject(hi, "tx_p", hst.tx_pad);

    cJSON *wf = cJSON_AddObjectToObject(r, "wifi");
    cJSON_AddBoolToObject(wf, "conn", wst.connected);
    cJSON_AddBoolToObject(wf, "ap", wst.ap_active);
    cJSON_AddNumberToObject(wf, "mode", (int)wst.mode);
    cJSON_AddStringToObject(wf, "ssid", wst.ssid);
    cJSON_AddStringToObject(wf, "ip", wst.ip);
    cJSON_AddStringToObject(wf, "gw", wst.gw);
    cJSON_AddStringToObject(wf, "ap_ssid", wst.ap_ssid);
    cJSON_AddStringToObject(wf, "ap_ip", wst.ap_ip);
    cJSON_AddNumberToObject(wf, "rssi", wst.rssi);
    cJSON_AddNumberToObject(wf, "ch", wst.channel);
    cJSON_AddNumberToObject(wf, "saved_n", wst.saved_count);

    cJSON *sc = cJSON_AddObjectToObject(r, "scope");
    cJSON_AddBoolToObject(sc, "en", sst.enabled);
    cJSON_AddBoolToObject(sc, "cmd_ok", sst.last_cmd_ok);
    cJSON_AddNumberToObject(sc, "mode", sst.scope_mode);
    cJSON_AddNumberToObject(sc, "span", sst.span_hz);
    cJSON_AddNumberToObject(sc, "ref_x10", sst.ref_x10);
    cJSON_AddBoolToObject(sc, "hold", sst.hold);
    cJSON_AddNumberToObject(sc, "start_hz", (double)sst.start_hz);
    cJSON_AddNumberToObject(sc, "end_hz", (double)sst.end_hz);
    cJSON_AddNumberToObject(sc, "rx_frames", sst.rx_frames);
    cJSON_AddNumberToObject(sc, "div1", sst.div1_cnt);
    cJSON_AddNumberToObject(sc, "fps", (double)sst.fps_x10 / 10.0);
    cJSON_AddNumberToObject(sc, "sweeps", sst.sweeps_total);
    cJSON_AddNumberToObject(sc, "bad", sst.bad_sweeps);
    cJSON_AddNumberToObject(sc, "ws_clients", ws_count_clients());
    cJSON_AddNumberToObject(sc, "ws_sent", s_ws_sent);
    cJSON_AddNumberToObject(sc, "ws_err", s_ws_err);
    cJSON_AddBoolToObject(sc, "omni_en", sst.omni_enabled);
    cJSON_AddStringToObject(sc, "omni_ip", sst.omni_ip);
    cJSON_AddNumberToObject(sc, "omni_port", sst.omni_port);
    cJSON_AddNumberToObject(sc, "omni_pkts", sst.omni_tx_pkts);

    cJSON *cl = cJSON_AddObjectToObject(r, "cluster");
    cJSON_AddBoolToObject(cl, "en", cst.enabled);
    cJSON_AddBoolToObject(cl, "conn", cst.connected);
    cJSON_AddNumberToObject(cl, "nodes_mask", cst.nodes_mask);
    cJSON_AddNumberToObject(cl, "conn_mask", cst.conn_mask);
    cJSON_AddStringToObject(cl, "host", cst.host);
    cJSON_AddNumberToObject(cl, "port", cst.port);
    cJSON_AddStringToObject(cl, "call", cst.callsign);
    cJSON_AddNumberToObject(cl, "stored", cst.spots_stored);
    cJSON_AddNumberToObject(cl, "total", cst.spots_total);

    link_audio_status_t ast;
    link_audio_get_status(&ast);
    cJSON *au = cJSON_AddObjectToObject(r, "audio");
    cJSON_AddBoolToObject(au, "rx_conn", ast.rx_connected);
    cJSON_AddBoolToObject(au, "tx_conn", ast.tx_connected);
    cJSON_AddBoolToObject(au, "rx_stream", ast.rx_streaming);
    cJSON_AddBoolToObject(au, "tx_stream", ast.tx_streaming);
    cJSON_AddNumberToObject(au, "vid", ast.vid);
    cJSON_AddNumberToObject(au, "pid", ast.pid);
    cJSON_AddNumberToObject(au, "rx_rate", ast.rx_hw_rate);
    cJSON_AddNumberToObject(au, "rx_ch", ast.rx_hw_ch);
    cJSON_AddNumberToObject(au, "tx_rate", ast.tx_hw_rate);
    cJSON_AddNumberToObject(au, "tx_ch", ast.tx_hw_ch);
    cJSON_AddNumberToObject(au, "rx_frames", ast.rx_frames);
    cJSON_AddNumberToObject(au, "rx_peak", ast.rx_peak);
    cJSON_AddNumberToObject(au, "tx_frames", ast.tx_frames);
    cJSON_AddNumberToObject(au, "ws_sent", s_aud_ws_sent);
    cJSON_AddBoolToObject(au, "tx_armed", ast.tx_armed);
    cJSON_AddBoolToObject(au, "ptt", ast.ptt_active);
    cJSON_AddBoolToObject(au, "ptt_releasing", ast.ptt_releasing);
    cJSON_AddBoolToObject(au, "wd_trip", ast.watchdog_tripped);
    cJSON_AddNumberToObject(au, "tot_s", ast.tot_sec);

    link_net_status_t nst;
    link_net_get_status(&nst);
    cJSON *nt = cJSON_AddObjectToObject(r, "net");
    cJSON_AddBoolToObject(nt, "inet_ok", nst.internet_ok);
    cJSON_AddNumberToObject(nt, "http_reqs", nst.http_reqs);
    cJSON_AddNumberToObject(nt, "http_ok", nst.http_ok);
    cJSON_AddNumberToObject(nt, "tcp_opens", nst.tcp_opens);
    cJSON_AddNumberToObject(nt, "tcp_mask", nst.tcp_active_mask);
    cJSON_AddNumberToObject(nt, "rx_b", nst.rx_bytes);
    cJSON_AddNumberToObject(nt, "tx_b", nst.tx_bytes);
    cJSON_AddNumberToObject(nt, "bus_frames", nst.bus_frames);

    link_eth_status_t est;
    link_eth_get_status(&est);
    cJSON *et = cJSON_AddObjectToObject(r, "eth");
    cJSON_AddBoolToObject(et, "conn", est.connected);
    cJSON_AddBoolToObject(et, "link", est.link_up);
    cJSON_AddStringToObject(et, "drv", est.driver);
    cJSON_AddNumberToObject(et, "vid", est.vid);
    cJSON_AddNumberToObject(et, "pid", est.pid);
    char mac_s[20];
    snprintf(mac_s, sizeof(mac_s), "%02X:%02X:%02X:%02X:%02X:%02X",
             est.mac[0], est.mac[1], est.mac[2], est.mac[3], est.mac[4], est.mac[5]);
    cJSON_AddStringToObject(et, "mac", mac_s);
    cJSON_AddStringToObject(et, "ip", est.ip);
    cJSON_AddNumberToObject(et, "rx_pkts", est.rx_pkts);
    cJSON_AddNumberToObject(et, "tx_pkts", est.tx_pkts);

    link_remote_status_t rmst;
    link_remote_get_status(&rmst);
    cJSON *rm = cJSON_AddObjectToObject(r, "remote");
    cJSON_AddBoolToObject(rm, "enabled", rmst.enabled);
    cJSON_AddNumberToObject(rm, "mask", rmst.enabled_mask);
    cJSON_AddNumberToObject(rm, "rigctld_port", LINK_RIGCTLD_PORT);
    cJSON_AddNumberToObject(rm, "civ_tcp_port", LINK_CIV_TCP_PORT);
    cJSON_AddNumberToObject(rm, "icom_ctrl_port", LINK_ICOM_CTRL_PORT);
    cJSON_AddNumberToObject(rm, "icom_civ_port", LINK_ICOM_CIV_PORT);
    cJSON_AddBoolToObject(rm, "rigctld_cli", rmst.rigctld_client);
    cJSON_AddBoolToObject(rm, "civ_tcp_cli", rmst.civ_tcp_client);
    cJSON_AddBoolToObject(rm, "icom_lan_cli", rmst.icom_lan_client);
    cJSON_AddNumberToObject(rm, "rigctld_cmds", rmst.rigctld_cmds);
    cJSON_AddNumberToObject(rm, "civ_tcp_frames", rmst.civ_tcp_frames);
    cJSON_AddNumberToObject(rm, "icom_lan_pkts", rmst.icom_lan_pkts);

    link_rtlsdr_status_t sdrst;
    link_rtlsdr_get_status(&sdrst);
    cJSON *sd = cJSON_AddObjectToObject(r, "sdr");
    cJSON_AddBoolToObject(sd, "conn", sdrst.connected);
    cJSON_AddBoolToObject(sd, "stream", sdrst.streaming);
    cJSON_AddBoolToObject(sd, "r820t", sdrst.tuner_r820t);
    cJSON_AddBoolToObject(sd, "bias_t", sdrst.bias_t);
    cJSON_AddBoolToObject(sd, "stereo", sdrst.wfm_stereo);
    cJSON_AddNumberToObject(sd, "pilot", sdrst.wfm_pilot_lvl);
    cJSON_AddNumberToObject(sd, "ds", sdrst.direct_sampling);
    cJSON_AddNumberToObject(sd, "demod", sdrst.demod);
    cJSON_AddNumberToObject(sd, "freq", sdrst.freq_hz);
    cJSON_AddNumberToObject(sd, "tuned", sdrst.tuned_hz);
    cJSON_AddNumberToObject(sd, "rate", sdrst.sample_rate);
    cJSON_AddNumberToObject(sd, "bw", sdrst.bw_hz);
    cJSON_AddNumberToObject(sd, "aud_rate", sdrst.audio_rate_hz);
    cJSON_AddNumberToObject(sd, "gain", sdrst.gain_tenth_db);
    cJSON_AddNumberToObject(sd, "ppm", sdrst.ppm);
    cJSON_AddNumberToObject(sd, "offset", sdrst.offset_hz);
    cJSON_AddNumberToObject(sd, "kbps", sdrst.rx_kbps);
    cJSON_AddNumberToObject(sd, "drops", sdrst.drops);
    cJSON_AddBoolToObject(sd, "tcp_cli", sdrst.tcp_client);
    cJSON_AddNumberToObject(sd, "tcp_port", LINK_RTL_TCP_PORT);

    return send_json_obj(req, r);
}

/* ---- POST /api/civ/qsy (Click-to-QSY: freq + modo + filtro + data_mode) ---- */
static esp_err_t h_civ_qsy(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    if (!j) { cJSON_AddBoolToObject(res, "ok", false); return send_json_obj(req, res); }

    const cJSON *jf  = cJSON_GetObjectItem(j, "freq");
    const cJSON *jm  = cJSON_GetObjectItem(j, "mode"); /* string o número */
    const cJSON *jfl = cJSON_GetObjectItem(j, "filt");
    const cJSON *jdm = cJSON_GetObjectItem(j, "data");
    int ok = 0;

    if (link_bus_lock(1000)) {
        link_radio_state_t cur;
        link_civ_get_cached_state(&cur);

        if (cJSON_IsNumber(jf)) {
            uint64_t hz = (uint64_t)jf->valuedouble;
            ok = (link_civ_set_freq_hz(hz) == 1);
        }
        if (jm || jfl || jdm) {
            uint8_t m = cur.mode;
            uint8_t fl = cJSON_IsNumber(jfl) ? (uint8_t)jfl->valueint : (cur.filt >= 1 && cur.filt <= 3 ? cur.filt : 1);
            int dm = cJSON_IsNumber(jdm) ? (jdm->valueint ? 1 : 0) :
                     cJSON_IsBool(jdm)   ? (cJSON_IsTrue(jdm) ? 1 : 0) : -1;

            if (jm) {
                if (cJSON_IsNumber(jm)) {
                    m = (uint8_t)jm->valueint;
                    if (dm < 0) dm = cur.data_mode ? 1 : 0;
                } else if (cJSON_IsString(jm)) {
                    const char *ms = jm->valuestring;
                    if (strcasecmp(ms, "LSB") == 0)        { m = 0; dm = 0; }
                    else if (strcasecmp(ms, "USB") == 0)   { m = 1; dm = 0; }
                    else if (strcasecmp(ms, "AM") == 0)    { m = 2; dm = 0; }
                    else if (strcasecmp(ms, "CW") == 0)    { m = 3; dm = 0; }
                    else if (strcasecmp(ms, "RTTY") == 0)  { m = 4; dm = 0; }
                    else if (strcasecmp(ms, "FM") == 0)    { m = 5; dm = 0; }
                    else if (strcasecmp(ms, "CW-R") == 0)  { m = 7; dm = 0; }
                    else if (strcasecmp(ms, "RTTY-R") == 0){ m = 8; dm = 0; }
                    else if (strcasecmp(ms, "LSB-D") == 0) { m = 0; dm = 1; }
                    else if (strcasecmp(ms, "USB-D") == 0 || strcasecmp(ms, "FT8") == 0 ||
                             strcasecmp(ms, "FT4") == 0 || strcasecmp(ms, "JS8") == 0 ||
                             strcasecmp(ms, "DIGI") == 0 || strcasecmp(ms, "PSK") == 0) {
                        m = 1; dm = 1;
                    } else if (strcasecmp(ms, "AM-D") == 0) { m = 2; dm = 1; }
                    else if (strcasecmp(ms, "FM-D") == 0)   { m = 5; dm = 1; }
                    else { m = 0xFF; }
                }
            } else {
                /* Solo cambio de filtro o DATA mode: preservar modo actual */
                if (dm < 0 && cur.data_mode) dm = 1;
            }
            if (m != 0xFF) {
                ok = (link_civ_set_mode(m, fl, dm) == 1) || ok;
            }
        }
        link_bus_unlock();
    }
    cJSON_Delete(j);
    cJSON_AddBoolToObject(res, "ok", ok != 0);
    return send_json_obj(req, res);
}

/* ---- POST /api/civ/set (controles RF/DSP/VFO/Split/RIT seguros, NUNCA TX) ---- */
static esp_err_t h_civ_set(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    int rc = 0;
    if (j && link_bus_lock(1000)) {
        const cJSON *jron = cJSON_GetObjectItem(j, "rit_on");
        const cJSON *jrhz = cJSON_GetObjectItem(j, "rit_hz");
        if (jron || jrhz) {
            int ron = jron ? (cJSON_IsTrue(jron) || (cJSON_IsNumber(jron) && jron->valueint != 0) ? 1 : 0) : -1;
            int set_off = cJSON_IsNumber(jrhz) ? 1 : 0;
            int16_t ohz = set_off ? (int16_t)jrhz->valueint : 0;
            rc = link_civ_set_rit(ron, set_off, ohz);
        } else {
            const cJSON *cmd = cJSON_GetObjectItem(j, "cmd");
            const cJSON *sub = cJSON_GetObjectItem(j, "sub");
            const cJSON *val = cJSON_GetObjectItem(j, "val");
            if (cJSON_IsNumber(cmd) && cJSON_IsNumber(val)) {
                uint8_t c8 = (uint8_t)cmd->valueint;
                if (c8 == 0x07 || c8 == 0x0F || c8 == 0x11 || c8 == 0x18) {
                    rc = link_civ_set_cmd1(c8, (uint8_t)val->valueint);
                } else if (c8 == 0x14 && cJSON_IsNumber(sub)) {
                    rc = link_civ_set_level((uint8_t)sub->valueint, (uint16_t)val->valueint);
                } else if (c8 == 0x1A && cJSON_IsNumber(sub) && sub->valueint == 0x06) {
                    link_radio_state_t cur; link_civ_get_cached_state(&cur);
                    rc = link_civ_set_mode(cur.mode, cur.filt ? cur.filt : 1, val->valueint ? 1 : 0);
                } else if (cJSON_IsNumber(sub)) {
                    rc = link_civ_set_func(c8, (uint8_t)sub->valueint, (uint8_t)val->valueint);
                }
            }
        }
        link_bus_unlock();
    }
    if (j) cJSON_Delete(j);
    cJSON_AddBoolToObject(res, "ok", rc == 1);
    if (rc == -99) cJSON_AddStringToObject(res, "err", "tx_blocked");
    return send_json_obj(req, res);
}

/* ---- GET /api/apps ---- */
static esp_err_t h_apps(httpd_req_t *req)
{
    cJSON *res = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(res, "apps");
    bool ok = false;
    if (link_bus_lock(2000)) {
        lb_client_t *c = link_bus_client();
        for (uint8_t i = 0; i < 48; i++) {
            uint8_t st = 0;
            char name[48];
            int rc = lb_app_name(c, i, &st, name, sizeof(name));
            if (rc != LB_RES_OK) break;
            ok = true;
            if (st == LB_ST_EOF) break;
            if (st == LB_ST_OK) {
                cJSON *it = cJSON_CreateObject();
                cJSON_AddNumberToObject(it, "id", i);
                cJSON_AddStringToObject(it, "name", name);
                cJSON_AddItemToArray(arr, it);
            }
        }
        link_bus_unlock();
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

/* ---- POST /api/apps/open (receta segura punto 7 de la guía 08!) ---- */
static esp_err_t h_apps_open(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    const cJSON *jid = j ? cJSON_GetObjectItem(j, "id") : NULL;
    bool ok = false;

    if (cJSON_IsNumber(jid) && link_bus_lock(6000)) {
        uint8_t idx = (uint8_t)jid->valueint;
        lb_client_t *c = link_bus_client();
        lb_ping_t p = {0};
        if (lb_ping(c, &p) == LB_RES_OK) {
            if (p.app_cargada == idx && p.en_pantalla == 1) {
                ok = true; /* Trampa 6: ya está a la vista, no volver a abrir */
            } else {
                /* Salir hasta 3 veces si hay app en pantalla */
                for (int t = 0; t < 3 && p.en_pantalla == 1; t++) {
                    uint8_t st = 0;
                    (void)lb_app_exit(c, &st);
                    vTaskDelay(pdMS_TO_TICKS(300));
                    (void)lb_ping(c, &p);
                }
                /* Si sigue a 1, está la lista: cerrarla con clic en 450,250 */
                if (p.en_pantalla == 1) {
                    uint8_t pl[6], rsp[16]; int rl = 0;
                    lb_build_mouse_payload(pl, 450, 250, 0, 0); (void)lb_request(c, LB_ORD_MOUSE, pl, 6, rsp, &rl, false);
                    lb_build_mouse_payload(pl, 450, 250, 1, 0); (void)lb_request(c, LB_ORD_MOUSE, pl, 6, rsp, &rl, false);
                    vTaskDelay(pdMS_TO_TICKS(120));
                    lb_build_mouse_payload(pl, 450, 250, 0, 0); (void)lb_request(c, LB_ORD_MOUSE, pl, 6, rsp, &rl, false);
                    vTaskDelay(pdMS_TO_TICKS(300));
                }
                uint8_t st = 0;
                if (lb_app_open(c, idx, &st) == LB_RES_OK) {
                    for (int t = 0; t < 15; t++) {
                        vTaskDelay(pdMS_TO_TICKS(250));
                        if (lb_ping(c, &p) == LB_RES_OK && p.app_cargada == idx && p.en_pantalla == 1) {
                            ok = true;
                            break;
                        }
                    }
                }
            }
        }
        link_bus_unlock();
    }
    if (j) cJSON_Delete(j);
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

static esp_err_t h_apps_exit(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (link_bus_lock(1000)) {
        uint8_t st = 0;
        ok = (lb_app_exit(link_bus_client(), &st) == LB_RES_OK);
        link_bus_unlock();
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

/* ---- GET /api/leido?from=<n> (drena en ráfaga las 8 líneas de LEIDO) ---- */
static esp_err_t h_leido(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    uint32_t from = 0xFFFFFFFFu;
    char q[64] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char v[20] = {0};
        if (httpd_query_key_value(q, "from", v, sizeof(v)) == ESP_OK) {
            from = (uint32_t)strtoul(v, NULL, 10);
        }
    }

    cJSON *res = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(res, "lines");
    uint32_t next_no = from;
    if (link_bus_lock(1500)) {
        lb_client_t *c = link_bus_client();
        for (int i = 0; i < 12; i++) {
            uint8_t st = 0;
            uint32_t out_n = 0;
            char txt[64];
            int rc = lb_leido(c, next_no, &st, &out_n, txt, sizeof(txt));
            if (rc != LB_RES_OK) break;
            if (st == LB_ST_EOF) { next_no = out_n; break; }
            if (st == LB_ST_OK) {
                cJSON *it = cJSON_CreateObject();
                cJSON_AddNumberToObject(it, "n", out_n);
                cJSON_AddStringToObject(it, "t", txt);
                cJSON_AddItemToArray(arr, it);
                next_no = out_n + 1;
            } else break;
        }
        link_bus_unlock();
    }
    cJSON_AddNumberToObject(res, "next", next_no);
    return send_json_obj(req, res);
}

/* ---- POST /api/texto (solo ASCII, NO transmite solo) ---- */
static esp_err_t h_texto(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    const cJSON *jt = j ? cJSON_GetObjectItem(j, "text") : NULL;
    bool ok = false;
    if (cJSON_IsString(jt) && link_bus_lock(1000)) {
        uint8_t clean[63];
        int n = 0;
        for (const char *p = jt->valuestring; *p && n < 63; p++) {
            if ((unsigned char)*p >= 0x20 && (unsigned char)*p <= 0x7E) clean[n++] = (uint8_t)*p;
        }
        if (n > 0) {
            uint8_t rsp[16]; int rl = 0;
            ok = (lb_request(link_bus_client(), LB_ORD_TEXTO, clean, n, rsp, &rl, false) == LB_RES_OK &&
                  rl >= 1 && rsp[0] == LB_ST_OK);
        }
        link_bus_unlock();
    }
    if (j) cJSON_Delete(j);
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

/* ---- POST /api/hid/pad y POST /api/hid/key (Gamepad/Teclado/Dial Web -> LINCE-BUS) ---- */
static esp_err_t h_hid_pad(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (j && link_bus_lock(200)) {
        uint8_t pl[7], rsp[16]; int rl = 0;
        uint8_t  player = (uint8_t)(cJSON_GetObjectItem(j, "p") ? cJSON_GetObjectItem(j, "p")->valueint : 0);
        uint16_t btns   = (uint16_t)(cJSON_GetObjectItem(j, "b") ? cJSON_GetObjectItem(j, "b")->valueint : 0);
        int8_t   lx     = (int8_t)(cJSON_GetObjectItem(j, "lx") ? cJSON_GetObjectItem(j, "lx")->valueint : 0);
        int8_t   ly     = (int8_t)(cJSON_GetObjectItem(j, "ly") ? cJSON_GetObjectItem(j, "ly")->valueint : 0);
        lb_build_pad_payload(pl, player, btns, lx, ly, 0, 0);
        ok = (lb_request(link_bus_client(), LB_ORD_PAD, pl, 7, rsp, &rl, false) == LB_RES_OK);
        link_bus_unlock();
    }
    if (j) cJSON_Delete(j);
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

static esp_err_t h_hid_key(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (j && link_bus_lock(400)) {
        const cJSON *jc = cJSON_GetObjectItem(j, "code");
        const cJSON *jd = cJSON_GetObjectItem(j, "dial");
        uint8_t rsp[16]; int rl = 0;
        if (cJSON_IsNumber(jc)) {
            uint16_t code = (uint16_t)jc->valueint;
            if ((code >= 0x20 && code <= 0x7E) || (code >= 0x0101 && code <= 0x011C)) {
                uint8_t pl[4];
                lb_build_key_payload(pl, code, 0, true);
                ok = (lb_request(link_bus_client(), LB_ORD_KEY, pl, 4, rsp, &rl, false) == LB_RES_OK);
                vTaskDelay(pdMS_TO_TICKS(25));
                lb_build_key_payload(pl, code, 0, false);
                (void)lb_request(link_bus_client(), LB_ORD_KEY, pl, 4, rsp, &rl, false);
            }
        } else if (cJSON_IsNumber(jd)) {
            uint8_t pl[4];
            uint8_t which = (uint8_t)(cJSON_GetObjectItem(j, "which") ? cJSON_GetObjectItem(j, "which")->valueint : 0);
            lb_build_dial_payload(pl, (int16_t)jd->valueint, which);
            ok = (lb_request(link_bus_client(), LB_ORD_DIAL, pl, 4, rsp, &rl, false) == LB_RES_OK);
        }
        link_bus_unlock();
    }
    if (j) cJSON_Delete(j);
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

/* ---- GET /api/sd/ls?dir=... (oculta MOD.DAT / 7300_143.DAT / *.DAT / *.ICM / *.ICF) ---- */
static esp_err_t h_sd_ls(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char dir[48] = {0};
    char q[96] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char raw[64] = {0};
        if (httpd_query_key_value(q, "dir", raw, sizeof(raw)) == ESP_OK) {
            url_decode(dir, sizeof(dir), raw);
        }
    }
    cJSON *res = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(res, "entries");
    bool ok = false;
    if ((dir[0] == '\0' || lb_ruta_permitida(dir)) && link_bus_lock(4000)) {
        lb_client_t *c = link_bus_client();
        for (uint16_t skip = 0; skip < 120; skip++) {
            lb_sd_entry_t e;
            int rc = lb_sd_ls(c, skip, dir, &e);
            if (rc != LB_RES_OK) break;
            ok = true;
            if (e.estado == LB_ST_EOF) break;
            if (e.estado != LB_ST_OK) break;
            /* Ocultar siempre firmware protegido (MOD.DAT / 7300_143.DAT / .DAT / .ICM / .ICF) */
            if (!e.es_dir && !lb_ruta_permitida(e.nombre)) continue;
            cJSON *it = cJSON_CreateObject();
            cJSON_AddStringToObject(it, "name", e.nombre);
            cJSON_AddBoolToObject(it, "dir", e.es_dir != 0);
            cJSON_AddNumberToObject(it, "size", e.tam);
            cJSON_AddItemToArray(arr, it);
        }
        link_bus_unlock();
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

/* ---- GET /api/sd/download?path=... (streaming seguro, bloquea mod.dat/7300_143.dat) ---- */
static esp_err_t sd_download_job(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char path[48] = {0};
    char q[128] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        char raw[64] = {0};
        if (httpd_query_key_value(q, "path", raw, sizeof(raw)) == ESP_OK) {
            url_decode(path, sizeof(path), raw);
        }
    }
    if (!path[0] || !lb_ruta_permitida(path)) {
        httpd_resp_set_status(req, "403 Forbidden");
        return httpd_resp_sendstr(req, "Archivo protegido o ruta no permitida");
    }

    if (!link_bus_lock(15000)) {
        return httpd_resp_send_500(req);
    }
    lb_client_t *c = link_bus_client();
    uint8_t st0 = 0; uint32_t fsz = 0, fcrc = 0;
    int s_rc = lb_sd_stat(c, path, &st0, &fsz, &fcrc);
    if (s_rc != LB_RES_OK) {
        link_bus_unlock();
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "Radio o LINCE-BUS no conectado");
    }
    if (st0 == LB_ST_NOENT) {
        link_bus_unlock();
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "Archivo no encontrado en SD");
    }

    httpd_resp_set_type(req, "application/octet-stream");
    char disp[96];
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", path);
    httpd_resp_set_hdr(req, "Content-Disposition", disp);

    char szh[16];
    snprintf(szh, sizeof(szh), "%" PRIu32, fsz);
    httpd_resp_set_hdr(req, "X-File-Size", szh);

    uint32_t off = 0;
    uint8_t buf[LB_SD_READ_MAX];
    bool ok = true;
    for (uint32_t k = 1; off < fsz; k++) {
        uint8_t st = 0;
        int got = 0;
        int rc = lb_sd_read_chunk(c, path, off, LB_SD_READ_MAX, &st, buf, &got);
        if (rc != LB_RES_OK || st != LB_ST_OK || got <= 0) { ok = false; break; }
        if (httpd_resp_send_chunk(req, (const char *)buf, got) != ESP_OK) { ok = false; break; }
        off += (uint32_t)got;
        if (k % 8 == 0) {                        /* se suelta el bus: la pantalla y los medidores siguen vivos */
            link_bus_unlock();
            vTaskDelay(pdMS_TO_TICKS(4));
            if (!link_bus_lock(15000)) return ESP_FAIL;
        }
    }
    link_bus_unlock();
    if (!ok) { ESP_LOGW(TAG, "Descarga cortada: %s, %" PRIu32 " de %" PRIu32, path, off, fsz); return ESP_FAIL; }
    return httpd_resp_send_chunk(req, NULL, 0);
}
static esp_err_t h_sd_download(httpd_req_t *req) { return check_auth(req) ? run_slow(req, sd_download_job) : ESP_OK; }

/* ---- POST /api/sd/adif/append (añade un registro ADIF a LINCELOG.ADI o archivo .ADI en la SD vía LINCE-BUS 0x22) ---- */
static bool is_adif_filename(const char *p)
{
    if (!p || !p[0] || !lb_ruta_permitida(p)) return false;
    size_t len = strlen(p);
    if (len < 5 || len > 34) return false;
    const char *dot = strrchr(p, '.');
    if (!dot) return false;
    return (strcasecmp(dot, ".adi") == 0 || strcasecmp(dot, ".adif") == 0);
}

static esp_err_t sd_adif_append_job(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    if (!j) {
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "bad_json");
        return send_json_obj(req, res);
    }

    const cJSON *jf  = cJSON_GetObjectItem(j, "file");
    const cJSON *jrc = cJSON_GetObjectItem(j, "record");
    const cJSON *jov = cJSON_GetObjectItem(j, "overwrite");
    const char *file = (cJSON_IsString(jf) && jf->valuestring[0]) ? jf->valuestring : "LINCELOG.ADI";
    const char *rec  = cJSON_IsString(jrc) ? jrc->valuestring : NULL;
    bool overwrite   = cJSON_IsTrue(jov);

    if (!is_adif_filename(file)) {
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "forbidden_file");
        return send_json_obj(req, res);
    }
    if (!rec || strlen(rec) < 10 || strlen(rec) > 1024 ||
        (!strstr(rec, "<EOR>") && !strstr(rec, "<eor>"))) {
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "invalid_adif_record");
        return send_json_obj(req, res);
    }

    size_t rec_len = strlen(rec);
    static const char LINCE_ADIF_HDR[] =
        "LINCE 7300\r\n<ADIF_VER:5>3.1.4 <PROGRAMID:10>LINCE-7300 <EOH>\r\n";

    if (!link_bus_lock(15000)) {
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "bus_busy");
        return send_json_obj(req, res);
    }

    lb_client_t *c = link_bus_client();
    uint8_t st0 = 0; uint32_t old_sz = 0, old_crc = 0;
    int s_rc = lb_sd_stat(c, file, &st0, &old_sz, &old_crc);
    if (s_rc != LB_RES_OK) {
        link_bus_unlock();
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "radio_offline");
        return send_json_obj(req, res);
    }

    bool has_existing = (!overwrite && st0 == LB_ST_OK && old_sz > 0);
    if (has_existing && old_sz > 1048576u) {
        link_bus_unlock();
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "file_too_large");
        return send_json_obj(req, res);
    }

    size_t base_len = has_existing ? old_sz : strlen(LINCE_ADIF_HDR);
    size_t cap = base_len + rec_len + 16u;
    uint8_t *buf = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) buf = malloc(cap);
    if (!buf) {
        link_bus_unlock();
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "no_mem");
        return send_json_obj(req, res);
    }

    uint32_t cur_len = 0;
    bool read_ok = true;
    if (has_existing) {
        while (cur_len < old_sz) {
            uint8_t rst = 0;
            int got = 0;
            uint8_t ask = (uint8_t)((old_sz - cur_len > LB_SD_READ_MAX) ? LB_SD_READ_MAX : (old_sz - cur_len));
            int rc = lb_sd_read_chunk(c, file, cur_len, ask, &rst, buf + cur_len, &got);
            if (rc != LB_RES_OK) { read_ok = false; break; }
            if (rst != LB_ST_OK || got <= 0) break;
            cur_len += (uint32_t)got;
        }
        if (cur_len != old_sz) read_ok = false;      /* leído a medias: escribirlo recortaría el log */
    } else {
        memcpy(buf, LINCE_ADIF_HDR, strlen(LINCE_ADIF_HDR));
        cur_len = (uint32_t)strlen(LINCE_ADIF_HDR);
    }

    if (!read_ok) {
        free(buf);
        link_bus_unlock();
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "sd_read_failed");
        return send_json_obj(req, res);
    }

    /* Asegurar salto de línea limpio antes del nuevo registro */
    if (cur_len > 0 && buf[cur_len - 1] != '\n') {
        buf[cur_len++] = '\r';
        buf[cur_len++] = '\n';
    }
    memcpy(buf + cur_len, rec, rec_len);
    cur_len += (uint32_t)rec_len;
    if (cur_len > 0 && buf[cur_len - 1] != '\n') {
        buf[cur_len++] = '\r';
        buf[cur_len++] = '\n';
    }

    uint8_t wst = 0;
    int wrc = lb_sd_write_file(c, file, buf, cur_len, &wst);
    free(buf);
    link_bus_unlock();

    bool ok = (wrc == LB_RES_OK && wst == LB_ST_OK);
    cJSON_AddBoolToObject(res, "ok", ok);
    cJSON_AddStringToObject(res, "file", file);
    cJSON_AddNumberToObject(res, "size", cur_len);
    cJSON_AddNumberToObject(res, "sd_status", wst);
    if (!ok) cJSON_AddStringToObject(res, "err", "sd_write_failed");
    cJSON_Delete(j);
    return send_json_obj(req, res);
}

static esp_err_t h_sd_adif_append(httpd_req_t *req) { return check_auth(req) ? run_slow(req, sd_adif_append_job) : ESP_OK; }

/* ---- GET /api/cluster/spots y POST /api/cluster/config ---- */
static esp_err_t h_cluster_spots(httpd_req_t *req)
{
    char *buf = heap_caps_malloc(24576, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) buf = malloc(12288);
    if (!buf) return httpd_resp_send_500(req);
    size_t cap = heap_caps_get_allocated_size(buf);
    size_t n = link_cluster_format_json(buf, cap, 120);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_send(req, buf, (ssize_t)n);
    free(buf);
    return err;
}

static esp_err_t h_cluster_config(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    if (j) {
        const cJSON *nm = cJSON_GetObjectItem(j, "nodes_mask");
        const cJSON *en = cJSON_GetObjectItem(j, "en");
        const cJSON *ho = cJSON_GetObjectItem(j, "host");
        const cJSON *pt = cJSON_GetObjectItem(j, "port");
        const cJSON *ca = cJSON_GetObjectItem(j, "call");
        if (cJSON_IsNumber(nm)) {
            link_cluster_set_nodes((uint8_t)nm->valueint,
                                   cJSON_IsString(ho) ? ho->valuestring : NULL,
                                   cJSON_IsNumber(pt) ? (uint16_t)pt->valueint : 0,
                                   cJSON_IsString(ca) ? ca->valuestring : NULL);
        } else {
            link_cluster_set_config(cJSON_IsTrue(en),
                                    cJSON_IsString(ho) ? ho->valuestring : NULL,
                                    cJSON_IsNumber(pt) ? (uint16_t)pt->valueint : 0,
                                    cJSON_IsString(ca) ? ca->valuestring : NULL);
        }
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", true);
    } else {
        cJSON_AddBoolToObject(res, "ok", false);
    }
    return send_json_obj(req, res);
}

/* ---- POST /api/scope/enable, POST /api/scope/config y POST /api/omnishack/config ---- */
static esp_err_t h_scope_enable(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool en = j && cJSON_IsTrue(cJSON_GetObjectItem(j, "en"));
    esp_err_t err = link_scope_set_enabled(en);
    if (j) cJSON_Delete(j);
    cJSON_AddBoolToObject(res, "ok", err == ESP_OK);
    return send_json_obj(req, res);
}

static esp_err_t h_scope_config(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (j) {
        const cJSON *v;
        if ((v = cJSON_GetObjectItem(j, "en")) && cJSON_IsBool(v)) {
            ok = (link_scope_set_enabled(cJSON_IsTrue(v)) == ESP_OK) || ok;
        }
        if ((v = cJSON_GetObjectItem(j, "mode")) && cJSON_IsNumber(v)) {
            ok = (link_scope_set_mode((uint8_t)v->valueint) == ESP_OK) || ok;
        }
        if ((v = cJSON_GetObjectItem(j, "span")) && cJSON_IsNumber(v)) {
            ok = (link_scope_set_span((uint32_t)v->valuedouble) == ESP_OK) || ok;
        }
        if ((v = cJSON_GetObjectItem(j, "ref_x10")) && cJSON_IsNumber(v)) {
            ok = (link_scope_set_ref((int16_t)v->valueint) == ESP_OK) || ok;
        }
        if ((v = cJSON_GetObjectItem(j, "hold")) && cJSON_IsBool(v)) {
            ok = (link_scope_set_hold(cJSON_IsTrue(v)) == ESP_OK) || ok;
        }
        cJSON_Delete(j);
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

static esp_err_t h_omnishack_config(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    if (j) {
        const cJSON *en = cJSON_GetObjectItem(j, "en");
        const cJSON *ip = cJSON_GetObjectItem(j, "ip");
        const cJSON *pt = cJSON_GetObjectItem(j, "port");
        link_scope_set_omnishack(cJSON_IsTrue(en),
                                 cJSON_IsString(ip) ? ip->valuestring : NULL,
                                 cJSON_IsNumber(pt) ? (uint16_t)pt->valueint : 50010);
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", true);
    } else {
        cJSON_AddBoolToObject(res, "ok", false);
    }
    return send_json_obj(req, res);
}

/* ---- SNTP + Sincronización Reloj IC-7300 (CI-V 1A 05 00 94 / 95) ---- */
static volatile bool s_time_sync_pending = false;
static int           s_time_sync_offset_min = 0;

static void exact_time_sync_task(void *arg)
{
    (void)arg;
    /* Esperar hasta el segundo :00 exacto (máx. 62 s) para clavar el RTC de la IC-7300 a ±50 ms */
    for (int i = 0; i < 1240 && s_time_sync_pending; i++) {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        if ((tv.tv_sec % 60) == 0 && tv.tv_usec < 120000) {
            time_t adj = tv.tv_sec + (time_t)s_time_sync_offset_min * 60;
            struct tm tm_v;
            gmtime_r(&adj, &tm_v);
            if (link_bus_lock(1500)) {
                int r = link_civ_set_datetime((uint16_t)(tm_v.tm_year + 1900),
                                              (uint8_t)(tm_v.tm_mon + 1),
                                              (uint8_t)tm_v.tm_mday,
                                              (uint8_t)tm_v.tm_hour,
                                              (uint8_t)tm_v.tm_min);
                link_bus_unlock();
                ESP_LOGI(TAG, "SNTP->IC7300 exact :00 sync %04d-%02d-%02d %02d:%02d (r=%d)",
                         tm_v.tm_year + 1900, tm_v.tm_mon + 1, tm_v.tm_mday, tm_v.tm_hour, tm_v.tm_min, r);
            }
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    s_time_sync_pending = false;
    vTaskDelete(NULL);
}

static esp_err_t h_time_status(httpd_req_t *req)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    bool ntp_ok = (tv.tv_sec > 1700000000L);
    struct tm tm_utc;
    gmtime_r(&tv.tv_sec, &tm_utc);

    char ntp_iso[80] = "NO_SYNC";
    if (ntp_ok) {
        snprintf(ntp_iso, sizeof(ntp_iso), "%04d-%02d-%02d %02d:%02d:%02d UTC",
                 tm_utc.tm_year + 1900, tm_utc.tm_mon + 1, tm_utc.tm_mday,
                 tm_utc.tm_hour, tm_utc.tm_min, tm_utc.tm_sec);
    }

    uint16_t ry = 0; uint8_t rm = 0, rd = 0, rh = 0, rmi = 0;
    bool rig_ok = false;
    if (link_bus_lock(500)) {
        rig_ok = (link_civ_query_datetime(&ry, &rm, &rd, &rh, &rmi) == 1);
        link_bus_unlock();
    }
    char rig_iso[32] = "--";
    if (rig_ok) {
        snprintf(rig_iso, sizeof(rig_iso), "%04u-%02u-%02u %02u:%02u",
                 (unsigned)ry, (unsigned)rm, (unsigned)rd, (unsigned)rh, (unsigned)rmi);
    }

    cJSON *res = cJSON_CreateObject();
    cJSON_AddBoolToObject(res, "ok", true);
    cJSON_AddBoolToObject(res, "ntp_ok", ntp_ok);
    cJSON_AddStringToObject(res, "ntp_utc", ntp_iso);
    cJSON_AddBoolToObject(res, "rig_ok", rig_ok);
    cJSON_AddStringToObject(res, "rig_time", rig_iso);
    cJSON_AddBoolToObject(res, "exact_pending", s_time_sync_pending);
    return send_json_obj(req, res);
}

static esp_err_t h_time_sync(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool exact = j && cJSON_IsTrue(cJSON_GetObjectItem(j, "exact"));
    int off_min = (j && cJSON_IsNumber(cJSON_GetObjectItem(j, "offset_min")))
                  ? cJSON_GetObjectItem(j, "offset_min")->valueint : 0;
    if (j) cJSON_Delete(j);

    struct timeval tv;
    gettimeofday(&tv, NULL);
    if (tv.tv_sec < 1700000000L) {
        cJSON_AddBoolToObject(res, "ok", false);
        cJSON_AddStringToObject(res, "err", "ntp_not_synced");
        return send_json_obj(req, res);
    }

    if (exact) {
        s_time_sync_offset_min = off_min;
        if (!s_time_sync_pending) {
            s_time_sync_pending = true;
            xTaskCreatePinnedToCore(exact_time_sync_task, "ntp_sync", 3072, NULL, 6, NULL, 0);
        }
        cJSON_AddBoolToObject(res, "ok", true);
        cJSON_AddBoolToObject(res, "pending", true);
        cJSON_AddNumberToObject(res, "wait_s", (double)(60 - (tv.tv_sec % 60)));
        return send_json_obj(req, res);
    }

    time_t adj = tv.tv_sec + (time_t)off_min * 60;
    struct tm tm_v;
    gmtime_r(&adj, &tm_v);
    int r = 0;
    if (link_bus_lock(1200)) {
        r = link_civ_set_datetime((uint16_t)(tm_v.tm_year + 1900),
                                  (uint8_t)(tm_v.tm_mon + 1),
                                  (uint8_t)tm_v.tm_mday,
                                  (uint8_t)tm_v.tm_hour,
                                  (uint8_t)tm_v.tm_min);
        link_bus_unlock();
    }
    cJSON_AddBoolToObject(res, "ok", r == 1);
    char synced[80];
    snprintf(synced, sizeof(synced), "%04d-%02d-%02d %02d:%02d",
             tm_v.tm_year + 1900, tm_v.tm_mon + 1, tm_v.tm_mday, tm_v.tm_hour, tm_v.tm_min);
    cJSON_AddStringToObject(res, "synced", synced);
    return send_json_obj(req, res);
}

/* ---- 16 Memorias Rápidas Persistentes en NVS (estilo ShackCore) ---- */
#define NVS_MEM_NS "lincemem"
#define NUM_MEM_CH 16

typedef struct {
    uint64_t freq;
    char     mode[8];
    uint8_t  filt;
    char     label[20];
} link_mem_ch_t;

static link_mem_ch_t s_mems[NUM_MEM_CH] = {
    {  3573000ULL, "USB-D", 1, "80m FT8" },
    {  3700000ULL, "LSB",   2, "80m SSB EA" },
    {  7025000ULL, "CW",    2, "40m CW DX" },
    {  7074000ULL, "USB-D", 1, "40m FT8" },
    {  7100000ULL, "LSB",   2, "40m SSB EA" },
    {  7160000ULL, "LSB",   2, "40m QSO" },
    { 10136000ULL, "USB-D", 1, "30m FT8" },
    { 14025000ULL, "CW",    2, "20m CW DX" },
    { 14074000ULL, "USB-D", 1, "20m FT8" },
    { 14100000ULL, "CW",    2, "20m NCDXF" },
    { 14200000ULL, "USB",   2, "20m DX SSB" },
    { 14300000ULL, "USB",   2, "20m MM Net" },
    { 18100000ULL, "USB-D", 1, "17m FT8" },
    { 21074000ULL, "USB-D", 1, "15m FT8" },
    { 21250000ULL, "USB",   2, "15m DX SSB" },
    { 28450000ULL, "USB",   2, "10m DX SSB" },
};

static void mems_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_MEM_NS, NVS_READONLY, &h) != ESP_OK) return;
    size_t sz = sizeof(s_mems);
    (void)nvs_get_blob(h, "ch16", s_mems, &sz);
    nvs_close(h);
}

static void mems_nvs_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_MEM_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "ch16", s_mems, sizeof(s_mems));
    nvs_commit(h);
    nvs_close(h);
}

static esp_err_t h_memories_get(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *res = cJSON_CreateObject();
    cJSON_AddBoolToObject(res, "ok", true);
    cJSON *arr = cJSON_AddArrayToObject(res, "mems");
    for (int i = 0; i < NUM_MEM_CH; i++) {
        cJSON *it = cJSON_CreateObject();
        cJSON_AddNumberToObject(it, "ch", i);
        cJSON_AddNumberToObject(it, "freq", (double)s_mems[i].freq);
        cJSON_AddStringToObject(it, "mode", s_mems[i].mode);
        cJSON_AddNumberToObject(it, "filt", s_mems[i].filt);
        cJSON_AddStringToObject(it, "label", s_mems[i].label);
        cJSON_AddItemToArray(arr, it);
    }
    return send_json_obj(req, res);
}

static esp_err_t h_memories_set(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (j) {
        const cJSON *jch = cJSON_GetObjectItem(j, "ch");
        const cJSON *jf  = cJSON_GetObjectItem(j, "freq");
        const cJSON *jm  = cJSON_GetObjectItem(j, "mode");
        const cJSON *jfl = cJSON_GetObjectItem(j, "filt");
        const cJSON *jlb = cJSON_GetObjectItem(j, "label");
        if (cJSON_IsNumber(jch) && jch->valueint >= 0 && jch->valueint < NUM_MEM_CH &&
            cJSON_IsNumber(jf) && jf->valuedouble >= 30000.0 && jf->valuedouble <= 74800000.0) {
            int idx = jch->valueint;
            s_mems[idx].freq = (uint64_t)jf->valuedouble;
            if (cJSON_IsString(jm) && jm->valuestring[0]) {
                strncpy(s_mems[idx].mode, jm->valuestring, sizeof(s_mems[idx].mode) - 1);
                s_mems[idx].mode[sizeof(s_mems[idx].mode) - 1] = '\0';
            }
            s_mems[idx].filt = (cJSON_IsNumber(jfl) && jfl->valueint >= 1 && jfl->valueint <= 3)
                               ? (uint8_t)jfl->valueint : 2;
            if (cJSON_IsString(jlb)) {
                strncpy(s_mems[idx].label, jlb->valuestring, sizeof(s_mems[idx].label) - 1);
                s_mems[idx].label[sizeof(s_mems[idx].label) - 1] = '\0';
            }
            mems_nvs_save();
            ok = true;
        }
        cJSON_Delete(j);
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

/* ---- POST /api/cli (Consola CLI completa en el navegador) ---- */
static esp_err_t h_cli(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    const cJSON *jc = j ? cJSON_GetObjectItem(j, "cmd") : NULL;
    if (cJSON_IsString(jc) && jc->valuestring[0]) {
        char cmd[220];
        strncpy(cmd, jc->valuestring, sizeof(cmd) - 1);
        cmd[sizeof(cmd) - 1] = '\0';
        char *out = calloc(1, 4096);
        if (out) {
            link_cli_exec_capture(cmd, out, 4096);
            cJSON_AddBoolToObject(res, "ok", true);
            cJSON_AddStringToObject(res, "out", out);
            free(out);
        } else {
            cJSON_AddBoolToObject(res, "ok", false);
        }
    } else {
        cJSON_AddBoolToObject(res, "ok", false);
    }
    if (j) cJSON_Delete(j);
    return send_json_obj(req, res);
}

/* ---- POST /api/config (ajustes rápidos Radio, HID, Locator SITIO, Password) ---- */
static esp_err_t h_config(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    if (j) {
        const cJSON *v;
        if ((v = cJSON_GetObjectItem(j, "port")) && cJSON_IsString(v)) {
            link_set_port(strcmp(v->valuestring, "remote") == 0 ? LINK_PORT_REMOTE : LINK_PORT_USB);
        }
        if ((v = cJSON_GetObjectItem(j, "baud")) && cJSON_IsNumber(v)) link_set_baud((uint32_t)v->valueint);
        if ((v = cJSON_GetObjectItem(j, "addr")) && cJSON_IsNumber(v)) link_set_radio_addr((uint8_t)v->valueint);
        if ((v = cJSON_GetObjectItem(j, "txinv")) && cJSON_IsBool(v)) link_set_tx_inv(cJSON_IsTrue(v));
        if ((v = cJSON_GetObjectItem(j, "remote_mask")) && cJSON_IsNumber(v)) link_remote_set_mask((uint8_t)v->valueint);
        if ((v = cJSON_GetObjectItem(j, "hid_en")) && cJSON_IsBool(v)) link_hid_set_enabled(cJSON_IsTrue(v));
        if ((v = cJSON_GetObjectItem(j, "hid_sens")) && cJSON_IsNumber(v)) link_hid_set_sens((uint8_t)v->valueint);
        if ((v = cJSON_GetObjectItem(j, "hid_layout")) && cJSON_IsString(v)) {
            link_hid_set_layout(strcmp(v->valuestring, "en") == 0 ? HID_LAYOUT_EN : HID_LAYOUT_ES);
        }
        if ((v = cJSON_GetObjectItem(j, "locator")) && cJSON_IsString(v) && link_bus_lock(1000)) {
            uint8_t st = 0;
            (void)lb_sitio_locator(link_bus_client(), v->valuestring, &st);
            link_bus_unlock();
        }
        if ((v = cJSON_GetObjectItem(j, "new_pass")) && cJSON_IsString(v)) {
            if (link_web_set_password(v->valuestring) != ESP_OK) {
                cJSON_Delete(j);
                cJSON_AddBoolToObject(res, "ok", false);
                cJSON_AddStringToObject(res, "err", "bad_pass_len");
                return send_json_obj(req, res);
            }
        }
        cJSON_Delete(j);
        cJSON_AddBoolToObject(res, "ok", true);
    } else {
        cJSON_AddBoolToObject(res, "ok", false);
    }
    return send_json_obj(req, res);
}

/* ---- WebSocket /ws (cascada 0x27 binaria + gamepad rápido) ---- */
static esp_err_t h_ws(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    if (req->method == HTTP_GET) {
        ws_add_fd(req->handle, fd);
        ESP_LOGI(TAG, "WebSocket conectado (fd=%d, total=%d)", fd, ws_count_clients());
        return ESP_OK;
    }
    httpd_ws_frame_t pkt = { .type = HTTPD_WS_TYPE_TEXT };
    if (httpd_ws_recv_frame(req, &pkt, 0) != ESP_OK) {
        ws_del_fd(fd);
        return ESP_OK;
    }
    if (pkt.type == HTTPD_WS_TYPE_CLOSE) {
        ws_del_fd(fd);
        return ESP_OK;
    }
    if (pkt.len == 0 || pkt.len > 256) {
        return ESP_OK;
    }
    uint8_t buf[260];
    pkt.payload = buf;
    if (httpd_ws_recv_frame(req, &pkt, pkt.len) == ESP_OK && pkt.type == HTTPD_WS_TYPE_TEXT) {
        buf[pkt.len] = '\0';
        ws_add_fd(req->handle, fd);
        if (strcmp((const char *)buf, "ping") == 0) return ESP_OK;
        /* Permite recibir gamepad rápido por WS: {"t":"pad","tk":"...","p":0,"b":16,"lx":0,"ly":0} */
        cJSON *j = cJSON_Parse((const char *)buf);
        if (j) {
            const cJSON *t = cJSON_GetObjectItem(j, "t");
            const cJSON *tk = cJSON_GetObjectItem(j, "tk");
            if (cJSON_IsString(t) && strcmp(t->valuestring, "pad") == 0 &&
                cJSON_IsString(tk) && s_token[0] && strcmp(tk->valuestring, s_token) == 0) {
                if (link_bus_lock(40)) {
                    uint8_t pl[7], rsp[16]; int rl = 0;
                    uint8_t  p  = (uint8_t)(cJSON_GetObjectItem(j, "p") ? cJSON_GetObjectItem(j, "p")->valueint : 0);
                    uint16_t b  = (uint16_t)(cJSON_GetObjectItem(j, "b") ? cJSON_GetObjectItem(j, "b")->valueint : 0);
                    int8_t   lx = (int8_t)(cJSON_GetObjectItem(j, "lx") ? cJSON_GetObjectItem(j, "lx")->valueint : 0);
                    int8_t   ly = (int8_t)(cJSON_GetObjectItem(j, "ly") ? cJSON_GetObjectItem(j, "ly")->valueint : 0);
                    lb_build_pad_payload(pl, p, b, lx, ly, 0, 0);
                    (void)lb_request(link_bus_client(), LB_ORD_PAD, pl, 7, rsp, &rl, false);
                    link_bus_unlock();
                }
            } else if (cJSON_IsString(t) && strcmp(t->valuestring, "qsy") == 0 &&
                       cJSON_IsString(tk) && s_token[0] && strcmp(tk->valuestring, s_token) == 0) {
                const cJSON *jf = cJSON_GetObjectItem(j, "f");
                if (cJSON_IsNumber(jf) && link_bus_lock(80)) {
                    (void)link_civ_set_freq_hz((uint64_t)jf->valuedouble);
                    link_bus_unlock();
                }
            }
            cJSON_Delete(j);
        }
    }
    return ESP_OK;
}

/* ---- POST /api/tx/arm & /api/tx/ptt (Interlock Seguridad RF + Watchdog 1.5s + TOT) ---- */
static esp_err_t h_tx_arm(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (j) {
        const cJSON *ja = cJSON_GetObjectItem(j, "arm");
        const cJSON *jc = cJSON_GetObjectItem(j, "confirm");
        const cJSON *jt = cJSON_GetObjectItem(j, "tot");
        uint16_t tot = (cJSON_IsNumber(jt) && jt->valueint >= 15 && jt->valueint <= 300) ? (uint16_t)jt->valueint : 60;
        if (cJSON_IsBool(ja)) {
            if (cJSON_IsTrue(ja)) {
                if (strcmp(s_pass, DEFAULT_PASS) == 0) {
                    cJSON_AddStringToObject(res, "err", "default_password");
                } else if (cJSON_IsString(jc) && strcmp(jc->valuestring, "DUMMY_LOAD") == 0) {
                    link_audio_set_tx_armed(true, tot);
                    ok = true;
                } else {
                    cJSON_AddStringToObject(res, "err", "confirm_required");
                }
            } else {
                link_audio_set_tx_armed(false, tot);
                ok = true;
            }
        }
        cJSON_Delete(j);
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    cJSON_AddBoolToObject(res, "tx_armed", link_audio_is_tx_armed());
    return send_json_obj(req, res);
}

static esp_err_t h_tx_ptt(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (j) {
        const cJSON *jp = cJSON_GetObjectItem(j, "ptt");
        if (cJSON_IsBool(jp)) {
            bool want = cJSON_IsTrue(jp);
            if (want && !link_audio_is_tx_armed()) {
                cJSON_AddStringToObject(res, "err", "tx_blocked");
            } else {
                ok = (link_audio_set_ptt(want) == ESP_OK);
            }
        }
        cJSON_Delete(j);
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    cJSON_AddBoolToObject(res, "ptt", link_audio_is_ptt_active());
    return send_json_obj(req, res);
}

static esp_err_t h_sdr_tune(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (j) {
        const cJSON *v;
        if ((v = cJSON_GetObjectItem(j, "ppm")) && cJSON_IsNumber(v))    { link_rtlsdr_set_ppm((int32_t)v->valueint); ok = true; }
        if ((v = cJSON_GetObjectItem(j, "offset")) && cJSON_IsNumber(v)) { link_rtlsdr_set_offset((int32_t)v->valuedouble); ok = true; }
        if ((v = cJSON_GetObjectItem(j, "ds")) && cJSON_IsNumber(v))     { link_rtlsdr_set_direct_sampling((uint8_t)v->valueint); ok = true; }
        if ((v = cJSON_GetObjectItem(j, "rate")) && cJSON_IsNumber(v))   { link_rtlsdr_set_sample_rate((uint32_t)v->valuedouble); ok = true; }
        if ((v = cJSON_GetObjectItem(j, "demod")) && cJSON_IsNumber(v))  { link_rtlsdr_set_demod((uint8_t)v->valueint); ok = true; }
        if ((v = cJSON_GetObjectItem(j, "bw")) && cJSON_IsNumber(v))     { link_rtlsdr_set_bw((uint32_t)v->valuedouble); ok = true; }
        if ((v = cJSON_GetObjectItem(j, "freq")) && cJSON_IsNumber(v))   { ok = (link_rtlsdr_set_freq((uint32_t)v->valuedouble) == ESP_OK) || ok; }
        if ((v = cJSON_GetObjectItem(j, "gain")) && cJSON_IsNumber(v))   { link_rtlsdr_set_gain((int32_t)v->valueint); ok = true; }
        if ((v = cJSON_GetObjectItem(j, "bias_t")) && cJSON_IsBool(v))   { link_rtlsdr_set_bias_t(cJSON_IsTrue(v)); ok = true; }
        cJSON_Delete(j);
    }
    link_rtlsdr_status_t st; link_rtlsdr_get_status(&st);
    cJSON_AddBoolToObject(res, "ok", ok);
    cJSON_AddNumberToObject(res, "freq", st.freq_hz);
    cJSON_AddNumberToObject(res, "tuned", st.tuned_hz);
    cJSON_AddNumberToObject(res, "rate", st.sample_rate);
    cJSON_AddNumberToObject(res, "bw", st.bw_hz);
    cJSON_AddNumberToObject(res, "demod", st.demod);
    cJSON_AddNumberToObject(res, "gain", st.gain_tenth_db);
    cJSON_AddNumberToObject(res, "ppm", st.ppm);
    cJSON_AddNumberToObject(res, "offset", st.offset_hz);
    cJSON_AddBoolToObject(res, "bias_t", st.bias_t);
    cJSON_AddNumberToObject(res, "ds", st.direct_sampling);
    return send_json_obj(req, res);
}

/* ---- GET /api/wifi/scan, GET /api/wifi/saved, POST /api/wifi/config ---- */
static esp_err_t h_wifi_scan(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    link_wifi_scan_item_t items[LINK_WIFI_MAX_SCAN];
    int n = link_wifi_scan_sync(items, LINK_WIFI_MAX_SCAN);
    cJSON *res = cJSON_CreateObject();
    cJSON_AddBoolToObject(res, "ok", true);
    cJSON *arr = cJSON_AddArrayToObject(res, "aps");
    for (int i = 0; i < n; i++) {
        cJSON *it = cJSON_CreateObject();
        cJSON_AddStringToObject(it, "ssid", items[i].ssid);
        cJSON_AddNumberToObject(it, "rssi", items[i].rssi);
        cJSON_AddNumberToObject(it, "ch", items[i].ch);
        cJSON_AddBoolToObject(it, "auth", items[i].auth != 0);
        cJSON_AddItemToArray(arr, it);
    }
    return send_json_obj(req, res);
}

static esp_err_t h_wifi_saved(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char ssids[LINK_WIFI_MAX_SAVED][33];
    int n = link_wifi_get_saved_list(ssids);
    cJSON *res = cJSON_CreateObject();
    cJSON_AddBoolToObject(res, "ok", true);
    cJSON *arr = cJSON_AddArrayToObject(res, "saved");
    for (int i = 0; i < n; i++) cJSON_AddItemToArray(arr, cJSON_CreateString(ssids[i]));
    return send_json_obj(req, res);
}

static esp_err_t h_wifi_config(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    bool ok = false;
    if (j) {
        const cJSON *v;
        if ((v = cJSON_GetObjectItem(j, "mode")) && cJSON_IsNumber(v)) {
            ok = (link_wifi_set_mode((link_wifi_mode_t)v->valueint) == ESP_OK);
        }
        if ((v = cJSON_GetObjectItem(j, "ap_pass")) && cJSON_IsString(v)) {
            const cJSON *js = cJSON_GetObjectItem(j, "ap_ssid");
            ok = (link_wifi_set_ap_config(cJSON_IsString(js) ? js->valuestring : NULL, v->valuestring) == ESP_OK);
        }
        if ((v = cJSON_GetObjectItem(j, "add_ssid")) && cJSON_IsString(v)) {
            const cJSON *jp = cJSON_GetObjectItem(j, "add_pass");
            ok = (link_wifi_save_network(v->valuestring, cJSON_IsString(jp) ? jp->valuestring : "") == ESP_OK);
        }
        if ((v = cJSON_GetObjectItem(j, "del_idx")) && cJSON_IsNumber(v)) {
            ok = (link_wifi_delete_network(v->valueint) == ESP_OK);
        }
        cJSON_Delete(j);
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    return send_json_obj(req, res);
}

/* ---- POST /api/net/test (Prueba puente HTTPS + Reader del ESP32-S3 para LINCE-7300) ---- */
static esp_err_t h_net_test(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    cJSON *res = cJSON_CreateObject();
    const char *url = (j && cJSON_IsString(cJSON_GetObjectItem(j, "url")))
                      ? cJSON_GetObjectItem(j, "url")->valuestring
                      : "https://services.swpc.noaa.gov/products/summary/10cm-flux.json";
    bool reader = (j && cJSON_IsBool(cJSON_GetObjectItem(j, "reader")))
                  ? cJSON_IsTrue(cJSON_GetObjectItem(j, "reader")) : false;
    char *buf = heap_caps_calloc(1, 2048, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    int hst = 0;
    int n = buf ? link_net_http_fetch_sync(url, reader, buf, 2048, &hst) : -1;
    cJSON_AddBoolToObject(res, "ok", n >= 0);
    cJSON_AddBoolToObject(res, "inet_ok", link_net_is_internet_ok());
    cJSON_AddNumberToObject(res, "http_status", hst);
    cJSON_AddNumberToObject(res, "bytes", n >= 0 ? n : 0);
    if (buf && n >= 0) {
        if (n > 512) buf[512] = '\0';
        cJSON_AddStringToObject(res, "preview", buf);
    }
    free(buf);
    if (j) cJSON_Delete(j);
    return send_json_obj(req, res);
}

/* ---- WebSocket /ws/audio (Bidireccional PCM16 16 kHz) ---- */
static esp_err_t h_ws_audio(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    if (req->method == HTTP_GET) {
        aud_ws_del(fd);
        if (!is_req_authed(req)) { ESP_LOGW(TAG, "WS Audio sin clave: cerrado"); return ESP_FAIL; }
        aud_ws_add(req->handle, fd);
        ESP_LOGI(TAG, "WS Audio conectado (fd=%d, total=%d)", fd, aud_ws_count());
        return ESP_OK;
    }
    if (!aud_ws_has(fd)) return ESP_FAIL;       /* no entró con clave, o se cerró la sesión */
    httpd_ws_frame_t pkt = { .type = HTTPD_WS_TYPE_BINARY };
    if (httpd_ws_recv_frame(req, &pkt, 0) != ESP_OK) {
        aud_ws_del(fd);
        return ESP_OK;
    }
    if (pkt.type == HTTPD_WS_TYPE_CLOSE) {
        aud_ws_del(fd);
        return ESP_OK;
    }
    if (pkt.len == 0 || pkt.len > 1400) return ESP_OK;

    uint8_t *buf = malloc(pkt.len + 1);
    if (!buf) return ESP_OK;
    pkt.payload = buf;
    if (httpd_ws_recv_frame(req, &pkt, pkt.len) == ESP_OK) {
        /* Trama binaria TX: 'A','T','X',1 + PCM16 mono @ 16 kHz */
        if (pkt.type == HTTPD_WS_TYPE_BINARY && pkt.len > 4 &&
            buf[0] == 'A' && buf[1] == 'T' && buf[2] == 'X') {
            size_t nsamp = (pkt.len - 4) / 2;
            if (nsamp > 0) link_audio_push_tx_pcm((const int16_t *)(buf + 4), nsamp);
        }
    }
    free(buf);
    return ESP_OK;
}

/* ---- La placa: registro, USB, copia de ajustes y actualizar ---- */
static esp_err_t h_sys_log(httpd_req_t *req)  { return check_auth(req) ? send_json_obj(req, link_sys_log_json()) : ESP_OK; }
static esp_err_t h_usb(httpd_req_t *req)      { return check_auth(req) ? send_json_obj(req, link_sys_usb_json()) : ESP_OK; }
static esp_err_t h_backup(httpd_req_t *req)   { return check_auth(req) ? send_json_obj(req, link_sys_backup_json()) : ESP_OK; }

static void restart_task(void *arg) { (void)arg; vTaskDelay(pdMS_TO_TICKS(900)); esp_restart(); }
static void restart_soon(void) { xTaskCreate(restart_task, "reinicio", 2048, NULL, 5, NULL); }

static esp_err_t h_restore(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *res = cJSON_CreateObject();
    char err[64] = "archivo demasiado grande";
    int n = -1, len = req->content_len;
    char *b = (len > 0 && len <= 32768) ? malloc((size_t)len + 1) : NULL;
    if (b) {
        int got = 0, r = 0;
        while (got < len && (r = httpd_req_recv(req, b + got, (size_t)(len - got))) > 0) got += r;
        b[got] = '\0';
        cJSON *j = got == len ? cJSON_Parse(b) : NULL;
        if (j) n = link_sys_restore_json(j, err, sizeof(err)); else strcpy(err, "no es un archivo JSON");
        cJSON_Delete(j);
        free(b);
    }
    cJSON_AddBoolToObject(res, "ok", n > 0);
    cJSON_AddNumberToObject(res, "n", n > 0 ? n : 0);
    if (n <= 0) cJSON_AddStringToObject(res, "err", err);
    else restart_soon();
    return send_json_obj(req, res);
}

static esp_err_t ota_job(httpd_req_t *req)
{
    size_t left = req->content_len;
    const char *err = link_sys_ota_begin(left);
    bool begun = err == NULL;
    uint8_t *b = malloc(4096);
    if (!b && !err) err = "sin memoria";
    int idle = 0;
    while (!err && left) {
        size_t k = 0, want = left < 4096 ? left : 4096;
        while (k < want) {                       /* trozos enteros: el primero lleva la ficha del programa */
            int r = httpd_req_recv(req, (char *)b + k, want - k);
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++idle < 6) continue;
            if (r <= 0) break;
            idle = 0;
            k += (size_t)r;
        }
        if (k < want) { err = "se ha cortado la conexión"; break; }
        err = link_sys_ota_write(b, k);
        left -= k;
    }
    free(b);
    if (!err) err = link_sys_ota_end();
    else if (begun) link_sys_ota_abort();
    cJSON *res = cJSON_CreateObject();
    cJSON_AddBoolToObject(res, "ok", err == NULL);
    if (err) cJSON_AddStringToObject(res, "err", err);
    esp_err_t e = send_json_obj(req, res);
    if (!err) restart_soon();
    return err ? ESP_FAIL : e;                   /* con error puede quedar archivo por leer: se cierra */
}
static esp_err_t h_ota(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_FAIL;
    if (strcmp(s_pass, DEFAULT_PASS) == 0) {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"cambia antes la clave de fábrica\"}");
        return ESP_FAIL;
    }
    return run_slow(req, ota_job);
}

/* ---- Memorias de la radio (CI-V 1A 00) y registro de bandas (1A 01), tal cual, en hexadecimal ---- */
static esp_err_t h_radio_mem(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    cJSON *res = cJSON_CreateObject();
    link_config_t cfg;
    link_get_config(&cfg);
    uint8_t f[64] = { 0xFE, 0xFE, cfg.radio_addr, 0xE0, 0x1A, 0x00 }, rsp[80];
    int n = 6, ch = 0;
    bool ok = false;
    if (req->method == HTTP_GET) {               /* ?ch=1..99, o ?band=1..11&reg=1..3 */
        char q[64] = { 0 }, v[8] = { 0 };
        httpd_req_get_url_query_str(req, q, sizeof(q));
        if (httpd_query_key_value(q, "ch", v, sizeof(v)) == ESP_OK && (ch = atoi(v)) >= 1 && ch <= 99) {
            f[n++] = 0x00;
            f[n++] = (uint8_t)(ch / 10 << 4 | ch % 10);
        } else if (httpd_query_key_value(q, "band", v, sizeof(v)) == ESP_OK && (ch = atoi(v)) >= 1 && ch <= 11) {
            int rg = httpd_query_key_value(q, "reg", v, sizeof(v)) == ESP_OK ? atoi(v) : 1;
            f[5] = 0x01;
            f[n++] = (uint8_t)(ch / 10 << 4 | ch % 10);
            f[n++] = (uint8_t)(rg >= 1 && rg <= 3 ? rg : 1);
        } else ch = 0;
    } else {                                     /* {"ch":n,"hex":"..."}: 39 octetos, o "ff" para borrarla */
        cJSON *j = read_json_body(req);
        const cJSON *jc = j ? cJSON_GetObjectItem(j, "ch") : NULL, *jx = j ? cJSON_GetObjectItem(j, "hex") : NULL;
        size_t L = cJSON_IsString(jx) ? strlen(jx->valuestring) : 0;
        if (cJSON_IsNumber(jc) && jc->valueint >= 1 && jc->valueint <= 99 && (L == 78 || (L == 2 && strcasecmp(jx->valuestring, "ff") == 0))) {
            ch = jc->valueint;
            f[n++] = 0x00;
            f[n++] = (uint8_t)(ch / 10 << 4 | ch % 10);
            for (size_t i = 0; i < L; i += 2) {
                char t[3] = { jx->valuestring[i], jx->valuestring[i + 1], 0 };
                f[n++] = (uint8_t)strtoul(t, NULL, 16);
            }
        }
        cJSON_Delete(j);
    }
    f[n++] = 0xFD;
    if (ch && !link_civ_is_tx_blocked(f, n) && link_bus_lock(1500)) {
        int r = link_civ_exchange(f, n, rsp, sizeof(rsp), 400);
        link_bus_unlock();
        if (req->method != HTTP_GET) ok = r >= 6 && rsp[4] == 0xFB;
        else if (r >= 10 && rsp[4] == 0x1A && rsp[5] == f[5] && rsp[6] == f[6] && rsp[7] == f[7]) {
            char x[160];
            int k = 0;
            for (int i = 8; i < r - 1 && k < (int)sizeof(x) - 3; i++) k += sprintf(x + k, "%02x", rsp[i]);
            cJSON_AddStringToObject(res, "hex", x);
            ok = true;
        }
    }
    cJSON_AddBoolToObject(res, "ok", ok);
    cJSON_AddNumberToObject(res, "ch", ch);
    return send_json_obj(req, res);
}

/* Al cerrarse una conexión se olvida su número: lo puede heredar otra que no ha puesto la clave */
static void on_sock_close(httpd_handle_t hd, int fd)
{
    (void)hd;
    aud_ws_del(fd);
    ws_del_fd(fd);
    if (fd >= 0 && fd == s_sdr_ws_fd) {
        s_sdr_ws_fd = -1;
        link_rtlsdr_set_ws_clients(0);
    }
    close(fd);
}

static const httpd_uri_t *s_uris;
static size_t s_uris_n;

/* Lo mismo por HTTPS. En su tarea: hacer el certificado la primera vez pide mucha pila. Si falla, la web sigue por HTTP */
static void https_task(void *arg)
{
    (void)arg;
    httpd_handle_t h = NULL;
    httpd_ssl_config_t sc = HTTPD_SSL_CONFIG_DEFAULT();
    sc.httpd.max_uri_handlers = 48;
    sc.httpd.max_open_sockets = 5;
    sc.httpd.stack_size       = 10240;
    sc.httpd.core_id          = 0;
    sc.httpd.lru_purge_enable = true;
    sc.httpd.ctrl_port        = ESP_HTTPD_DEF_CTRL_PORT + 1;
    sc.httpd.close_fn         = on_sock_close;
    if (link_sys_cert(&sc.servercert, &sc.servercert_len, &sc.prvtkey_pem, &sc.prvtkey_len) == ESP_OK &&
        httpd_ssl_start(&h, &sc) == ESP_OK) {
        for (size_t i = 0; i < s_uris_n; i++) httpd_register_uri_handler(h, &s_uris[i]);
        s_https = h;
    } else {
        ESP_LOGE(TAG, "HTTPS no arranca; la web sigue en http://");
    }
    vTaskDelete(NULL);
}

esp_err_t link_web_init(void)
{
    web_nvs_load();
    mems_nvs_load();
    /* Iniciar cliente SNTP nativo contra servidores NTP de referencia */
    if (!esp_sntp_enabled()) {
        esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
        esp_sntp_setservername(0, "pool.ntp.org");
        esp_sntp_init();
    }
    link_scope_register_cb(on_scope_sweep);
    link_civ_register_fast_cb(on_fast_rig_update);
    link_audio_register_rx_cb(on_audio_rx_frame);

    s_slow_q = xQueueCreate(3, sizeof(slow_job_t));
    xTaskCreatePinnedToCore(slow_task, "web_slow", 6144, NULL, 4, NULL, 0);

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 48;
    cfg.max_open_sockets = 9;
    cfg.stack_size       = 8192;
    cfg.core_id          = 0;
    cfg.lru_purge_enable = true;
    cfg.close_fn         = on_sock_close;

    esp_err_t err = httpd_start(&s_httpd, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start fallo: %s", esp_err_to_name(err));
        return err;
    }

    static const httpd_uri_t uris[] = {
        { "/",                     HTTP_GET,  h_index,            NULL, false, false, NULL },
        { "/api/login",            HTTP_POST, h_login,            NULL, false, false, NULL },
        { "/api/status",           HTTP_GET,  h_status,           NULL, false, false, NULL },
        { "/api/civ/qsy",          HTTP_POST, h_civ_qsy,          NULL, false, false, NULL },
        { "/api/civ/set",          HTTP_POST, h_civ_set,          NULL, false, false, NULL },
        { "/api/apps",             HTTP_GET,  h_apps,             NULL, false, false, NULL },
        { "/api/apps/open",        HTTP_POST, h_apps_open,        NULL, false, false, NULL },
        { "/api/apps/exit",        HTTP_POST, h_apps_exit,        NULL, false, false, NULL },
        { "/api/leido",            HTTP_GET,  h_leido,            NULL, false, false, NULL },
        { "/api/texto",            HTTP_POST, h_texto,            NULL, false, false, NULL },
        { "/api/hid/pad",          HTTP_POST, h_hid_pad,          NULL, false, false, NULL },
        { "/api/hid/key",          HTTP_POST, h_hid_key,          NULL, false, false, NULL },
        { "/api/sd/ls",            HTTP_GET,  h_sd_ls,            NULL, false, false, NULL },
        { "/api/sd/download",      HTTP_GET,  h_sd_download,      NULL, false, false, NULL },
        { "/api/sd/adif/append",   HTTP_POST, h_sd_adif_append,   NULL, false, false, NULL },
        { "/api/cluster/spots",    HTTP_GET,  h_cluster_spots,    NULL, false, false, NULL },
        { "/api/cluster/config",   HTTP_POST, h_cluster_config,   NULL, false, false, NULL },
        { "/api/scope/enable",     HTTP_POST, h_scope_enable,     NULL, false, false, NULL },
        { "/api/scope/config",     HTTP_POST, h_scope_config,     NULL, false, false, NULL },
        { "/api/omnishack/config", HTTP_POST, h_omnishack_config, NULL, false, false, NULL },
        { "/api/time/status",      HTTP_GET,  h_time_status,      NULL, false, false, NULL },
        { "/api/time/sync",        HTTP_POST, h_time_sync,        NULL, false, false, NULL },
        { "/api/memories",         HTTP_GET,  h_memories_get,     NULL, false, false, NULL },
        { "/api/memories",         HTTP_POST, h_memories_set,     NULL, false, false, NULL },
        { "/api/tx/arm",           HTTP_POST, h_tx_arm,           NULL, false, false, NULL },
        { "/api/tx/ptt",           HTTP_POST, h_tx_ptt,           NULL, false, false, NULL },
        { "/api/net/test",         HTTP_POST, h_net_test,         NULL, false, false, NULL },
        { "/api/wifi/scan",        HTTP_GET,  h_wifi_scan,        NULL, false, false, NULL },
        { "/api/wifi/saved",       HTTP_GET,  h_wifi_saved,       NULL, false, false, NULL },
        { "/api/wifi/config",      HTTP_POST, h_wifi_config,      NULL, false, false, NULL },
        { "/api/cli",              HTTP_POST, h_cli,              NULL, false, false, NULL },
        { "/api/config",           HTTP_POST, h_config,           NULL, false, false, NULL },
        { "/panel",                HTTP_GET,  h_panel,            NULL, false, false, NULL },
        { "/extra.js",             HTTP_GET,  h_js,               (void *)1, false, false, NULL },
        { "/ingles.js",            HTTP_GET,  h_js,               NULL, false, false, NULL },
        { "/manifest.json",        HTTP_GET,  h_manifest,         NULL, false, false, NULL },
        { "/icono.svg",            HTTP_GET,  h_icono,            NULL, false, false, NULL },
        { "/api/sys/log",          HTTP_GET,  h_sys_log,          NULL, false, false, NULL },
        { "/api/usb",              HTTP_GET,  h_usb,              NULL, false, false, NULL },
        { "/api/backup",           HTTP_GET,  h_backup,           NULL, false, false, NULL },
        { "/api/restore",          HTTP_POST, h_restore,          NULL, false, false, NULL },
        { "/api/ota",              HTTP_POST, h_ota,              NULL, false, false, NULL },
        { "/api/radio/mem",        HTTP_GET,  h_radio_mem,        NULL, false, false, NULL },
        { "/api/radio/mem",        HTTP_POST, h_radio_mem,        NULL, false, false, NULL },
        { "/api/sdr/tune",         HTTP_POST, h_sdr_tune,         NULL, false, false, NULL },
        { "/ws",                   HTTP_GET,  h_ws,               NULL, true,  false, NULL },
        { "/ws/audio",             HTTP_GET,  h_ws_audio,         NULL, true,  false, NULL },
        { "/ws/sdr",               HTTP_GET,  h_ws_sdr,           NULL, true,  false, NULL },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s_httpd, &uris[i]);
    }
    link_rtlsdr_set_ws_callback(on_sdr_iq_frame);

    s_uris = uris;
    s_uris_n = sizeof(uris) / sizeof(uris[0]);
    xTaskCreatePinnedToCore(https_task, "web_https", 12288, NULL, 3, NULL, 0);
    ESP_LOGI(TAG, "Servidor LINCE Web HTTP + WS iniciado en puerto 80 (clave NVS configurada)");
    return ESP_OK;
}
