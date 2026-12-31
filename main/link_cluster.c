/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Cliente Multi-Nodo Telnet DX Cluster (DXFUN / URE / VE7CC / RBN / NC7J / Custom).
 * Gestiona hasta 3 conexiones TCP simultáneas con un único bucle select() no bloqueante en Core 0.
 */
#include "link_cluster.h"
#include "link_wifi.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs.h"

#include "lwip/sockets.h"
#include "lwip/netdb.h"

static const char *TAG = "LINK_DXC";
#define NVS_DXC_NS "lincedxc"
#define MAX_ACTIVE_CONNS 3

typedef struct {
    const char *id;
    const char *host;
    uint16_t    port;
} dxc_preset_t;

static const dxc_preset_t PRESETS[LINK_CLUSTER_NUM_NODES] = {
    { "DXFUN",  "dxfun.com",                8000 },
    { "URE",    "ea4ure.com",               7300 },
    { "VE7CC",  "dxc.ve7cc.net",              23 },
    { "RBN",    "telnet.reversebeacon.net", 7000 },
    { "NC7J",   "dxc.nc7j.com",             7373 },
    { "CUSTOM", "",                           23 },
};

static link_cluster_status_t s_st = {
    .enabled    = false,
    .connected  = false,
    .nodes_mask = 0,
    .conn_mask  = 0,
    .host       = "dxfun.com",
    .port       = 8000,
    .callsign   = "N0CALL",
};

typedef struct {
    int      sock;
    int      node_idx;
    bool     logged_in;
    uint32_t next_retry_ms;
    char     line[192];
    int      lpos;
} dxc_conn_t;

static dxc_conn_t        s_conns[LINK_CLUSTER_NUM_NODES];
static link_spot_t      *s_spots = NULL;
static int               s_head  = 0;
static int               s_count = 0;
static uint32_t          s_next_id = 1;
static SemaphoreHandle_t s_mux = NULL;
static volatile bool     s_reconfig = false;

static void dxc_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_DXC_NS, NVS_READONLY, &h) != ESP_OK) return;
    uint8_t u8 = 0;
    uint16_t u16 = 0;
    size_t sl;
    if (nvs_get_u8(h, "nmask", &u8) == ESP_OK) {
        s_st.nodes_mask = u8 & 0x3Fu;
    } else if (nvs_get_u8(h, "en", &u8) == ESP_OK && u8 != 0) {
        s_st.nodes_mask = DXC_BIT_CUSTOM;
    }
    s_st.enabled = (s_st.nodes_mask != 0);
    if (nvs_get_u16(h, "port", &u16) == ESP_OK && u16 > 0) s_st.port = u16;
    sl = sizeof(s_st.host); (void)nvs_get_str(h, "host", s_st.host, &sl);
    sl = sizeof(s_st.callsign); (void)nvs_get_str(h, "call", s_st.callsign, &sl);
    nvs_close(h);
}

static void dxc_nvs_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_DXC_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "en", s_st.enabled ? 1 : 0);
    nvs_set_u8(h, "nmask", s_st.nodes_mask);
    nvs_set_u16(h, "port", s_st.port);
    nvs_set_str(h, "host", s_st.host);
    nvs_set_str(h, "call", s_st.callsign);
    nvs_commit(h);
    nvs_close(h);
}

static const char *freq_to_band(uint64_t hz)
{
    if (hz >= 1800000ULL  && hz <= 2000000ULL)  return "160m";
    if (hz >= 3500000ULL  && hz <= 4000000ULL)  return "80m";
    if (hz >= 5250000ULL  && hz <= 5450000ULL)  return "60m";
    if (hz >= 7000000ULL  && hz <= 7300000ULL)  return "40m";
    if (hz >= 10100000ULL && hz <= 10150000ULL) return "30m";
    if (hz >= 14000000ULL && hz <= 14350000ULL) return "20m";
    if (hz >= 18068000ULL && hz <= 18168000ULL) return "17m";
    if (hz >= 21000000ULL && hz <= 21450000ULL) return "15m";
    if (hz >= 24890000ULL && hz <= 24990000ULL) return "12m";
    if (hz >= 28000000ULL && hz <= 29700000ULL) return "10m";
    if (hz >= 50000000ULL && hz <= 54000000ULL) return "6m";
    return "HF";
}

static const char *guess_mode(uint64_t hz, const char *comment)
{
    if (comment) {
        if (strstr(comment, "FT8") || strstr(comment, "ft8")) return "FT8";
        if (strstr(comment, "FT4") || strstr(comment, "ft4")) return "FT4";
        if (strstr(comment, "JS8") || strstr(comment, "js8")) return "JS8";
        if (strstr(comment, "RTTY") || strstr(comment, "rtty")) return "RTTY";
        if (strstr(comment, "PSK") || strstr(comment, "psk")) return "PSK";
        if (strstr(comment, "CW") || strstr(comment, "cw")) return "CW";
        if (strstr(comment, "SSB") || strstr(comment, "USB") || strstr(comment, "LSB"))
            return (hz < 10000000ULL) ? "LSB" : "USB";
        if (strstr(comment, "FM")) return "FM";
        if (strstr(comment, "AM")) return "AM";
    }
    uint32_t khz = (uint32_t)(hz / 1000ULL);
    if ((khz >= 3500 && khz < 3570) || (khz >= 7000 && khz < 7040) ||
        (khz >= 10100 && khz < 10130) || (khz >= 14000 && khz < 14070) ||
        (khz >= 18068 && khz < 18095) || (khz >= 21000 && khz < 21070) ||
        (khz >= 24890 && khz < 24915) || (khz >= 28000 && khz < 28070)) {
        return "CW";
    }
    if (khz == 3573 || khz == 7074 || khz == 10136 || khz == 14074 ||
        khz == 18100 || khz == 21074 || khz == 24915 || khz == 28074 || khz == 50313) {
        return "FT8";
    }
    return (hz < 10000000ULL) ? "LSB" : "USB";
}

static void push_spot(const char *src_id, uint64_t hz, const char *dx_call,
                      const char *spotter, const char *utc, const char *comment)
{
    link_spot_t sp;
    memset(&sp, 0, sizeof(sp));
    sp.id      = s_next_id++;
    sp.ts_s    = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    sp.freq_hz = hz;
    strncpy(sp.src, src_id ? src_id : "DXC", sizeof(sp.src) - 1);
    strncpy(sp.dx_call, dx_call, sizeof(sp.dx_call) - 1);
    strncpy(sp.spotter, spotter, sizeof(sp.spotter) - 1);
    strncpy(sp.band, freq_to_band(hz), sizeof(sp.band) - 1);
    strncpy(sp.mode, guess_mode(hz, comment), sizeof(sp.mode) - 1);
    strncpy(sp.utc, utc, sizeof(sp.utc) - 1);
    strncpy(sp.comment, comment, sizeof(sp.comment) - 1);

    if (s_spots && s_mux && xSemaphoreTake(s_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        s_spots[s_head] = sp;
        s_head = (s_head + 1) % LINK_CLUSTER_MAX_SPOTS;
        if (s_count < LINK_CLUSTER_MAX_SPOTS) s_count++;
        s_st.spots_total++;
        s_st.spots_stored = (uint32_t)s_count;
        xSemaphoreGive(s_mux);
    }
}

/* Parsea tanto:
 *  1) Tiempo real: "DX de EA2ABC:    14205.0  JA1XYZ       59 QSX 14210                 1945Z"
 *  2) Tabla sh/dx: "  28007.1 A33AA       31-Dec-2026 0202Z UP                            <HL2WA>"
 */
static void parse_dx_line(const char *src_id, const char *line)
{
    if (!line || !line[0]) return;

    if (strncmp(line, "DX de ", 6) == 0) {
        const char *p = line + 6;
        char spotter[20] = {0};
        int k = 0;
        while (*p && *p != ':' && !isspace((unsigned char)*p) && k < 18) spotter[k++] = *p++;
        while (*p && (*p == ':' || isspace((unsigned char)*p))) p++;

        char *endp = NULL;
        double khz = strtod(p, &endp);
        if (!endp || endp == p || khz < 100.0 || khz > 75000.0) return;
        p = endp;
        while (*p && isspace((unsigned char)*p)) p++;

        char dx_call[20] = {0};
        k = 0;
        while (*p && !isspace((unsigned char)*p) && k < 18) dx_call[k++] = *p++;
        if (k < 2) return;
        while (*p && isspace((unsigned char)*p)) p++;

        char comment[48] = {0};
        char utc[6] = {0};
        size_t rem = strlen(p);
        while (rem > 0 && (p[rem - 1] == '\r' || p[rem - 1] == '\n' || p[rem - 1] == ' ')) rem--;
        if (rem >= 5 && p[rem - 1] == 'Z' && isdigit((unsigned char)p[rem - 2])) {
            memcpy(utc, p + rem - 5, 5);
            utc[5] = '\0';
            rem -= 5;
            while (rem > 0 && p[rem - 1] == ' ') rem--;
        }
        if (rem >= sizeof(comment)) rem = sizeof(comment) - 1;
        memcpy(comment, p, rem);
        comment[rem] = '\0';

        push_spot(src_id, (uint64_t)(khz * 1000.0 + 0.5), dx_call, spotter, utc, comment);
        return;
    }

    /* Formato tabla sh/dx de DXSpider / AR-Cluster (empieza por espacios + frecuencia kHz + <spotter>) */
    const char *p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (!isdigit((unsigned char)*p)) return;
    const char *lt = strrchr(p, '<');
    const char *gt = lt ? strchr(lt, '>') : NULL;
    if (!lt || !gt || gt <= lt + 1) return;

    char *endp = NULL;
    double khz = strtod(p, &endp);
    if (!endp || endp == p || khz < 100.0 || khz > 75000.0) return;
    p = endp;
    while (*p && isspace((unsigned char)*p)) p++;

    char dx_call[20] = {0};
    int k = 0;
    while (*p && !isspace((unsigned char)*p) && k < 18) dx_call[k++] = *p++;
    if (k < 2) return;
    while (*p && isspace((unsigned char)*p)) p++;

    /* Saltar fecha (ej. 31-Dec-2026) */
    while (*p && !isspace((unsigned char)*p)) p++;
    while (*p && isspace((unsigned char)*p)) p++;

    /* Leer hora UTC (ej. 0202Z) */
    char utc[6] = {0};
    if (isdigit((unsigned char)p[0]) && isdigit((unsigned char)p[1]) &&
        isdigit((unsigned char)p[2]) && isdigit((unsigned char)p[3]) && p[4] == 'Z') {
        memcpy(utc, p, 5);
        utc[5] = '\0';
        p += 5;
        while (*p && isspace((unsigned char)*p)) p++;
    }

    char spotter[20] = {0};
    size_t slen = (size_t)(gt - lt - 1);
    if (slen >= sizeof(spotter)) slen = sizeof(spotter) - 1;
    memcpy(spotter, lt + 1, slen);
    spotter[slen] = '\0';

    char comment[48] = {0};
    size_t clen = (lt > p) ? (size_t)(lt - p) : 0;
    while (clen > 0 && p[clen - 1] == ' ') clen--;
    if (clen >= sizeof(comment)) clen = sizeof(comment) - 1;
    memcpy(comment, p, clen);
    comment[clen] = '\0';

    push_spot(src_id, (uint64_t)(khz * 1000.0 + 0.5), dx_call, spotter, utc, comment);
}

static void close_conn(int i)
{
    if (s_conns[i].sock >= 0) {
        close(s_conns[i].sock);
        s_conns[i].sock = -1;
    }
    s_conns[i].logged_in = false;
    s_conns[i].lpos = 0;
    s_st.conn_mask &= (uint8_t)~(1u << i);
    s_st.connected = (s_st.conn_mask != 0);
}

static bool open_conn(int i)
{
    const char *host = (i == 5) ? s_st.host : PRESETS[i].host;
    uint16_t port    = (i == 5) ? s_st.port : PRESETS[i].port;
    if (!host || !host[0] || port == 0) return false;

    struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
    struct addrinfo *res = NULL;
    char pstr[8];
    snprintf(pstr, sizeof(pstr), "%u", (unsigned)port);
    if (getaddrinfo(host, pstr, &hints, &res) != 0 || !res) {
        ESP_LOGW(TAG, "[%s] DNS fallo para %s:%u", PRESETS[i].id, host, (unsigned)port);
        return false;
    }

    int sock = socket(res->ai_family, res->ai_socktype, 0);
    if (sock < 0) { freeaddrinfo(res); return false; }

    struct timeval tv = { .tv_sec = 4, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    if (connect(sock, res->ai_addr, res->ai_addrlen) != 0) {
        close(sock);
        freeaddrinfo(res);
        ESP_LOGW(TAG, "[%s] connect fallo %s:%u", PRESETS[i].id, host, (unsigned)port);
        return false;
    }
    freeaddrinfo(res);

    int fl = fcntl(sock, F_GETFL, 0);
    if (fl >= 0) fcntl(sock, F_SETFL, fl | O_NONBLOCK);

    s_conns[i].sock = sock;
    s_conns[i].logged_in = false;
    s_conns[i].lpos = 0;
    s_st.conn_mask |= (uint8_t)(1u << i);
    s_st.connected = true;

    /* Enviar indicativo de login y pedir últimos 20 spots tras el banner DXSpider */
    vTaskDelay(pdMS_TO_TICKS(400));
    char login[32];
    snprintf(login, sizeof(login), "%s\r\n", s_st.callsign[0] ? s_st.callsign : "N0CALL");
    (void)send(sock, login, strlen(login), 0);
    vTaskDelay(pdMS_TO_TICKS(900));
    if (i != 3) {
        const char *sh = "sh/dx 20\r\n";
        (void)send(sock, sh, strlen(sh), 0);
    }
    s_conns[i].logged_in = true;
    ESP_LOGI(TAG, "[%s] Conectado a %s:%u como %s", PRESETS[i].id, host, (unsigned)port, s_st.callsign);
    return true;
}

static void cluster_task(void *arg)
{
    (void)arg;
    for (int i = 0; i < LINK_CLUSTER_NUM_NODES; i++) {
        s_conns[i].sock = -1;
        s_conns[i].node_idx = i;
    }

    while (1) {
        link_wifi_status_t wf;
        link_wifi_get_status(&wf);
        uint8_t mask = s_st.nodes_mask;

        if (!wf.connected || mask == 0) {
            for (int i = 0; i < LINK_CLUSTER_NUM_NODES; i++) close_conn(i);
            s_reconfig = false;
            vTaskDelay(pdMS_TO_TICKS(800));
            continue;
        }

        if (s_reconfig) {
            s_reconfig = false;
            for (int i = 0; i < LINK_CLUSTER_NUM_NODES; i++) {
                if (!(mask & (1u << i)) || i == 5) close_conn(i);
            }
        }

        /* Conectar nodos activos (máximo MAX_ACTIVE_CONNS simultáneos para proteger LwIP) */
        int active_cnt = 0;
        for (int i = 0; i < LINK_CLUSTER_NUM_NODES; i++) {
            if (s_conns[i].sock >= 0) active_cnt++;
        }
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
        for (int i = 0; i < LINK_CLUSTER_NUM_NODES && active_cnt < MAX_ACTIVE_CONNS; i++) {
            if ((mask & (1u << i)) && s_conns[i].sock < 0 && now >= s_conns[i].next_retry_ms) {
                if (open_conn(i)) {
                    active_cnt++;
                } else {
                    s_conns[i].next_retry_ms = now + 15000u;
                }
            }
        }

        /* Esperar datos de todos los sockets activos con select() */
        fd_set rfds;
        FD_ZERO(&rfds);
        int maxfd = -1;
        for (int i = 0; i < LINK_CLUSTER_NUM_NODES; i++) {
            if (s_conns[i].sock >= 0) {
                FD_SET(s_conns[i].sock, &rfds);
                if (s_conns[i].sock > maxfd) maxfd = s_conns[i].sock;
            }
        }
        if (maxfd < 0) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        struct timeval tv = { .tv_sec = 0, .tv_usec = 300000 };
        int sel = select(maxfd + 1, &rfds, NULL, NULL, &tv);
        if (sel <= 0) continue;

        char rx[256];
        for (int i = 0; i < LINK_CLUSTER_NUM_NODES; i++) {
            int s = s_conns[i].sock;
            if (s < 0 || !FD_ISSET(s, &rfds)) continue;
            int r = recv(s, rx, sizeof(rx), 0);
            if (r <= 0) {
                if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) continue;
                ESP_LOGW(TAG, "[%s] Desconectado, reintento en 10 s", PRESETS[i].id);
                close_conn(i);
                s_conns[i].next_retry_ms = (uint32_t)(esp_timer_get_time() / 1000ULL) + 10000u;
                continue;
            }
            for (int k = 0; k < r; k++) {
                char c = rx[k];
                if (c == '\n') {
                    s_conns[i].line[s_conns[i].lpos] = '\0';
                    if (s_conns[i].lpos > 10) parse_dx_line(PRESETS[i].id, s_conns[i].line);
                    s_conns[i].lpos = 0;
                } else if (c != '\r' && s_conns[i].lpos < (int)sizeof(s_conns[i].line) - 1) {
                    s_conns[i].line[s_conns[i].lpos++] = c;
                }
            }
        }
    }
}

esp_err_t link_cluster_init(void)
{
    dxc_nvs_load();
    s_mux   = xSemaphoreCreateMutex();
    s_spots = heap_caps_calloc(LINK_CLUSTER_MAX_SPOTS, sizeof(link_spot_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_spots) s_spots = calloc(LINK_CLUSTER_MAX_SPOTS, sizeof(link_spot_t));
    if (!s_mux || !s_spots) return ESP_ERR_NO_MEM;
    xTaskCreatePinnedToCore(cluster_task, "dxc_telnet", 4096, NULL, 4, NULL, 0);
    return ESP_OK;
}

esp_err_t link_cluster_set_config(bool enabled, const char *host, uint16_t port, const char *callsign)
{
    uint8_t mask = s_st.nodes_mask;
    if (enabled) {
        if (mask == 0) mask = DXC_BIT_CUSTOM;
        else if (host && host[0]) mask |= DXC_BIT_CUSTOM;
    } else {
        mask = 0;
    }
    return link_cluster_set_nodes(mask, host, port, callsign);
}

esp_err_t link_cluster_set_nodes(uint8_t nodes_mask, const char *custom_host, uint16_t custom_port, const char *callsign)
{
    s_st.nodes_mask = nodes_mask & 0x3Fu;
    s_st.enabled    = (s_st.nodes_mask != 0);
    if (custom_host && custom_host[0]) {
        strncpy(s_st.host, custom_host, sizeof(s_st.host) - 1);
        s_st.host[sizeof(s_st.host) - 1] = '\0';
    }
    if (custom_port > 0) s_st.port = custom_port;
    if (callsign && callsign[0]) {
        strncpy(s_st.callsign, callsign, sizeof(s_st.callsign) - 1);
        s_st.callsign[sizeof(s_st.callsign) - 1] = '\0';
    }
    dxc_nvs_save();
    s_reconfig = true;
    return ESP_OK;
}

void link_cluster_get_status(link_cluster_status_t *out)
{
    if (out) *out = s_st;
}

static void json_escape(char *dst, size_t cap, const char *src)
{
    size_t p = 0;
    for (size_t i = 0; src[i] && p + 2 < cap; i++) {
        char c = src[i];
        if (c == '"' || c == '\\') { dst[p++] = '\\'; dst[p++] = c; }
        else if ((unsigned char)c >= 0x20) { dst[p++] = c; }
    }
    dst[p] = '\0';
}

size_t link_cluster_format_json(char *buf, size_t cap, int max_spots)
{
    if (!buf || cap < 4) return 0;
    size_t p = 0;
    buf[p++] = '[';
    if (s_spots && s_mux && xSemaphoreTake(s_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        int n = (s_count < max_spots) ? s_count : max_spots;
        for (int i = 0; i < n; i++) {
            int idx = (s_head - 1 - i + LINK_CLUSTER_MAX_SPOTS) % LINK_CLUSTER_MAX_SPOTS;
            const link_spot_t *sp = &s_spots[idx];
            char ec[96];
            json_escape(ec, sizeof(ec), sp->comment);
            int w = snprintf(buf + p, cap - p - 2,
                "%s{\"id\":%" PRIu32 ",\"src\":\"%s\",\"f\":%" PRIu64 ",\"dx\":\"%s\",\"de\":\"%s\",\"m\":\"%s\",\"b\":\"%s\",\"u\":\"%s\",\"c\":\"%s\"}",
                (i > 0) ? "," : "", sp->id, sp->src[0] ? sp->src : "DXC",
                sp->freq_hz, sp->dx_call, sp->spotter, sp->mode, sp->band, sp->utc, ec);
            if (w <= 0 || p + (size_t)w >= cap - 2) break;
            p += (size_t)w;
        }
        xSemaphoreGive(s_mux);
    }
    buf[p++] = ']';
    buf[p] = '\0';
    return p;
}
