/* SPDX-License-Identifier: GPL-3.0-only - ver link_radio.h */
#include "link_radio.h"
#include "link_net.h"
#include "link_sdr_bus.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "cJSON.h"

#define MINIMP3_ONLY_MP3
#define MINIMP3_NO_SIMD
#define MINIMP3_IMPLEMENTATION
#include "minimp3.h"

static const char *TAG = "RADIO";
#define ANILLO (128u * 1024u)                            /* ocho segundos a 128 kbit/s */
#define PS     (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
static const char *const SITIOS[] = { "de1", "fi1", "at1", "de2" };
#define AGENTE "LINCE-Web/1.0"

static uint8_t *s_an, *b; static char *me;      /* en PSRAM: el anillo, lo que llega de la red y el titulo */
static volatile uint32_t s_w, s_r;
static volatile uint32_t s_gen;                          /* cambia en cada orden: quien va con la vieja, lo deja */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_url[384]; static uint8_t s_id[16]; static bool s_por_id;
static volatile uint8_t s_marcha, s_err; static volatile uint16_t s_kbps; static char s_tit[57];

static void mal(uint32_t g, int e) { if (g == s_gen) { s_err = (uint8_t)e; s_marcha = 3; ESP_LOGW(TAG, "error %d", e); } }

/* ---- buscar en el directorio ---- */
#define FILAS 200
static radio_fila_t *s_fi; static volatile int s_nf; static volatile bool s_bus; static uint8_t s_bc, s_bd[44]; static int s_bn;
typedef struct { char *o; int n, hondo; bool cad, esc; radio_fila_t *f; int k; } trozo_t;      /* el JSON, emisora a emisora: entero pasa de 200 KB */

static void utf_corta(char *d, const char *s, int max) { int n = (int)strlen(s); if (n > max) { n = max; while (n && ((uint8_t)s[n] & 0xC0) == 0x80) n--; } memcpy(d, s, (size_t)n); d[n] = 0; }
static void fila(trozo_t *t)
{
    cJSON *j = cJSON_ParseWithLength(t->o, (size_t)t->n); if (!j) return;
    radio_fila_t *const r = t->f + t->k; memset(r, 0, sizeof *r);
    const char *u = cJSON_GetStringValue(cJSON_GetObjectItem(j, "stationuuid")), *nom = cJSON_GetStringValue(cJSON_GetObjectItem(j, "name")), *cc = cJSON_GetStringValue(cJSON_GetObjectItem(j, "countrycode")), *cod = cJSON_GetStringValue(cJSON_GetObjectItem(j, "codec"));
    const cJSON *b = cJSON_GetObjectItem(j, "bitrate"), *la = cJSON_GetObjectItem(j, "geo_lat"), *lo = cJSON_GetObjectItem(j, "geo_long"), *hls = cJSON_GetObjectItem(j, "hls");
    int k = 0;
    for (; u && *u && k < 32; u++) { const char c = *u; if (c == '-') continue; const int v = c >= 'a' ? c - 'a' + 10 : c >= 'A' ? c - 'A' + 10 : c - '0'; r->uuid[k >> 1] |= (uint8_t)((v & 15) << (k & 1 ? 0 : 4)); k++; }
    if (k == 32 && nom) {
        while (*nom == ' ' || *nom == '\t') nom++;
        utf_corta(r->name, nom, 36); r->lat = r->lon = 0x7FFF;
        if (cJSON_IsNumber(la) && cJSON_IsNumber(lo) && la->valuedouble >= -90 && la->valuedouble <= 90 && lo->valuedouble >= -180 && lo->valuedouble <= 180) { r->lat = (int16_t)(la->valuedouble * 100); r->lon = (int16_t)(lo->valuedouble * 100); }
        const int kb = cJSON_IsNumber(b) ? b->valueint / 8 : 0; r->kb8 = (uint8_t)(kb > 255 ? 255 : kb < 0 ? 0 : kb);
        r->fmt = (uint8_t)(cJSON_IsNumber(hls) && hls->valueint ? 0 : cod && !strcasecmp(cod, "MP3") ? 1 : cod && !strncasecmp(cod, "AAC", 3) ? 2 : 0);
        r->cc[0] = cc && cc[0] ? cc[0] : ' '; r->cc[1] = cc && cc[0] && cc[1] ? cc[1] : ' ';
        if (r->name[0]) t->k++;
    }
    cJSON_Delete(j);
}
static void come(trozo_t *t, const char *d, int n)
{
    for (int i = 0; i < n; i++) {
        const char c = d[i];
        if (!t->hondo && c != '{') continue;
        if (!t->hondo) t->n = 0;
        if (t->n < 8191) t->o[t->n++] = c;
        if (t->esc) t->esc = false; else if (c == '\\') t->esc = t->cad; else if (c == '"') t->cad = !t->cad;
        else if (!t->cad && c == '{') t->hondo++;
        else if (!t->cad && c == '}' && !--t->hondo && t->n < 8191 && t->k < FILAS) fila(t);
    }
}
static esp_http_client_handle_t cliente(const char *url, http_event_handle_cb f, void *ctx)
{
    const esp_http_client_config_t c = { .url = url, .timeout_ms = 7000, .event_handler = f, .user_data = ctx, .crt_bundle_attach = esp_crt_bundle_attach, .buffer_size = 2048, .buffer_size_tx = 1024, .user_agent = AGENTE, .max_redirection_count = 6 };
    return esp_http_client_init(&c);
}
static int abre(esp_http_client_handle_t c)              /* abre y sigue las redirecciones. El estado HTTP, o -1 */
{
    for (int i = 0; i < 6; i++) {
        if (esp_http_client_open(c, 0) != ESP_OK || esp_http_client_fetch_headers(c) < 0) return -1;
        const int s = esp_http_client_get_status_code(c);
        if (s != 301 && s != 302 && s != 303 && s != 307 && s != 308) return s;
        if (esp_http_client_set_redirection(c) != ESP_OK) return -1;
        esp_http_client_close(c);
    }
    return -1;
}
static void busca_task(void *arg)
{
    (void)arg; char cam[260]; static const char FIN[] = "hidebroken=true&order=votes&reverse=true&limit=200";
    if (s_bc == 1) snprintf(cam, sizeof cam, "bycountrycodeexact/%c%c?%s", s_bd[0], s_bd[1], FIN);
    else if (s_bc == 2) {
        int k = snprintf(cam, sizeof cam, "byname/");
        for (int i = 0; i < s_bn; i++) k += snprintf(cam + k, sizeof cam - (size_t)k, "%%%02X", s_bd[i]);
        snprintf(cam + k, sizeof cam - (size_t)k, "?%s", FIN);
    } else {
        int16_t la, lo; uint16_t km; memcpy(&la, s_bd, 2); memcpy(&lo, s_bd + 2, 2); memcpy(&km, s_bd + 4, 2);
        snprintf(cam, sizeof cam, "search?geo_lat=%.2f&geo_long=%.2f&geo_distance=%lu&%s", la / 100.0, lo / 100.0, (unsigned long)km * 1000ul, FIN);
    }
    trozo_t t = { .o = heap_caps_malloc(8192, PS), .f = s_fi }; char *b = heap_caps_malloc(2048, PS);
    for (size_t i = 0; t.o && b && i < sizeof SITIOS / sizeof *SITIOS; i++) {
        char url[340]; snprintf(url, sizeof url, "https://%s.api.radio-browser.info/json/stations/%s", SITIOS[i], cam);
        esp_http_client_handle_t c = cliente(url, NULL, NULL); if (!c) break;
        t.n = t.hondo = t.k = 0; t.cad = t.esc = false; int n, s = abre(c);
        if (s == 200) while ((n = esp_http_client_read(c, b, 2048)) > 0) come(&t, b, n);
        esp_http_client_close(c); esp_http_client_cleanup(c);
        if (s == 200) break;
    }
    heap_caps_free(t.o); heap_caps_free(b); s_nf = t.k; ESP_LOGI(TAG, "%d emisoras", t.k); s_bus = false; vTaskDeleteWithCaps(NULL);
}
bool link_radio_busca(uint8_t cl, const uint8_t *d, int n)
{
    if (s_bus || !s_fi || n > (int)sizeof s_bd) return false;
    s_bc = cl; memcpy(s_bd, d, (size_t)n); s_bn = n; s_nf = 0; s_bus = true;
    if (xTaskCreatePinnedToCoreWithCaps(busca_task, "rb_busca", 10240, NULL, 2, NULL, 0, PS) != pdPASS) { s_bus = false; return false; }
    return true;
}
bool link_radio_buscando(void) { return s_bus; }
int link_radio_filas(void) { return s_bus ? 0 : s_nf; }
bool link_radio_fila(int i, radio_fila_t *o) { if (s_bus || i < 0 || i >= s_nf) return false; *o = s_fi[i]; return true; }

/* ---- bajar la emisora ---- */
typedef struct { int meta, kb; char tipo[40]; } cab_t;
static esp_err_t cab_cb(esp_http_client_event_t *e)
{
    cab_t *const c = e->user_data;
    if (e->event_id == HTTP_EVENT_ON_HEADER && c) {
        if (!strcasecmp(e->header_key, "icy-metaint")) c->meta = atoi(e->header_value);
        else if (!strcasecmp(e->header_key, "icy-br")) c->kb = atoi(e->header_value);
        else if (!strcasecmp(e->header_key, "content-type")) strlcpy(c->tipo, e->header_value, sizeof c->tipo);
    }
    return ESP_OK;
}
static void titulo(char *m)
{
    char *a = strstr(m, "StreamTitle='"), *f; char o[112]; if (!a) return;
    a += 13; f = strstr(a, "';"); if (f) *f = 0;
    bool utf = true; for (const uint8_t *p = (const uint8_t *)a; *p && utf; ) { int n = *p < 0x80 ? 0 : (*p & 0xE0) == 0xC0 ? 1 : (*p & 0xF0) == 0xE0 ? 2 : (*p & 0xF8) == 0xF0 ? 3 : -1; p++; if (n < 0) utf = false; for (; n > 0; n--, p++) if ((*p & 0xC0) != 0x80) { utf = false; break; } }
    if (!utf) { int k = 0; for (const uint8_t *p = (const uint8_t *)a; *p && k < 109; p++) if (*p < 0x80) o[k++] = (char)*p; else { o[k++] = (char)(0xC0 | *p >> 6); o[k++] = (char)(0x80 | (*p & 63)); } o[k] = 0; a = o; }      /* latin-1 */
    char t[57]; utf_corta(t, a, 56); taskENTER_CRITICAL(&s_mux); memcpy(s_tit, t, sizeof t); taskEXIT_CRITICAL(&s_mux);
}
static bool pide_url(const uint8_t id[16], char *o, size_t cap)
{
    bool ok = false; char u[160];
    for (size_t i = 0; i < 3 && !ok; i++) {
        int k = snprintf(u, sizeof u, "https://%s.api.radio-browser.info/json/url/", SITIOS[i]);
        for (int j = 0; j < 16; j++) k += snprintf(u + k, sizeof u - (size_t)k, "%02x%s", id[j], j == 3 || j == 5 || j == 7 || j == 9 ? "-" : "");
        esp_http_client_handle_t c = cliente(u, NULL, NULL); if (!c) return false;
        char b[1400]; int n = 0, r;
        if (abre(c) == 200) { while (n < (int)sizeof b - 1 && (r = esp_http_client_read(c, b + n, (int)sizeof b - 1 - n)) > 0) n += r; cJSON *j = cJSON_ParseWithLength(b, (size_t)n); const char *v = j ? cJSON_GetStringValue(cJSON_GetObjectItem(j, "url")) : NULL; if (v && strlen(v) < cap) { strcpy(o, v); ok = true; } cJSON_Delete(j); }
        esp_http_client_close(c); esp_http_client_cleanup(c);
    }
    return ok;
}
/* Una conexion, hasta que se corta. 0: se corto y hay que volver; 1: otra orden; -1: no se puede */
static int baja(uint32_t g, char *url, size_t cap, int vuelta, bool *sono)
{
    cab_t h = { 0 }; esp_http_client_handle_t c = cliente(url, cab_cb, &h); int fin = 0; if (!c) return 0;
    esp_http_client_set_header(c, "Icy-MetaData", "1");
    const int s = abre(c); int n;
    if (s != 200) fin = s >= 400 ? -2 : 0;
    else if (strcasestr(h.tipo, "mpegurl") || strcasestr(h.tipo, "scpls") || strcasestr(url, ".m3u") || strcasestr(url, ".pls")) {      /* una lista: dentro va la direccion */
        int k = 0; while (k < 2047 && (n = esp_http_client_read(c, (char *)b + k, 2047 - k)) > 0) k += n;
        b[k] = 0; char *a = strstr((char *)b, "http");
        if (vuelta > 2 || !a || strstr((char *)b, "#EXT-X")) fin = -3; else { a[strcspn(a, "\r\n \"")] = 0; strlcpy(url, a, cap); fin = 2; }
    } else if (strcasestr(h.tipo, "aac") || strcasestr(h.tipo, "ogg") || strcasestr(h.tipo, "mp4") || strcasestr(h.tipo, "text/html")) fin = -3;
    else {
        int q = h.meta, ml = 0, mk = 0; if (h.kb > 0 && h.kb < 2000) s_kbps = (uint16_t)h.kb;
        while (g == s_gen) {
            if (ANILLO - (s_w - s_r) < 4096u) { vTaskDelay(pdMS_TO_TICKS(30)); continue; }
            n = esp_http_client_read(c, (char *)b, 2048); if (n <= 0) break;
            *sono = true;
            for (int i = 0; i < n; ) {
                if (h.meta && !q) {                        /* entre medias, el titulo: un octeto de largo y el texto */
                    if (!ml) { ml = b[i++] * 16; mk = 0; if (!ml) q = h.meta; continue; }
                    me[mk++] = (char)b[i++]; if (mk == ml) { me[mk] = 0; titulo(me); ml = 0; q = h.meta; }
                    continue;
                }
                uint32_t k = (uint32_t)(n - i), al = ANILLO - (s_w & (ANILLO - 1u)); if (h.meta && k > (uint32_t)q) k = (uint32_t)q; if (k > al) k = al;
                memcpy(s_an + (s_w & (ANILLO - 1u)), b + i, k); __atomic_store_n(&s_w, s_w + k, __ATOMIC_RELEASE); i += (int)k; if (h.meta) q -= (int)k;
            }
        }
        if (g != s_gen) fin = 1;
    }
    esp_http_client_close(c); esp_http_client_cleanup(c); return fin;
}
static void red_task(void *arg)
{
    (void)arg; uint32_t hecho = 0; static char url[384]; uint8_t id[16]; bool por;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        const uint32_t g = s_gen; if (g == hecho) continue;
        hecho = g; if (s_marcha != 1) continue;
        taskENTER_CRITICAL(&s_mux); memcpy(url, s_url, sizeof url); memcpy(id, s_id, 16); por = s_por_id; taskEXIT_CRITICAL(&s_mux);
        if (!link_net_is_internet_ok()) { mal(g, 1); continue; }
        if (por && !pide_url(id, url, sizeof url)) { mal(g, 2); continue; }
        int fallos = 0, vueltas = 0;
        while (g == s_gen) {
            bool sono = false; const int r = baja(g, url, sizeof url, vueltas, &sono);
            if (r == 1) break;
            if (r == 2) { vueltas++; continue; }
            if (r < 0) { mal(g, -r); break; }
            if (sono) fallos = 0;
            if (++fallos > 4) { mal(g, link_net_is_internet_ok() ? 2 : 1); break; }
            vTaskDelay(pdMS_TO_TICKS(400 * fallos));
        }
    }
}

/* ---- descomprimir ---- */
static TaskHandle_t s_red;
static void mp3_task(void *arg)
{
    (void)arg; static mp3dec_t *dec; static int16_t *pcm; static uint8_t *in; uint32_t g = 0; int lleva = 0, basura = 0; bool va = false;
    dec = heap_caps_malloc(sizeof *dec, PS);
    pcm = heap_caps_malloc(MINIMP3_MAX_SAMPLES_PER_FRAME * sizeof(int16_t), PS); in = heap_caps_malloc(4096, PS);
    if (!dec || !pcm || !in) { vTaskDeleteWithCaps(NULL); return; }
    for (;;) {
        if (g != s_gen) { g = s_gen; s_r = s_w; lleva = basura = 0; va = false; mp3dec_init(dec); }
        if (s_marcha != 1 && s_marcha != 2) { vTaskDelay(pdMS_TO_TICKS(60)); continue; }
        uint32_t hay = __atomic_load_n(&s_w, __ATOMIC_ACQUIRE) - s_r; const uint32_t kb = s_kbps ? s_kbps : 128u;
        if (!va) { if (hay < kb * 250u && hay < ANILLO / 2u) { vTaskDelay(pdMS_TO_TICKS(40)); continue; } va = true; }      /* dos segundos de reserva */
        while (hay && lleva < 4096) { uint32_t k = 4096u - (uint32_t)lleva, al = ANILLO - (s_r & (ANILLO - 1u)); if (k > hay) k = hay; if (k > al) k = al; memcpy(in + lleva, s_an + (s_r & (ANILLO - 1u)), k); s_r += k; lleva += (int)k; hay -= k; }
        if (lleva < 1500) { va = false; if (g == s_gen && s_marcha == 2) s_marcha = 1; continue; }      /* se ha vaciado: a juntar otra vez */
        mp3dec_frame_info_t f; const int n = mp3dec_decode_frame(dec, in, lleva, pcm, &f);
        if (f.frame_bytes > 0) { lleva -= f.frame_bytes; memmove(in, in + f.frame_bytes, (size_t)lleva); }
        if (n > 0) {
            basura = 0; if (g != s_gen) continue;
            if (f.bitrate_kbps) s_kbps = (uint16_t)f.bitrate_kbps;
            s_marcha = 2;
            if (f.channels == 2) for (int i = 0; i < n; i++) pcm[i] = (int16_t)((pcm[2 * i] + pcm[2 * i + 1]) / 2);
            if (!link_sdr_bus_pcm(pcm, n, (uint32_t)f.hz, &s_gen, g)) continue;      /* espera su sitio: el ritmo lo lleva el cable */
        } else if ((basura += f.frame_bytes ? f.frame_bytes : 1) > 60000 || !f.frame_bytes) { if (basura > 60000) { mal(g, 3); s_gen++; } else if (!f.frame_bytes) { lleva -= 1; memmove(in, in + 1, (size_t)lleva); } }
    }
}
static void manda(void) { s_err = 0; s_kbps = 0; s_tit[0] = 0; s_gen++; if (s_red) xTaskNotifyGive(s_red); }
void link_radio_para(void) { if (!s_marcha) return; s_marcha = 0; manda(); }
void link_radio_pon_id(const uint8_t u[16]) { taskENTER_CRITICAL(&s_mux); memcpy(s_id, u, 16); s_por_id = true; taskEXIT_CRITICAL(&s_mux); s_marcha = 1; manda(); }
void link_radio_pon_url(const char *u) { taskENTER_CRITICAL(&s_mux); strlcpy(s_url, u, sizeof s_url); s_por_id = false; taskEXIT_CRITICAL(&s_mux); s_marcha = 1; manda(); }
bool link_radio_activa(void) { return s_marcha == 1 || s_marcha == 2; }
void link_radio_estado(radio_estado_t *o)
{
    memset(o, 0, sizeof *o); o->marcha = s_marcha; o->err = s_err; o->kbps = s_kbps;
    const uint32_t k = (s_w - s_r) / ((s_kbps ? s_kbps : 128u) * 5u); o->reserva = (uint8_t)(k > 100u ? 100u : k);      /* 100: cuatro segundos */
    taskENTER_CRITICAL(&s_mux); memcpy(o->titulo, s_tit, sizeof o->titulo); taskEXIT_CRITICAL(&s_mux);
}
void link_radio_init(void)
{
    s_an = heap_caps_malloc(ANILLO, PS); s_fi = heap_caps_calloc(FILAS, sizeof *s_fi, PS); b = heap_caps_malloc(2048, PS); me = heap_caps_malloc(4096, PS);
    if (!s_an || !s_fi || !b || !me) { ESP_LOGE(TAG, "sin memoria"); return; }
    xTaskCreatePinnedToCoreWithCaps(red_task, "rad_red", 10240, NULL, 3, &s_red, 0, PS);
    xTaskCreatePinnedToCoreWithCaps(mp3_task, "rad_mp3", 28672, NULL, 4, NULL, 1, PS);
}
