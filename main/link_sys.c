/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link — Cuidados de la placa. Ver link_sys.h. */
#include "link_sys.h"
#include "link_eth.h"
#include "link_wifi.h"
#include "link_audio.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_core_dump.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "psa/crypto.h"
#include "mbedtls/pk.h"
#include "mbedtls/x509_crt.h"
#include "usbh_core.h"

static const char *TAG = "LINK_SYS";

/* ---- Registro: los últimos mensajes viven en la memoria RTC, que aguanta un reinicio (no un corte de corriente) ---- */
#define RLOG_N     6000u
#define RLOG_MAGIC 0x4C4F4731u
static RTC_NOINIT_ATTR struct { uint32_t magic, w; char b[RLOG_N]; } s_rlog;
static char *s_prev;
static uint32_t s_boots, s_crashes;
static esp_reset_reason_t s_reason;
static vprintf_like_t s_vprintf_old;
static portMUX_TYPE s_rlog_mux = portMUX_INITIALIZER_UNLOCKED;

static void rlog_put(const char *s, int n)
{
    portENTER_CRITICAL_SAFE(&s_rlog_mux);
    for (int i = 0; i < n; i++) {
        if (s[i] == '\033') { while (i < n && s[i] != 'm') i++; continue; }      /* sin colores */
        s_rlog.b[s_rlog.w % RLOG_N] = s[i];
        s_rlog.w++;
    }
    portEXIT_CRITICAL_SAFE(&s_rlog_mux);
}

static int rlog_vprintf(const char *fmt, va_list ap)
{
    char t[128];
    va_list c;
    va_copy(c, ap);
    int n = vsnprintf(t, sizeof(t), fmt, c);
    va_end(c);
    if (n > 0) rlog_put(t, n < (int)sizeof(t) ? n : (int)sizeof(t) - 1);
    return s_vprintf_old ? s_vprintf_old(fmt, ap) : vprintf(fmt, ap);
}

static char *rlog_text(void)
{
    char *o = heap_caps_malloc(RLOG_N + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!o) return NULL;
    uint32_t w = s_rlog.w, n = w < RLOG_N ? w : RLOG_N, k = 0;
    for (uint32_t i = 0; i < n; i++) {
        char c = s_rlog.b[(w - n + i) % RLOG_N];
        if (c == '\n' || (c >= 32 && c < 127)) o[k++] = c;
    }
    o[k] = '\0';
    return o;
}

static const char *reason_text(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "encendido";
    case ESP_RST_EXT:      return "botón de reset";
    case ESP_RST_SW:       return "reinicio pedido";
    case ESP_RST_PANIC:    return "fallo del programa";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "programa atascado";
    case ESP_RST_BROWNOUT: return "falta de tensión";
    case ESP_RST_USB:      return "reinicio por USB";
    default:               return "otro";
    }
}

static bool reason_is_crash(esp_reset_reason_t r)
{
    return r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT || r == ESP_RST_BROWNOUT;
}

void link_sys_early(void)
{
    s_reason = esp_reset_reason();
    if (s_reason != ESP_RST_POWERON && s_rlog.magic == RLOG_MAGIC) s_prev = rlog_text();
    memset(&s_rlog, 0, sizeof(s_rlog));
    s_rlog.magic = RLOG_MAGIC;
    s_vprintf_old = esp_log_set_vprintf(rlog_vprintf);

    nvs_handle_t h;
    if (nvs_open("lincesys", NVS_READWRITE, &h) == ESP_OK) {
        (void)nvs_get_u32(h, "boots", &s_boots);
        (void)nvs_get_u32(h, "crash", &s_crashes);
        s_boots++;
        if (reason_is_crash(s_reason)) s_crashes++;
        nvs_set_u32(h, "boots", s_boots);
        nvs_set_u32(h, "crash", s_crashes);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Arranque %u: %s", (unsigned)s_boots, reason_text(s_reason));
}

cJSON *link_sys_log_json(void)
{
    cJSON *r = cJSON_CreateObject();
    const esp_app_desc_t *d = esp_app_get_description();
    const esp_partition_t *p = esp_ota_get_running_partition();
    cJSON_AddBoolToObject(r, "ok", true);
    cJSON_AddStringToObject(r, "reason", reason_text(s_reason));
    cJSON_AddBoolToObject(r, "crash", reason_is_crash(s_reason));
    cJSON_AddNumberToObject(r, "boots", s_boots);
    cJSON_AddNumberToObject(r, "crashes", s_crashes);
    cJSON_AddStringToObject(r, "version", d->version);
    char b[48];
    snprintf(b, sizeof(b), "%s %s", d->date, d->time);
    cJSON_AddStringToObject(r, "built", b);
    cJSON_AddStringToObject(r, "slot", p ? p->label : "");
    cJSON_AddBoolToObject(r, "ota", esp_ota_get_next_update_partition(NULL) != NULL);
    cJSON_AddNumberToObject(r, "sram_min", (double)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
    esp_core_dump_summary_t *cs = calloc(1, sizeof(*cs));
    if (cs && esp_core_dump_image_check() == ESP_OK && esp_core_dump_get_summary(cs) == ESP_OK) {
        char t[260];
        int k = snprintf(t, sizeof(t), "%s PC=%08x", cs->exc_task, (unsigned)cs->exc_pc);
        for (uint32_t i = 0; i < cs->exc_bt_info.depth && i < 16 && k < (int)sizeof(t) - 10; i++)
            k += snprintf(t + k, sizeof(t) - (size_t)k, " %08x", (unsigned)cs->exc_bt_info.bt[i]);
        cJSON_AddStringToObject(r, "core", t);
    }
    free(cs);
    char *now = rlog_text();
    cJSON_AddStringToObject(r, "now", now ? now : "");
    cJSON_AddStringToObject(r, "prev", s_prev ? s_prev : "");
    free(now);
    return r;
}

/* ---- lince.local: un contestador mDNS mínimo. Solo dice la IP. ---- */
#define MDNS_NAME "\x05lince\x05local"
static uint32_t my_ip(void)
{
    link_wifi_status_t w;
    link_wifi_get_status(&w);
    if (w.connected && w.ip[0]) return inet_addr(w.ip);
    link_eth_status_t e;
    link_eth_get_status(&e);
    if (e.connected && e.ip[0]) return inet_addr(e.ip);
    return w.ap_active ? inet_addr(w.ap_ip) : 0;
}

/* ¿Preguntan por lince.local? Solo la dirección (A) o todo (ANY). */
static bool mdns_asks_us(const uint8_t *q, int n)
{
    static const char NAME[] = MDNS_NAME;
    if (n < 12 || (q[2] & 0x80)) return false;
    int qd = q[4] << 8 | q[5], i = 12;
    while (qd-- > 0 && i < n) {
        int k = 0;
        bool same = true;
        while (i < n && q[i]) {
            if (q[i] >= 0xC0) return false;
            for (int m = q[i] + 1; m > 0 && i < n; m--, i++, k++)
                if (k >= (int)sizeof(NAME) - 1 || tolower(q[i]) != NAME[k]) same = false;
        }
        if (i + 5 > n) return false;
        int type = q[i + 1] << 8 | q[i + 2];
        i += 5;
        if (same && k == (int)sizeof(NAME) - 1 && (type == 1 || type == 255)) return true;
    }
    return false;
}

static void mdns_task(void *arg)
{
    (void)arg;
    int s = -1;
    uint32_t joined = 0;
    for (;;) {
        uint32_t ip = my_ip();
        if (ip != joined) {                      /* red nueva: se empieza de cero */
            if (s >= 0) close(s);
            s = -1;
            joined = 0;
            if (ip) {
                s = socket(AF_INET, SOCK_DGRAM, 0);
                int one = 1;
                setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
                struct timeval tv = { .tv_sec = 5 };
                setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(5353), .sin_addr.s_addr = htonl(INADDR_ANY) };
                struct ip_mreq m = { .imr_multiaddr.s_addr = inet_addr("224.0.0.251"), .imr_interface.s_addr = ip };
                struct in_addr out = { .s_addr = ip };
                setsockopt(s, IPPROTO_IP, IP_MULTICAST_IF, &out, sizeof(out));
                if (bind(s, (struct sockaddr *)&a, sizeof(a)) || setsockopt(s, IPPROTO_IP, IP_ADD_MEMBERSHIP, &m, sizeof(m))) {
                    close(s);
                    s = -1;
                } else {
                    joined = ip;
                    ESP_LOGI(TAG, "http://lince.local listo");
                }
            }
        }
        if (s < 0) { vTaskDelay(pdMS_TO_TICKS(3000)); continue; }
        uint8_t q[256];
        struct sockaddr_in from;
        socklen_t fl = sizeof(from);
        int n = recvfrom(s, q, sizeof(q), 0, (struct sockaddr *)&from, &fl);
        if (n <= 0 || !mdns_asks_us(q, n)) continue;
        bool legacy = ntohs(from.sin_port) != 5353;      /* un programa corriente: se le contesta a él, con su número */
        uint8_t r[64] = { 0 };
        int k = 12;
        if (legacy) { r[0] = q[0]; r[1] = q[1]; }
        r[2] = 0x84;
        r[7] = 1;
        if (legacy) {
            r[5] = 1;
            memcpy(r + k, MDNS_NAME, sizeof(MDNS_NAME)); k += sizeof(MDNS_NAME);
            r[k + 1] = 1; r[k + 3] = 1; k += 4;
        }
        memcpy(r + k, MDNS_NAME, sizeof(MDNS_NAME)); k += sizeof(MDNS_NAME);
        r[k + 1] = 1;                            /* A */
        r[k + 2] = legacy ? 0 : 0x80; r[k + 3] = 1;
        r[k + 7] = legacy ? 10 : 120;
        r[k + 9] = 4;
        k += 10;
        memcpy(r + k, &ip, 4); k += 4;
        if (!legacy) { from.sin_addr.s_addr = inet_addr("224.0.0.251"); from.sin_port = htons(5353); }
        sendto(s, r, (size_t)k, 0, (struct sockaddr *)&from, sizeof(from));
    }
}

/* ---- Actualizar por WiFi ---- */
static esp_ota_handle_t s_ota;
static const esp_partition_t *s_ota_part;
static size_t s_ota_got, s_ota_total;

void link_sys_ota_abort(void)
{
    if (s_ota_part) esp_ota_abort(s_ota);
    s_ota_part = NULL;
}

const char *link_sys_ota_begin(size_t total)
{
    if (s_ota_part) return "ya hay una actualización en marcha";
    if (link_audio_is_ptt_active() || link_audio_is_tx_armed()) return "desarma la transmisión antes de actualizar";
    const esp_partition_t *p = esp_ota_get_next_update_partition(NULL);
    if (!p) return "esta placa necesita una última grabación por cable";
    if (total < 65536 || total > p->size) return "el archivo no tiene el tamaño de un firmware";
    if (esp_ota_begin(p, OTA_WITH_SEQUENTIAL_WRITES, &s_ota) != ESP_OK) return "no se puede preparar la memoria";
    s_ota_part = p;
    s_ota_got = 0;
    s_ota_total = total;
    ESP_LOGW(TAG, "Actualizando en %s: %u B", p->label, (unsigned)total);
    return NULL;
}

const char *link_sys_ota_write(const void *d, size_t n)
{
    if (!s_ota_part) return "no se ha empezado";
    if (s_ota_got == 0) {                        /* la ficha del programa va al principio: que sea LINCE Web */
        const size_t at = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t);
        if (n < at + sizeof(esp_app_desc_t)) return "trozo demasiado corto";
        const esp_image_header_t *ih = d;
        const esp_app_desc_t *ad = (const esp_app_desc_t *)((const uint8_t *)d + at);
        if (ih->magic != ESP_IMAGE_HEADER_MAGIC || ih->chip_id != ESP_CHIP_ID_ESP32S3 || ad->magic_word != ESP_APP_DESC_MAGIC_WORD)
            return "el archivo no es un firmware para el ESP32-S3";
        if (strncmp(ad->project_name, esp_app_get_description()->project_name, sizeof(ad->project_name)) != 0)
            return "el archivo es de otro programa, no de LINCE Web";
    }
    if (esp_ota_write(s_ota, d, n) != ESP_OK) return "fallo al escribir";
    s_ota_got += n;
    return NULL;
}

const char *link_sys_ota_end(void)
{
    if (!s_ota_part) return "no se ha empezado";
    const esp_partition_t *p = s_ota_part;
    if (s_ota_got != s_ota_total) { link_sys_ota_abort(); return "el archivo ha llegado incompleto"; }
    s_ota_part = NULL;
    if (esp_ota_end(s_ota) != ESP_OK) return "el archivo está dañado";
    if (esp_ota_set_boot_partition(p) != ESP_OK) return "no se puede elegir la versión nueva";
    return NULL;
}

/* La versión nueva se queda si llega a tener red. Si no, a los 3 minutos vuelve la anterior. */
static void verify_task(void *arg)
{
    (void)arg;
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run && esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
        int good = 0;
        for (int i = 0; i < 180 && good < 20; i++) {
            good = my_ip() ? good + 1 : 0;
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        if (good >= 20) {
            esp_ota_mark_app_valid_cancel_rollback();
            ESP_LOGI(TAG, "Versión nueva dada por buena");
        } else {
            ESP_LOGE(TAG, "La versión nueva no tiene red: vuelve la anterior");
            esp_ota_mark_app_invalid_rollback_and_reboot();
        }
    }
    vTaskDelete(NULL);
}

esp_err_t link_sys_start(void)
{
    xTaskCreatePinnedToCore(mdns_task, "mdns", 3072, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(verify_task, "ota_ver", 3072, NULL, 2, NULL, 0);
    return ESP_OK;
}

/* ---- Árbol USB ---- */
static void usb_hub_json(cJSON *arr, const struct usbh_hub *h, int depth)
{
    for (int i = 0; h && i < h->nports && i < CONFIG_USBHOST_MAX_EHPORTS; i++) {
        const struct usbh_hubport *p = &h->child[i];
        if (!p->connected) continue;
        cJSON *o = cJSON_CreateObject();
        const struct usb_configuration_descriptor *c = &p->config.config_desc;
        cJSON_AddNumberToObject(o, "depth", depth);
        cJSON_AddNumberToObject(o, "port", p->port);
        cJSON_AddNumberToObject(o, "vid", p->device_desc.idVendor);
        cJSON_AddNumberToObject(o, "pid", p->device_desc.idProduct);
        cJSON_AddNumberToObject(o, "class", p->device_desc.bDeviceClass);
        cJSON_AddNumberToObject(o, "speed", p->speed);
        cJSON_AddNumberToObject(o, "ma", c->bMaxPower * 2);
        cJSON_AddBoolToObject(o, "self", (c->bmAttributes & 0x40) != 0);
        cJSON_AddBoolToObject(o, "hub", p->self != NULL);
        if (p->self) cJSON_AddNumberToObject(o, "nports", p->self->nports);
        cJSON *ds = cJSON_AddArrayToObject(o, "intf");
        int nd = 0;
        for (int k = 0; k < c->bNumInterfaces && k < CONFIG_USBHOST_MAX_INTERFACES; k++) {
            const struct usbh_interface *f = &p->config.intf[k];
            cJSON *fi = cJSON_CreateObject();
            cJSON_AddNumberToObject(fi, "class", f->altsetting[0].intf_desc.bInterfaceClass);
            cJSON_AddStringToObject(fi, "drv", f->class_driver && f->class_driver->driver_name ? f->class_driver->driver_name : "");
            if (f->class_driver) nd++;
            cJSON_AddItemToArray(ds, fi);
        }
        cJSON_AddNumberToObject(o, "drivers", nd);
        cJSON_AddItemToArray(arr, o);
        if (p->self && depth < 5) usb_hub_json(arr, p->self, depth + 1);
    }
}

cJSON *link_sys_usb_json(void)
{
    cJSON *r = cJSON_CreateObject();
    cJSON_AddBoolToObject(r, "ok", true);
    cJSON_AddNumberToObject(r, "max_hubs", CONFIG_USBHOST_MAX_EXTHUBS);
    cJSON_AddNumberToObject(r, "max_ports", CONFIG_USBHOST_MAX_EHPORTS);
    usb_hub_json(cJSON_AddArrayToObject(r, "dev"), &g_usbhost_bus[0].hcd.roothub, 0);
    return r;
}

/* ---- Copia de ajustes. Nunca lleva claves ni redes WiFi. ---- */
static const char *const BK_NS[] = { "lincelink", "lincescope", "lincedxc", "lincermt", "lincemem", "lincehid" };

static bool bk_ns_ok(const char *ns)
{
    for (size_t i = 0; i < sizeof(BK_NS) / sizeof(BK_NS[0]); i++) if (strcmp(ns, BK_NS[i]) == 0) return true;
    return false;
}

cJSON *link_sys_backup_json(void)
{
    cJSON *r = cJSON_CreateObject();
    cJSON_AddStringToObject(r, "lince_web", "ajustes");
    cJSON_AddNumberToObject(r, "v", 1);
    cJSON *a = cJSON_AddArrayToObject(r, "nvs");
    for (size_t k = 0; k < sizeof(BK_NS) / sizeof(BK_NS[0]); k++) {
        nvs_handle_t h;
        if (nvs_open(BK_NS[k], NVS_READONLY, &h) != ESP_OK) continue;
        nvs_iterator_t it = NULL;
        for (esp_err_t e = nvs_entry_find("nvs", BK_NS[k], NVS_TYPE_ANY, &it); e == ESP_OK; e = nvs_entry_next(&it)) {
            nvs_entry_info_t in;
            nvs_entry_info(it, &in);
            cJSON *o = cJSON_CreateObject();
            bool ok = true;
            uint8_t u8; uint16_t u16; uint32_t u32;
            size_t n = 0;
            cJSON_AddStringToObject(o, "ns", BK_NS[k]);
            cJSON_AddStringToObject(o, "k", in.key);
            cJSON_AddNumberToObject(o, "t", in.type);
            if (in.type == NVS_TYPE_U8 && nvs_get_u8(h, in.key, &u8) == ESP_OK) cJSON_AddNumberToObject(o, "v", u8);
            else if (in.type == NVS_TYPE_U16 && nvs_get_u16(h, in.key, &u16) == ESP_OK) cJSON_AddNumberToObject(o, "v", u16);
            else if (in.type == NVS_TYPE_U32 && nvs_get_u32(h, in.key, &u32) == ESP_OK) cJSON_AddNumberToObject(o, "v", u32);
            else if (in.type == NVS_TYPE_STR && nvs_get_str(h, in.key, NULL, &n) == ESP_OK && n && n < 256) {
                char t[256];
                ok = nvs_get_str(h, in.key, t, &n) == ESP_OK;
                cJSON_AddStringToObject(o, "v", ok ? t : "");
            } else if (in.type == NVS_TYPE_BLOB && nvs_get_blob(h, in.key, NULL, &n) == ESP_OK && n && n <= 2048) {
                uint8_t *b = malloc(n);
                char *x = malloc(n * 2 + 1);
                ok = b && x && nvs_get_blob(h, in.key, b, &n) == ESP_OK;
                for (size_t i = 0; ok && i < n; i++) sprintf(x + i * 2, "%02x", b[i]);
                if (ok) cJSON_AddStringToObject(o, "v", x);
                free(b);
                free(x);
            } else ok = false;
            if (ok) cJSON_AddItemToArray(a, o); else cJSON_Delete(o);
        }
        nvs_release_iterator(it);
        nvs_close(h);
    }
    return r;
}

static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }

int link_sys_restore_json(const cJSON *j, char *err, size_t cap)
{
    const cJSON *tag = cJSON_GetObjectItem(j, "lince_web"), *arr = cJSON_GetObjectItem(j, "nvs"), *o;
    if (!cJSON_IsString(tag) || strcmp(tag->valuestring, "ajustes") || !cJSON_IsArray(arr)) { snprintf(err, cap, "no es una copia de LINCE Web"); return -1; }
    int done = 0;
    cJSON_ArrayForEach(o, arr) {
        const cJSON *ns = cJSON_GetObjectItem(o, "ns"), *k = cJSON_GetObjectItem(o, "k"), *t = cJSON_GetObjectItem(o, "t"), *v = cJSON_GetObjectItem(o, "v");
        if (!cJSON_IsString(ns) || !cJSON_IsString(k) || !cJSON_IsNumber(t) || !v || !bk_ns_ok(ns->valuestring) || strlen(k->valuestring) > 15) continue;
        nvs_handle_t h;
        if (nvs_open(ns->valuestring, NVS_READWRITE, &h) != ESP_OK) continue;
        /* solo se cambia lo que ya existe o es del mismo tipo: un archivo retocado no puede colar otra cosa */
        nvs_type_t have;
        bool clash = nvs_find_key(h, k->valuestring, &have) == ESP_OK && (int)have != t->valueint;
        esp_err_t e = ESP_FAIL;
        if (clash) { /* no */ }
        else if (t->valueint == NVS_TYPE_U8 && cJSON_IsNumber(v)) e = nvs_set_u8(h, k->valuestring, (uint8_t)v->valuedouble);
        else if (t->valueint == NVS_TYPE_U16 && cJSON_IsNumber(v)) e = nvs_set_u16(h, k->valuestring, (uint16_t)v->valuedouble);
        else if (t->valueint == NVS_TYPE_U32 && cJSON_IsNumber(v)) e = nvs_set_u32(h, k->valuestring, (uint32_t)v->valuedouble);
        else if (t->valueint == NVS_TYPE_STR && cJSON_IsString(v) && strlen(v->valuestring) < 256) e = nvs_set_str(h, k->valuestring, v->valuestring);
        else if (t->valueint == NVS_TYPE_BLOB && cJSON_IsString(v) && strlen(v->valuestring) % 2 == 0) {
            size_t n = strlen(v->valuestring) / 2, have_n = 0;
            bool ok = n && n <= 2048 && (nvs_get_blob(h, k->valuestring, NULL, &have_n) != ESP_OK || have_n == n);
            uint8_t *b = ok ? malloc(n) : NULL;
            for (size_t i = 0; b && ok && i < n; i++) {
                int a = hexv(v->valuestring[i * 2]), c = hexv(v->valuestring[i * 2 + 1]);
                if (a < 0 || c < 0) ok = false; else b[i] = (uint8_t)(a << 4 | c);
            }
            if (b && ok) e = nvs_set_blob(h, k->valuestring, b, n);
            free(b);
        }
        if (e == ESP_OK) { nvs_commit(h); done++; }
        nvs_close(h);
    }
    return done;
}

/* ---- Certificado: cada placa hace el suyo; la clave privada no sale de ella ---- */
static uint8_t *s_crt, *s_key;
static size_t s_crt_n, s_key_n;

static bool cert_load(void)
{
    nvs_handle_t h;
    if (nvs_open("lincetls", NVS_READONLY, &h) != ESP_OK) return false;
    bool ok = nvs_get_blob(h, "crt", NULL, &s_crt_n) == ESP_OK && nvs_get_blob(h, "key", NULL, &s_key_n) == ESP_OK;
    if (ok) {
        s_crt = malloc(s_crt_n);
        s_key = malloc(s_key_n);
        ok = s_crt && s_key && nvs_get_blob(h, "crt", s_crt, &s_crt_n) == ESP_OK && nvs_get_blob(h, "key", s_key, &s_key_n) == ESP_OK;
    }
    nvs_close(h);
    return ok;
}

static esp_err_t cert_make(void)
{
    esp_err_t res = ESP_FAIL;
    uint8_t *buf = malloc(1536);
    psa_key_id_t id = 0;
    mbedtls_pk_context pk;
    mbedtls_x509write_cert w;
    mbedtls_pk_init(&pk);
    mbedtls_x509write_crt_init(&w);
    psa_key_attributes_t at = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&at, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
    psa_set_key_bits(&at, 256);
    psa_set_key_usage_flags(&at, PSA_KEY_USAGE_SIGN_HASH | PSA_KEY_USAGE_EXPORT);
    psa_set_key_algorithm(&at, PSA_ALG_ECDSA(PSA_ALG_ANY_HASH));
    uint8_t ser[8];
    mbedtls_x509_san_list san = { .next = NULL };
    san.node.type = MBEDTLS_X509_SAN_DNS_NAME;
    san.node.san.unstructured_name.p = (unsigned char *)"lince.local";
    san.node.san.unstructured_name.len = 11;
    if (!buf || psa_crypto_init() != PSA_SUCCESS || psa_generate_key(&at, &id) != PSA_SUCCESS || mbedtls_pk_copy_from_psa(id, &pk) != 0) goto end;
    psa_generate_random(ser, sizeof(ser));
    ser[0] &= 0x7F;
    ser[0] |= 0x01;
    mbedtls_x509write_crt_set_version(&w, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&w, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_subject_key(&w, &pk);
    mbedtls_x509write_crt_set_issuer_key(&w, &pk);
    if (mbedtls_x509write_crt_set_serial_raw(&w, ser, sizeof(ser)) || mbedtls_x509write_crt_set_validity(&w, "20260101000000", "20451231235959") ||
        mbedtls_x509write_crt_set_subject_name(&w, "CN=lince.local,O=LINCE Web") || mbedtls_x509write_crt_set_issuer_name(&w, "CN=lince.local,O=LINCE Web") ||
        mbedtls_x509write_crt_set_basic_constraints(&w, 0, -1) || mbedtls_x509write_crt_set_subject_alternative_name(&w, &san)) goto end;
    int n = mbedtls_x509write_crt_der(&w, buf, 1536);      /* escribe desde el final */
    if (n <= 0 || !(s_crt = malloc((size_t)n))) goto end;
    memcpy(s_crt, buf + 1536 - n, (size_t)n);
    s_crt_n = (size_t)n;
    n = mbedtls_pk_write_key_der(&pk, buf, 1536);
    if (n <= 0 || !(s_key = malloc((size_t)n))) goto end;
    memcpy(s_key, buf + 1536 - n, (size_t)n);
    s_key_n = (size_t)n;
    nvs_handle_t h;
    if (nvs_open("lincetls", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "crt", s_crt, s_crt_n);
        nvs_set_blob(h, "key", s_key, s_key_n);
        nvs_commit(h);
        nvs_close(h);
    }
    res = ESP_OK;
end:
    if (buf) memset(buf, 0, 1536);
    free(buf);
    mbedtls_x509write_crt_free(&w);
    mbedtls_pk_free(&pk);
    if (id) psa_destroy_key(id);
    return res;
}

esp_err_t link_sys_cert(const uint8_t **crt, size_t *crt_len, const uint8_t **key, size_t *key_len)
{
    if (!cert_load()) {
        free(s_crt); free(s_key);
        s_crt = s_key = NULL;
        esp_err_t e = cert_make();
        if (e != ESP_OK) return e;
        ESP_LOGI(TAG, "Certificado HTTPS hecho");
    }
    *crt = s_crt; *crt_len = s_crt_n; *key = s_key; *key_len = s_key_n;
    return ESP_OK;
}
