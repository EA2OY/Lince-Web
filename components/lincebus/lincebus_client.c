/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Implementación cliente LINCE-BUS v1.
 * Basada literalmente en lb_crc8 / lb_hace / lb_lee del punto 10 de
 * bugs-mejoras/specs/08-guia-lince-bus-para-el-firmware-esp32.md.
 */
#include "lincebus_client.h"
#include <string.h>
#include <ctype.h>

/* ---- Lectura/escritura little-endian ---- */
static inline uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wr_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* ---- Punto 10 exacto de la guía 08 ---- */
uint8_t lb_crc8(const uint8_t *p, int n)
{
    uint8_t c = 0;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) {
            c = (c & 0x80u) ? (uint8_t)((c << 1) ^ 7u) : (uint8_t)(c << 1);
        }
    }
    return c;
}

int lb_hace(uint8_t *t, uint8_t radio, uint8_t orden, uint8_t seq, const uint8_t *d, int n)
{
    uint8_t b[4 + LB_MAX_DATOS];
    int k = 5;
    if (!t || n < 0 || n > LB_MAX_DATOS) return 0;
    b[0] = orden;
    b[1] = seq;
    b[2] = (uint8_t)n;
    if (n && d) memcpy(b + 3, d, (size_t)n);
    b[3 + n] = lb_crc8(b, 3 + n);
    t[0] = t[1] = 0xFEu;
    t[2] = radio;
    t[3] = LB_ADDR_ESP32;
    t[4] = LB_CMD_BUS;
    for (int i = 0; i < n + 4; i++) {
        const int e = (b[i] >= LB_ESC);
        if (k + 1 + e > 5 + LB_CUERPO) return 0;
        if (e) t[k++] = LB_ESC;
        t[k++] = e ? (uint8_t)(b[i] - LB_ESC) : b[i];
    }
    t[k++] = 0xFDu;
    return k;
}

int lb_lee(const uint8_t *t, int largo, uint8_t radio, uint8_t orden, uint8_t seq, uint8_t *d, int *n)
{
    uint8_t b[4 + LB_MAX_DATOS];
    int k = 0;
    if (!t || !d || !n) return 0;
    if (largo < 6 || t[0] != 0xFEu || t[1] != 0xFEu || t[2] != LB_ADDR_ESP32 ||
        t[3] != radio || t[largo - 1] != 0xFDu) {
        return 0;
    }
    if (t[4] == 0xFAu) return LB_RES_NAK_FA;
    if (t[4] != LB_CMD_BUS) return 0;
    for (int i = 5; i < largo - 1; i++) {
        int v = t[i];
        if (v == LB_ESC) {
            if (++i >= largo - 1 || t[i] > 4) return 0;
            v = LB_ESC + t[i];
        }
        if (k >= (int)sizeof(b)) return 0;
        b[k++] = (uint8_t)v;
    }
    if (k < 4 || b[2] != k - 4 || lb_crc8(b, k) != 0 || b[0] != orden || b[1] != seq) {
        return 0;
    }
    *n = b[2];
    if (*n > 0) memcpy(d, b + 3, (size_t)*n);
    return LB_RES_OK;
}

/* ---- Seguridad de rutas SD ---- */
static bool eq_ci(const char *a, const char *b)
{
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

bool lb_ruta_permitida(const char *ruta)
{
    if (!ruta) return false;
    size_t len = strlen(ruta);
    if (len > LB_SD_PATH_MAX) return false;
    for (size_t i = 0; i < len; i++) {
        char ch = ruta[i];
        if (ch == ':') return false;
        if (ch == '.' && i + 1 < len && ruta[i + 1] == '.') return false;
        if ((unsigned char)ch < 0x20u || (unsigned char)ch > 0x7Eu) return false;
    }
    /* Comprobar nombre base: NUNCA leer/exponer mod.dat ni 7300_143.dat (ni *.dat firmware) */
    const char *base = ruta;
    for (const char *p = ruta; *p; p++) {
        if (*p == '/' || *p == '\\') base = p + 1;
    }
    if (eq_ci(base, "mod.dat") || eq_ci(base, "7300_143.dat")) return false;
    if (len >= 4) {
        const char *ext = ruta + len - 4;
        if (eq_ci(ext, ".dat") || eq_ci(ext, ".icm") || eq_ci(ext, ".icf")) return false;
    }
    return true;
}

/* ---- Framer CI-V ---- */
void lb_framer_reset(lb_framer_t *f)
{
    if (!f) return;
    f->len = 0;
    f->state = 0;
}

int lb_framer_feed(lb_framer_t *f, uint8_t byte)
{
    if (!f) return 0;
    if (byte == 0xFCu) {
        /* Código de colisión CI-V: descartar trama en curso */
        f->len = 0;
        f->state = 0;
        return 0;
    }
    if (f->state == 0) {
        if (byte == 0xFEu) {
            f->buf[0] = 0xFEu;
            f->len = 1;
            f->state = 1;
        }
        return 0;
    }
    if (f->state == 1) {
        if (byte == 0xFEu) {
            f->buf[1] = 0xFEu;
            f->len = 2;
            f->state = 2;
        } else {
            f->len = 0;
            f->state = 0;
        }
        return 0;
    }
    /* state == 2: acumulando cuerpo hasta FD */
    if (byte == 0xFEu) {
        /* Preámbulo extra (algunas radios mandan >2 FE) o resincronización */
        if (f->len == 2) {
            return 0;
        }
        /* Nuevo inicio de trama a mitad de una rota */
        f->buf[0] = 0xFEu;
        f->len = 1;
        f->state = 1;
        return 0;
    }
    if (f->len >= (int)sizeof(f->buf)) {
        f->len = 0;
        f->state = 0;
        return 0;
    }
    f->buf[f->len++] = byte;
    if (byte == 0xFDu) {
        int out_len = f->len;
        f->len = 0;
        f->state = 0;
        return out_len;
    }
    return 0;
}

/* ---- Cliente LINCE-BUS ---- */
void lb_client_init(lb_client_t *c, const lb_transport_t *io, uint8_t radio_addr)
{
    if (!c) return;
    memset(c, 0, sizeof(*c));
    if (io) c->io = *io;
    c->radio_addr   = radio_addr ? radio_addr : LB_ADDR_RADIO_DEF;
    c->seq_gen      = 0;
    c->seq_sd       = 0;
    c->timeout_ms   = 350;
    c->sd_poll_ms   = 15;
    c->sd_max_polls = 80;
    c->stats.min_rtt_ms = 0xFFFFFFFFu;
    lb_framer_reset(&c->framer);
}

void lb_client_reset_stats(lb_client_t *c)
{
    if (!c) return;
    memset(&c->stats, 0, sizeof(c->stats));
    c->stats.min_rtt_ms = 0xFFFFFFFFu;
}

static int lb_exchange_once(lb_client_t *c, const uint8_t *frame, int frame_len,
                            uint8_t orden, uint8_t seq, uint8_t *resp, int *resp_len)
{
    if (!c || !c->io.tx || !c->io.rx_byte || !c->io.millis) return LB_RES_IO_ERR;

    lb_framer_reset(&c->framer);
    if (c->io.on_raw_frame) {
        c->io.on_raw_frame(c->io.ctx, true, frame, frame_len);
    }

    uint32_t t0 = c->io.millis(c->io.ctx);
    int w = c->io.tx(c->io.ctx, frame, (size_t)frame_len);
    if (w != frame_len) {
        return LB_RES_IO_ERR;
    }
    c->stats.tx_frames++;

    while (1) {
        uint32_t elapsed = c->io.millis(c->io.ctx) - t0;
        if (elapsed >= c->timeout_ms) {
            c->stats.rx_timeouts++;
            return LB_RES_TIMEOUT;
        }
        uint32_t rem = c->timeout_ms - elapsed;
        uint8_t b = 0;
        int r = c->io.rx_byte(c->io.ctx, &b, rem);
        if (r < 0) return LB_RES_IO_ERR;
        if (r == 0) {
            c->stats.rx_timeouts++;
            return LB_RES_TIMEOUT;
        }

        int flen = lb_framer_feed(&c->framer, b);
        if (flen <= 0) continue;

        if (c->io.on_raw_frame) {
            c->io.on_raw_frame(c->io.ctx, false, c->framer.buf, flen);
        }

        /* Descartar eco propio en REMOTE (destino == radio, origen == E8) */
        if (flen >= 4 && c->framer.buf[2] == c->radio_addr && c->framer.buf[3] == LB_ADDR_ESP32) {
            c->stats.rx_ignored++;
            continue;
        }

        /* Descartar tramas que no van dirigidas a E8 o no vienen de nuestra radio */
        if (flen < 6 || c->framer.buf[2] != LB_ADDR_ESP32 || c->framer.buf[3] != c->radio_addr) {
            c->stats.rx_ignored++;
            continue;
        }

        int n = 0;
        int rc = lb_lee(c->framer.buf, flen, c->radio_addr, orden, seq, resp, &n);
        if (rc == LB_RES_OK) {
            uint32_t rtt = c->io.millis(c->io.ctx) - t0;
            c->stats.rx_frames_ok++;
            c->stats.last_rtt_ms = rtt;
            if (rtt > c->stats.max_rtt_ms) c->stats.max_rtt_ms = rtt;
            if (rtt < c->stats.min_rtt_ms) c->stats.min_rtt_ms = rtt;
            *resp_len = n;
            return LB_RES_OK;
        }
        if (rc == LB_RES_NAK_FA) {
            c->stats.rx_fa++;
            return LB_RES_NAK_FA;
        }
        /* Era para E8 pero con comando 7F corrupto o seq viejo */
        if (c->framer.buf[4] == LB_CMD_BUS) {
            c->stats.rx_bad_crc++;
        } else {
            c->stats.rx_ignored++;
        }
    }
}

int lb_request(lb_client_t *c, uint8_t orden, const uint8_t *req, int req_len,
               uint8_t *resp, int *resp_len, bool is_sd)
{
    if (!c || !resp || !resp_len) return LB_RES_IO_ERR;

    /* Trampa 3: contador seq separado para la tarjeta SD */
    uint8_t seq = is_sd ? ++c->seq_sd : ++c->seq_gen;
    if (seq == 0) seq = is_sd ? ++c->seq_sd : ++c->seq_gen;

    uint8_t frame[LB_TRAMA];
    int flen = lb_hace(frame, c->radio_addr, orden, seq, req, req_len);
    if (flen <= 0) return LB_RES_OVERFLOW;

    uint32_t max_tries = is_sd ? c->sd_max_polls : 1u;
    for (uint32_t attempt = 0; attempt < max_tries; attempt++) {
        int n = 0;
        int rc = lb_exchange_once(c, frame, flen, orden, seq, resp, &n);
        if (rc != LB_RES_OK) {
            return rc;
        }
        /* Trampa 4: en SD, estado 0x80 => repetir misma trama y mismo seq cada 10..20 ms */
        if (is_sd && n >= 1 && resp[0] == LB_ST_WAIT) {
            c->stats.rx_wait_80++;
            if (c->io.sleep_ms) c->io.sleep_ms(c->io.ctx, c->sd_poll_ms);
            continue;
        }
        *resp_len = n;
        return LB_RES_OK;
    }
    return LB_RES_BUSY_LIMIT;
}

/* ---- Órdenes de alto nivel ---- */
int lb_ping(lb_client_t *c, lb_ping_t *out)
{
    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_PING, NULL, 0, resp, &n, false);
    if (rc != LB_RES_OK) {
        if (rc == LB_RES_TIMEOUT || rc == LB_RES_NAK_FA || rc == LB_RES_IO_ERR) {
            c->connected = false;
        }
        return rc;
    }
    if (n < 9) return LB_RES_IGNORE;
    lb_ping_t p;
    p.bus_ver_maj   = resp[0];
    p.bus_ver_min   = resp[1];
    p.lince_ver_maj = resp[2];
    p.lince_ver_min = resp[3];
    p.app_cargada   = resp[4];
    p.caps          = rd_u16(resp + 5);
    p.num_apps      = resp[7];
    p.en_pantalla   = resp[8];
    c->last_ping = p;
    c->connected = true;
    if (out) *out = p;
    return LB_RES_OK;
}

int lb_diag(lb_client_t *c, lb_diag_t *out)
{
    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_DIAG, NULL, 0, resp, &n, false);
    if (rc != LB_RES_OK) return rc;
    if (n < 16) return LB_RES_IGNORE;
    if (out) {
        out->buenas          = rd_u32(resp + 0);
        out->respuestas      = rd_u32(resp + 4);
        out->malas           = rd_u16(resp + 8);
        out->teclas_perdidas = rd_u16(resp + 10);
        out->lineas_leidas   = rd_u32(resp + 12);
    }
    return LB_RES_OK;
}

int lb_app_name(lb_client_t *c, uint8_t idx, uint8_t *out_status, char *name, size_t name_cap)
{
    uint8_t req[2] = { 0u, idx };
    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_APP, req, 2, resp, &n, false);
    if (rc != LB_RES_OK) return rc;
    if (n < 1) return LB_RES_IGNORE;
    if (out_status) *out_status = resp[0];
    if (name && name_cap > 0) {
        name[0] = '\0';
        if (resp[0] == LB_ST_OK && n >= 2) {
            size_t slen = (size_t)(n - 2);
            if (slen >= name_cap) slen = name_cap - 1;
            memcpy(name, resp + 2, slen);
            name[slen] = '\0';
        }
    }
    return LB_RES_OK;
}

int lb_app_open(lb_client_t *c, uint8_t idx, uint8_t *out_status)
{
    uint8_t req[2] = { 1u, idx };
    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_APP, req, 2, resp, &n, false);
    if (rc != LB_RES_OK) return rc;
    if (out_status && n >= 1) *out_status = resp[0];
    return LB_RES_OK;
}

int lb_app_exit(lb_client_t *c, uint8_t *out_status)
{
    uint8_t req[1] = { 2u };
    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_APP, req, 1, resp, &n, false);
    if (rc != LB_RES_OK) return rc;
    if (out_status && n >= 1) *out_status = resp[0];
    return LB_RES_OK;
}

/* Receta del punto 7: PING + lista raíz (descartar resultado viejo SD) + LEIDO 0xFFFFFFFF */
int lb_connect_handshake(lb_client_t *c, lb_ping_t *out_ping, uint32_t *out_next_leido)
{
    lb_ping_t p;
    int rc = lb_ping(c, &p);
    if (rc != LB_RES_OK) return rc;
    if (out_ping) *out_ping = p;

    /* Trampa 3: limpiar posible resultado SD antiguo en la radio */
    lb_sd_entry_t dummy;
    (void)lb_sd_ls(c, 0, "", &dummy);

    /* Consultar próximo número de línea LEIDO */
    uint8_t st = 0;
    uint32_t next_line = 0;
    char tmp[8];
    if (lb_leido(c, 0xFFFFFFFFu, &st, &next_line, tmp, sizeof(tmp)) == LB_RES_OK) {
        if (out_next_leido) *out_next_leido = next_line;
    }
    return LB_RES_OK;
}

/* ---- Builders HID (punto 4 y 6) ---- */
int lb_build_key_payload(uint8_t out[4], uint16_t code, uint8_t mods, bool down)
{
    wr_u16(out, code);
    out[2] = mods;
    out[3] = down ? 1u : 0u;
    return 4;
}

int lb_build_mouse_payload(uint8_t out[6], uint16_t x, uint16_t y, uint8_t buttons, int8_t wheel)
{
    if (x > 479u) x = 479u;
    if (y > 271u) y = 271u;
    if (wheel == -128) wheel = -127;
    wr_u16(out + 0, x);
    wr_u16(out + 2, y);
    out[4] = (uint8_t)(buttons & 0x03u);
    out[5] = (uint8_t)wheel;
    return 6;
}

int lb_build_pad_payload(uint8_t out[7], uint8_t player, uint16_t buttons,
                         int8_t lx, int8_t ly, int8_t rx, int8_t ry)
{
    /* Trampa 7: ejes -127..127, nunca -128 */
    if (lx == -128) lx = -127;
    if (ly == -128) ly = -127;
    if (rx == -128) rx = -127;
    if (ry == -128) ry = -127;
    out[0] = (uint8_t)(player & 1u);
    wr_u16(out + 1, buttons);
    out[3] = (uint8_t)lx;
    out[4] = (uint8_t)ly;
    out[5] = (uint8_t)rx;
    out[6] = (uint8_t)ry;
    return 7;
}

int lb_build_dial_payload(uint8_t out[4], int16_t steps, uint8_t which)
{
    wr_u16(out + 0, (uint16_t)steps);
    out[2] = 0u;
    out[3] = (uint8_t)(which & 1u);
    return 4;
}

/* ---- SD de solo lectura segura ---- */
int lb_sd_ls(lb_client_t *c, uint16_t skip, const char *dir, lb_sd_entry_t *out)
{
    if (!dir) dir = "";
    size_t dlen = strlen(dir);
    if (dlen > 0 && !lb_ruta_permitida(dir)) return LB_RES_FORBIDDEN;
    if (dlen > LB_SD_PATH_MAX) return LB_RES_OVERFLOW;

    uint8_t req[2 + LB_SD_PATH_MAX];
    wr_u16(req, skip);
    if (dlen > 0) memcpy(req + 2, dir, dlen);

    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_SD_LS, req, (int)(2 + dlen), resp, &n, true);
    if (rc != LB_RES_OK) return rc;
    if (n < 1) return LB_RES_IGNORE;

    if (out) {
        memset(out, 0, sizeof(*out));
        out->estado = resp[0];
        if (resp[0] == LB_ST_OK && n >= 10) {
            out->es_dir = resp[1];
            out->tam    = rd_u32(resp + 2);
            out->fecha  = rd_u32(resp + 6);
            size_t nlen = (size_t)(n - 10);
            if (nlen >= sizeof(out->nombre)) nlen = sizeof(out->nombre) - 1;
            memcpy(out->nombre, resp + 10, nlen);
            out->nombre[nlen] = '\0';
        }
    }
    return LB_RES_OK;
}

int lb_sd_stat(lb_client_t *c, const char *path, uint8_t *out_status, uint32_t *out_size, uint32_t *out_crc32)
{
    if (!path || !path[0] || !lb_ruta_permitida(path)) return LB_RES_FORBIDDEN;
    size_t plen = strlen(path);
    uint8_t req[1 + LB_SD_PATH_MAX];
    req[0] = 0u; /* 0 = tamaño y CRC-32 */
    memcpy(req + 1, path, plen);

    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_SD_INF, req, (int)(1 + plen), resp, &n, true);
    if (rc != LB_RES_OK) return rc;
    if (n < 1) return LB_RES_IGNORE;
    if (out_status) *out_status = resp[0];
    if (resp[0] == LB_ST_OK && n >= 9) {
        if (out_size)  *out_size  = rd_u32(resp + 1);
        if (out_crc32) *out_crc32 = rd_u32(resp + 5);
    }
    return LB_RES_OK;
}

int lb_sd_read_chunk(lb_client_t *c, const char *path, uint32_t offset, uint8_t count,
                     uint8_t *out_status, uint8_t *buf, int *out_len)
{
    if (!path || !path[0] || !lb_ruta_permitida(path)) return LB_RES_FORBIDDEN;
    if (count == 0 || count > LB_SD_READ_MAX) count = LB_SD_READ_MAX;
    size_t plen = strlen(path);
    if (5 + plen > LB_MAX_DATOS) return LB_RES_OVERFLOW;

    uint8_t req[5 + LB_SD_PATH_MAX];
    wr_u32(req, offset);
    req[4] = count;
    memcpy(req + 5, path, plen);

    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_SD_RD, req, (int)(5 + plen), resp, &n, true);
    if (rc != LB_RES_OK) return rc;
    if (n < 1) return LB_RES_IGNORE;
    if (out_status) *out_status = resp[0];
    if (out_len) *out_len = 0;
    if (resp[0] == LB_ST_OK && n >= 5) {
        int dlen = n - 5;
        if (buf && dlen > 0) memcpy(buf, resp + 5, (size_t)dlen);
        if (out_len) *out_len = dlen;
    }
    return LB_RES_OK;
}

int lb_sd_write_file(lb_client_t *c, const char *path, const uint8_t *data, uint32_t len, uint8_t *out_status)
{
    if (!c || !path || !path[0] || !lb_ruta_permitida(path)) return LB_RES_FORBIDDEN;
    if (len > 0 && !data) return LB_RES_OVERFLOW;
    size_t plen = strlen(path);
    if (1 + plen > LB_MAX_DATOS) return LB_RES_OVERFLOW;

    uint8_t req[LB_MAX_DATOS];
    uint8_t resp[LB_MAX_DATOS];
    int n = 0;

    /* 1. sub=0: abrir archivo temporal en la SD (el archivo original sigue intacto hasta sub=2) */
    req[0] = 0u;
    memcpy(req + 1, path, plen);
    int rc = lb_request(c, LB_ORD_SD_WR, req, (int)(1 + plen), resp, &n, true);
    if (rc != LB_RES_OK) return rc;
    if (out_status && n >= 1) *out_status = resp[0];
    if (n < 1 || resp[0] != LB_ST_OK) return LB_RES_OK;

    /* 2. sub=1: escribir en trozos de hasta LB_SD_WRITE_CHUNK (38 B) */
    uint32_t off = 0;
    int retries = 0;
    while (off < len) {
        uint32_t chunk = len - off;
        if (chunk > LB_SD_WRITE_CHUNK) chunk = LB_SD_WRITE_CHUNK;
        req[0] = 1u;
        wr_u32(req + 1, off);
        memcpy(req + 5, data + off, chunk);
        rc = lb_request(c, LB_ORD_SD_WR, req, (int)(5 + chunk), resp, &n, true);
        if (rc != LB_RES_OK) goto abort_wr;
        if (n < 1) { rc = LB_RES_IGNORE; goto abort_wr; }
        if (out_status) *out_status = resp[0];
        if (resp[0] == LB_ST_OK) {
            off += chunk;
            retries = 0;
        } else if (resp[0] == LB_ST_BAD && n >= 5 && retries < 4) {
            /* Resincronizar al offset real reportado por la radio (guía 08 punto 6) */
            off = rd_u32(resp + 1);
            retries++;
        } else {
            goto abort_wr;
        }
    }

    /* 3. sub=2: cerrar y sustituir atómicamente */
    req[0] = 2u;
    rc = lb_request(c, LB_ORD_SD_WR, req, 1, resp, &n, true);
    if (rc != LB_RES_OK) return rc;
    if (out_status && n >= 1) *out_status = resp[0];
    return LB_RES_OK;

abort_wr:
    req[0] = 3u; /* sub=3: cancelar y borrar temporal */
    (void)lb_request(c, LB_ORD_SD_WR, req, 1, resp, &n, true);
    return rc;
}

/* ---- LEIDO (0x30) y SITIO (0x32) ---- */
int lb_leido(lb_client_t *c, uint32_t line_no, uint8_t *out_status, uint32_t *out_line_no,
             char *text, size_t text_cap)
{
    uint8_t req[4];
    wr_u32(req, line_no);
    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_LEIDO, req, 4, resp, &n, false);
    if (rc != LB_RES_OK) return rc;
    if (n < 5) return LB_RES_IGNORE;
    if (out_status) *out_status = resp[0];
    if (out_line_no) *out_line_no = rd_u32(resp + 1);
    if (text && text_cap > 0) {
        text[0] = '\0';
        if (resp[0] == LB_ST_OK && n > 5) {
            size_t tlen = (size_t)(n - 5);
            if (tlen >= text_cap) tlen = text_cap - 1;
            memcpy(text, resp + 5, tlen);
            text[tlen] = '\0';
        }
    }
    return LB_RES_OK;
}

int lb_sitio_locator(lb_client_t *c, const char *locator6, uint8_t *out_status)
{
    if (!locator6 || strlen(locator6) < 4) return LB_RES_OVERFLOW;
    uint8_t req[16];
    memset(req, 0, sizeof(req));
    for (int i = 0; i < 6 && locator6[i]; i++) {
        req[10 + i] = (uint8_t)toupper((unsigned char)locator6[i]);
    }
    uint8_t resp[LB_MAX_DATOS];
    int n = 0;
    int rc = lb_request(c, LB_ORD_SITIO, req, 16, resp, &n, false);
    if (rc != LB_RES_OK) return rc;
    if (out_status && n >= 1) *out_status = resp[0];
    return LB_RES_OK;
}
