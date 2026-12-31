/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Cliente LINCE-BUS v1 (100% conforme a docs/LINCE-BUS.md
 * y bugs-mejoras/specs/08-guia-lince-bus-para-el-firmware-esp32.md).
 *
 * C puro sin memoria dinámica: compila igual en ESP-IDF (ESP32-S3) y en PC (tests).
 * Reglas de seguridad embebidas:
 *  - Escape obligatorio 0xFB (NUNCA 0xFC).
 *  - Tope 94 octetos de cuerpo escapado (100 octetos de trama total).
 *  - Contador seq separado para la tarjeta SD (trampa 3).
 *  - Bloqueo estricto contra lectura/exposición de mod.dat y 7300_143.dat.
 *  - Nunca transmite por sí solo.
 */
#ifndef LINCEBUS_CLIENT_H
#define LINCEBUS_CLIENT_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Constantes del protocolo (punto 4 y 10 de la guía 08) ---- */
#define LB_CUERPO          94
#define LB_TRAMA           (5 + LB_CUERPO + 1) /* 100 bytes máx. */
#define LB_MAX_DATOS       64
#define LB_SD_READ_MAX     39
#define LB_SD_WRITE_CHUNK  38
#define LB_SD_PATH_MAX     47

#define LB_ADDR_ESP32      0xE8u
#define LB_ADDR_RADIO_DEF  0x94u
#define LB_CMD_BUS         0x7Fu
#define LB_ESC             0xFBu

/* ---- Órdenes LINCE-BUS v1 (punto 6 de la guía 08) ---- */
enum {
    LB_ORD_PING   = 0x01,
    LB_ORD_APP    = 0x02,
    LB_ORD_KEY    = 0x10,
    LB_ORD_MOUSE  = 0x11,
    LB_ORD_PAD    = 0x12,
    LB_ORD_DIAL   = 0x13,
    LB_ORD_SD_LS  = 0x20,
    LB_ORD_SD_RD  = 0x21,
    LB_ORD_SD_WR  = 0x22,
    LB_ORD_SD_INF = 0x23,
    LB_ORD_LEIDO  = 0x30,
    LB_ORD_TEXTO  = 0x31,
    LB_ORD_SITIO  = 0x32,
    LB_ORD_DIAG   = 0x40,
};

/* ---- Códigos de estado de respuesta ---- */
enum {
    LB_ST_OK      = 0x00,
    LB_ST_NOENT   = 0x01,
    LB_ST_ERR     = 0x02,
    LB_ST_BAD     = 0x03,
    LB_ST_EOF     = 0x04,
    LB_ST_WAIT    = 0x80,
};

/* ---- Códigos de retorno de lb_lee() y del cliente ---- */
enum {
    LB_RES_OK         =  1,  /* Respuesta LINCE-BUS válida */
    LB_RES_IGNORE     =  0,  /* Trama ajena, eco o CRC/seq/orden no coincide */
    LB_RES_NAK_FA     = -1,  /* Radio respondió FA (bus apagado / sin LINCE / CRC malo) */
    LB_RES_TIMEOUT    = -2,  /* Sin respuesta en tiempo */
    LB_RES_OVERFLOW   = -3,  /* Datos no caben en 94 B escapados */
    LB_RES_FORBIDDEN  = -4,  /* Ruta bloqueada por seguridad (mod.dat / 7300_143.dat / ..) */
    LB_RES_IO_ERR     = -5,  /* Error de transporte (USB/UART desconectado) */
    LB_RES_BUSY_LIMIT = -6,  /* Demasiados 0x80 seguidos */
};

/* ---- Estructuras decodificadas ---- */
typedef struct {
    uint8_t  bus_ver_maj;
    uint8_t  bus_ver_min;
    uint8_t  lince_ver_maj;
    uint8_t  lince_ver_min;
    uint8_t  app_cargada;   /* 0xFF si ninguna */
    uint16_t caps;          /* hoy 0x001F */
    uint8_t  num_apps;
    uint8_t  en_pantalla;   /* 1 si app o lista en pantalla */
} lb_ping_t;

typedef struct {
    uint32_t buenas;
    uint32_t respuestas;
    uint16_t malas;
    uint16_t teclas_perdidas;
    uint32_t lineas_leidas;
} lb_diag_t;

typedef struct {
    uint8_t  estado;
    uint8_t  es_dir;
    uint32_t tam;
    uint32_t fecha;         /* epoch segundos o 0xFFFFFFFF */
    char     nombre[40];
} lb_sd_entry_t;

typedef struct {
    uint32_t tx_frames;
    uint32_t rx_frames_ok;
    uint32_t rx_fa;
    uint32_t rx_timeouts;
    uint32_t rx_ignored;
    uint32_t rx_bad_crc;
    uint32_t rx_wait_80;
    uint32_t last_rtt_ms;
    uint32_t max_rtt_ms;
    uint32_t min_rtt_ms;
} lb_stats_t;

/* ---- Capa de bajo nivel (punto 10 exacto de la guía 08) ---- */
uint8_t lb_crc8(const uint8_t *p, int n);
int     lb_hace(uint8_t *t, uint8_t radio, uint8_t orden, uint8_t seq, const uint8_t *d, int n);
int     lb_lee(const uint8_t *t, int largo, uint8_t radio, uint8_t orden, uint8_t seq, uint8_t *d, int *n);

/* ---- Seguridad de rutas SD (bloquea mod.dat, 7300_143.dat, ':', '..') ---- */
bool    lb_ruta_permitida(const char *ruta);

/* ---- Extractor de tramas CI-V desde flujo de bytes (filtra basura/eco/colisiones) ---- */
typedef struct {
    uint8_t buf[128];
    int     len;
    int     state; /* 0: buscando 1er FE, 1: buscando 2do FE, 2: acumulando hasta FD */
} lb_framer_t;

void lb_framer_reset(lb_framer_t *f);
/* Alimenta 1 byte. Devuelve largo de trama completa [FE FE ... FD] en f->buf, o 0 si incompleta. */
int  lb_framer_feed(lb_framer_t *f, uint8_t byte);

/* ---- Abstracción de transporte (USB Host CP2102, UART1 CI-V o Mock de pruebas PC) ---- */
typedef struct {
    int      (*tx)(void *ctx, const uint8_t *data, size_t len);
    /* Lee 1 byte con timeout_ms. Devuelve 1 si leyó, 0 si timeout, <0 error. */
    int      (*rx_byte)(void *ctx, uint8_t *out, uint32_t timeout_ms);
    void     (*rx_flush)(void *ctx);
    uint32_t (*millis)(void *ctx);
    void     (*sleep_ms)(void *ctx, uint32_t ms);
    void     (*on_raw_frame)(void *ctx, bool is_tx, const uint8_t *frame, int len); /* opcional sniffer CLI */
    void    *ctx;
} lb_transport_t;

/* ---- Estado del cliente LINCE-BUS ---- */
typedef struct {
    lb_transport_t io;
    lb_framer_t    framer;
    uint8_t        radio_addr;      /* por defecto 0x94 */
    uint8_t        seq_gen;         /* contador general */
    uint8_t        seq_sd;          /* contador INDEPENDIENTE para SD (trampa 3) */
    uint32_t       timeout_ms;      /* por defecto 350 ms */
    uint32_t       sd_poll_ms;      /* por defecto 15 ms (10..20 ms) */
    uint32_t       sd_max_polls;    /* por defecto 80 */
    bool           connected;
    lb_ping_t      last_ping;
    lb_stats_t     stats;
} lb_client_t;

void lb_client_init(lb_client_t *c, const lb_transport_t *io, uint8_t radio_addr);
void lb_client_reset_stats(lb_client_t *c);

/* Envía una orden 1-a-1. Si poll_wait_80=true (órdenes SD 20..23), reintenta con mismo seq hasta salir de 0x80. */
int  lb_request(lb_client_t *c, uint8_t orden, const uint8_t *req, int req_len,
                uint8_t *resp, int *resp_len, bool is_sd);

/* ---- Órdenes de alto nivel ---- */
int  lb_ping(lb_client_t *c, lb_ping_t *out);
int  lb_diag(lb_client_t *c, lb_diag_t *out);
int  lb_app_name(lb_client_t *c, uint8_t idx, uint8_t *out_status, char *name, size_t name_cap);
int  lb_app_open(lb_client_t *c, uint8_t idx, uint8_t *out_status);
int  lb_app_exit(lb_client_t *c, uint8_t *out_status);

/* Receta segura de conexión (punto 7): PING + limpia caché SD raíz + cuenta apps + consulta LEIDO 0xFFFFFFFF */
int  lb_connect_handshake(lb_client_t *c, lb_ping_t *out_ping, uint32_t *out_next_leido);

/* Helpers de construcción de payloads HID (punto 4 y 6) — útiles para pruebas y Fase 2 */
int  lb_build_key_payload(uint8_t out[4], uint16_t code, uint8_t mods, bool down);
int  lb_build_mouse_payload(uint8_t out[6], uint16_t x, uint16_t y, uint8_t buttons, int8_t wheel);
int  lb_build_pad_payload(uint8_t out[7], uint8_t player, uint16_t buttons,
                          int8_t lx, int8_t ly, int8_t rx, int8_t ry);
int  lb_build_dial_payload(uint8_t out[4], int16_t steps, uint8_t which);

/* SD lectura y escritura atómica segura (bloquea mod.dat, 7300_143.dat, .DAT/.ICM/.ICF) */
int  lb_sd_ls(lb_client_t *c, uint16_t skip, const char *dir, lb_sd_entry_t *out);
int  lb_sd_stat(lb_client_t *c, const char *path, uint8_t *out_status, uint32_t *out_size, uint32_t *out_crc32);
int  lb_sd_read_chunk(lb_client_t *c, const char *path, uint32_t offset, uint8_t count,
                      uint8_t *out_status, uint8_t *buf, int *out_len);
int  lb_sd_write_file(lb_client_t *c, const char *path, const uint8_t *data, uint32_t len, uint8_t *out_status);

/* LEIDO (0x30) y SITIO (0x32, solo locator) */
int  lb_leido(lb_client_t *c, uint32_t line_no, uint8_t *out_status, uint32_t *out_line_no,
              char *text, size_t text_cap);
int  lb_sitio_locator(lb_client_t *c, const char *locator6, uint8_t *out_status);

#ifdef __cplusplus
}
#endif

#endif /* LINCEBUS_CLIENT_H */
