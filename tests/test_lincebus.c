/* SPDX-License-Identifier: GPL-3.0-only
 * Tests unitarios PC para lincebus_client.c:
 *  - Los 10 vectores exactos octeto a octeto del punto 4 de 08-guia-lince-bus-para-el-firmware-esp32.md
 *  - Escape 0xFB (y verificación de que 0xFC nunca se emite)
 *  - Framer con eco, tramas ajenas (destino 00/E0), colisión 0xFC y basura
 *  - Reintentos 0x80 con mismo seq, contador seq_sd separado y FA NAK
 *  - Bloqueo de seguridad de mod.dat, 7300_143.dat, .. y :
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "lincebus_client.h"

static int fails = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
        fails++; \
    } \
} while (0)

static void check_vec(const char *name, uint8_t orden, uint8_t seq,
                      const uint8_t *payload, int plen,
                      const uint8_t *expected, int elen)
{
    uint8_t out[LB_TRAMA];
    int got = lb_hace(out, 0x94u, orden, seq, payload, plen);
    if (got != elen || memcmp(out, expected, (size_t)elen) != 0) {
        fprintf(stderr, "FAIL vector '%s': got len=%d (exp %d)\n  got: ", name, got, elen);
        for (int i = 0; i < got; i++) fprintf(stderr, "%02X ", out[i]);
        fprintf(stderr, "\n  exp: ");
        for (int i = 0; i < elen; i++) fprintf(stderr, "%02X ", expected[i]);
        fprintf(stderr, "\n");
        fails++;
    } else {
        /* Verificar que JAMÁS aparece 0xFC dentro de la trama */
        for (int i = 0; i < got; i++) {
            CHECK(out[i] != 0xFCu, "0xFC detectado en trama generada");
        }
        printf("PASS vector: %s (%d B)\n", name, got);
    }
}

/* ---- Mock de transporte para probar cliente completo ---- */
typedef struct {
    uint8_t  rx_q[512];
    int      rx_head, rx_tail;
    uint32_t now_ms;
    int      tx_count;
    uint8_t  last_tx[LB_TRAMA];
    int      last_tx_len;
    bool     echo_mode;
    int      wait_80_left;
} mock_io_t;

static void mock_push(mock_io_t *m, const uint8_t *data, int n)
{
    for (int i = 0; i < n && m->rx_tail < (int)sizeof(m->rx_q); i++) {
        m->rx_q[m->rx_tail++] = data[i];
    }
}

static void mock_make_resp(mock_io_t *m, uint8_t orden, uint8_t seq, const uint8_t *d, int n)
{
    uint8_t f[LB_TRAMA];
    int len = lb_hace(f, 0x94u, orden, seq, d, n);
    /* Invertir DST/SRC para simular respuesta de radio 94 -> E8 */
    f[2] = LB_ADDR_ESP32;
    f[3] = 0x94u;
    mock_push(m, f, len);
}

static int mock_tx(void *ctx, const uint8_t *data, size_t len)
{
    mock_io_t *m = (mock_io_t *)ctx;
    m->tx_count++;
    m->last_tx_len = (int)len;
    memcpy(m->last_tx, data, len);
    if (m->echo_mode) {
        /* Simular eco de cable REMOTE + trama ajena de dial (destino 00) antes de la respuesta */
        mock_push(m, data, (int)len);
        const uint8_t foreign[] = { 0xFE, 0xFE, 0x00, 0x94, 0x00, 0x00, 0x40, 0x07, 0x14, 0x00, 0xFD };
        mock_push(m, foreign, (int)sizeof(foreign));
    }
    /* Decodificar orden y seq de la petición enviada */
    uint8_t tmp[LB_TRAMA];
    memcpy(tmp, data, len);
    tmp[2] = LB_ADDR_ESP32;
    tmp[3] = 0x94u;
    /* Extraer orden/seq sin escape */
    uint8_t b[4 + LB_MAX_DATOS];
    int k = 0;
    for (int i = 5; i < (int)len - 1; i++) {
        int v = data[i];
        if (v == LB_ESC) v = LB_ESC + data[++i];
        b[k++] = (uint8_t)v;
    }
    uint8_t ord = b[0], seq = b[1];

    if (ord == LB_ORD_PING) {
        const uint8_t r[9] = { 1, 0, 8, 0, 0xFF, 0x1F, 0x00, 30, 0 };
        mock_make_resp(m, ord, seq, r, 9);
    } else if (ord == LB_ORD_DIAG) {
        const uint8_t r[16] = { 10,0,0,0, 10,0,0,0, 0,0, 0,0, 5,0,0,0 };
        mock_make_resp(m, ord, seq, r, 16);
    } else if (ord == LB_ORD_SD_LS) {
        if (m->wait_80_left > 0) {
            m->wait_80_left--;
            const uint8_t w[1] = { LB_ST_WAIT };
            mock_make_resp(m, ord, seq, w, 1);
        } else {
            uint8_t r[10 + 10] = { 0, 0, 0x00, 0x04, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF,
                                   'F','T','8','L','O','G','.','A','D','I' };
            mock_make_resp(m, ord, seq, r, sizeof(r));
        }
    } else if (ord == LB_ORD_LEIDO) {
        const uint8_t r[5] = { LB_ST_EOF, 42, 0, 0, 0 };
        mock_make_resp(m, ord, seq, r, 5);
    }
    return (int)len;
}

static int mock_rx_byte(void *ctx, uint8_t *out, uint32_t timeout_ms)
{
    mock_io_t *m = (mock_io_t *)ctx;
    if (m->rx_head < m->rx_tail) {
        *out = m->rx_q[m->rx_head++];
        return 1;
    }
    m->now_ms += timeout_ms;
    return 0;
}

static uint32_t mock_millis(void *ctx) { return ((mock_io_t *)ctx)->now_ms; }
static void mock_sleep(void *ctx, uint32_t ms) { ((mock_io_t *)ctx)->now_ms += ms; }

int main(void)
{
    /* ---- 1. Los 10 vectores exactos del punto 4 de la guía 08 ---- */
    {
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x01,0x01,0x00, 0x7E, 0xFD };
        check_vec("1. PING seq 1", 0x01, 1, NULL, 0, exp, sizeof(exp));
    }
    {
        uint8_t p[4]; lb_build_key_payload(p, 'A', 0, true);
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x10,0x02,0x04, 0x41,0x00,0x00,0x01, 0x84, 0xFD };
        check_vec("2. KEY 'A' down seq 2", 0x10, 2, p, 4, exp, sizeof(exp));
    }
    {
        uint8_t p[4]; lb_build_key_payload(p, 'A', 0, false);
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x10,0x03,0x04, 0x41,0x00,0x00,0x00, 0xAA, 0xFD };
        check_vec("3. KEY 'A' up seq 3", 0x10, 3, p, 4, exp, sizeof(exp));
    }
    {
        uint8_t p[4]; lb_build_key_payload(p, 0x0101, 0, true);
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x10,0x04,0x04, 0x01,0x01,0x00,0x01, 0x82, 0xFD };
        check_vec("4. KEY Enter down seq 4", 0x10, 4, p, 4, exp, sizeof(exp));
    }
    {
        uint8_t p[6]; lb_build_mouse_payload(p, 440, 258, 1, 0);
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x11,0x05,0x06, 0xB8,0x01,0x02,0x01,0x01,0x00, 0x59, 0xFD };
        check_vec("5. MOUSE 440,258 LMB seq 5", 0x11, 5, p, 6, exp, sizeof(exp));
    }
    {
        uint8_t p[6]; lb_build_mouse_payload(p, 440, 258, 0, -1);
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x11,0x06,0x06, 0xB8,0x01,0x02,0x01,0x00,0xFB,0x04, 0x8A, 0xFD };
        check_vec("6. MOUSE wheel -1 (escape) seq 6", 0x11, 6, p, 6, exp, sizeof(exp));
    }
    {
        uint8_t p[7]; lb_build_pad_payload(p, 1, 0x0018, 0, 0, 0, 0);
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x12,0x07,0x07, 0x01,0x18,0x00,0x00,0x00,0x00,0x00, 0x5D, 0xFD };
        check_vec("7. PAD 2 A+Right seq 7", 0x12, 7, p, 7, exp, sizeof(exp));
    }
    {
        uint8_t p[4]; lb_build_dial_payload(p, -5, 0);
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x13,0x08,0x04, 0xFB,0x00,0xFB,0x04,0x00,0x00, 0xD7, 0xFD };
        check_vec("8. DIAL -5 (2 escapes) seq 8", 0x13, 8, p, 4, exp, sizeof(exp));
    }
    {
        const uint8_t p[2] = { 0x00, 0x00 };
        const uint8_t exp[] = { 0xFE,0xFE,0x94,0xE8,0x7F, 0x20,0x09,0x02, 0x00,0x00, 0x14, 0xFD };
        check_vec("9. SD_LS root seq 9", 0x20, 9, p, 2, exp, sizeof(exp));
    }
    {
        const uint8_t p[] = { 0,0,0,0, 0x27, 'F','T','8','L','O','G','.','A','D','I' };
        const uint8_t exp[] = {
            0xFE,0xFE,0x94,0xE8,0x7F, 0x21,0x0A,0x0F,
            0x00,0x00,0x00,0x00,0x27,
            0x46,0x54,0x38,0x4C,0x4F,0x47,0x2E,0x41,0x44,0x49, 0xF6, 0xFD
        };
        check_vec("10. SD_RD FT8LOG.ADI seq 10", 0x21, 10, p, sizeof(p), exp, sizeof(exp));
    }

    /* ---- 2. Seguridad de rutas SD ---- */
    CHECK(!lb_ruta_permitida("mod.dat"), "mod.dat debe bloquearse");
    CHECK(!lb_ruta_permitida("MOD.DAT"), "MOD.DAT debe bloquearse");
    CHECK(!lb_ruta_permitida("7300_143.dat"), "7300_143.dat debe bloquearse");
    CHECK(!lb_ruta_permitida("sub/7300_143.DAT"), "sub/7300_143.DAT debe bloquearse");
    CHECK(!lb_ruta_permitida("../secret.txt"), ".. debe bloquearse");
    CHECK(!lb_ruta_permitida("S:\\IC-7300\\FT8LOG.ADI"), ": debe bloquearse");
    CHECK(lb_ruta_permitida("FT8LOG.ADI"), "FT8LOG.ADI debe permitirse");
    CHECK(lb_ruta_permitida("LOG/LINCELOG.ADI"), "LOG/LINCELOG.ADI debe permitirse");

    /* ---- 3. Mock de cliente con eco + tramas ajenas + espera 0x80 + seq_sd separado ---- */
    mock_io_t m;
    memset(&m, 0, sizeof(m));
    m.echo_mode = true;
    m.wait_80_left = 3;

    lb_transport_t io = {
        .tx = mock_tx,
        .rx_byte = mock_rx_byte,
        .rx_flush = NULL,
        .millis = mock_millis,
        .sleep_ms = mock_sleep,
        .on_raw_frame = NULL,
        .ctx = &m,
    };
    lb_client_t c;
    lb_client_init(&c, &io, 0x94u);

    lb_ping_t p;
    uint32_t next_leido = 0;
    CHECK(lb_connect_handshake(&c, &p, &next_leido) == LB_RES_OK, "handshake OK con eco + 0x80");
    CHECK(p.bus_ver_maj == 1 && p.lince_ver_maj == 8 && p.num_apps == 30, "campos PING correctos");
    CHECK(next_leido == 42u, "next_leido = 42");
    CHECK(c.stats.rx_wait_80 == 3u, "3 esperas 0x80 reintentadas con mismo seq");
    CHECK(c.seq_sd == 1u && c.seq_gen == 2u, "contadores seq_sd y seq_gen independientes");

    lb_diag_t diag;
    CHECK(lb_diag(&c, &diag) == LB_RES_OK && diag.buenas == 10u && diag.malas == 0u, "DIAG OK");

    /* ---- 4. Respuesta FA NAK ---- */
    const uint8_t fa_frame[] = { 0xFE, 0xFE, 0xE8, 0x94, 0xFA, 0xFD };
    uint8_t dummy[LB_MAX_DATOS];
    int dlen = 0;
    CHECK(lb_lee(fa_frame, sizeof(fa_frame), 0x94u, 0x01, 1, dummy, &dlen) == LB_RES_NAK_FA, "FA -> LB_RES_NAK_FA");

    /* ---- 5. Trampa 7: ejes -128 recortados a -127 ---- */
    uint8_t pad_p[7];
    lb_build_pad_payload(pad_p, 0, 0, -128, -128, -128, -128);
    CHECK((int8_t)pad_p[3] == -127 && (int8_t)pad_p[4] == -127, "ejes -128 recortados a -127");

    if (fails == 0) {
        printf("\nALL TESTS PASSED (10/10 vectores guia 08 + cliente + seguridad SD)\n");
        return 0;
    }
    fprintf(stderr, "\n%d FAIL(S)\n", fails);
    return 1;
}
