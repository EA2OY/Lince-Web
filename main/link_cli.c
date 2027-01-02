/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) â€” Consola CLI completa de auditorÃ­a por USB-UART (115200 8N1)
 * y por WiFi TCP (puerto 23).
 */
#include "link_cli.h"
#include "usbh_core.h"
#include "usbh_hub.h"
#include "link_transport.h"
#include "link_wifi.h"
#include "link_hid.h"
#include "link_scope.h"
#include "link_cluster.h"
#include "link_web.h"
#include "link_remote.h"
#include "link_rtlsdr.h"
#include "link_sdr_bus.h"
#include "link_net.h"
#include "link_radio.h"
#include "lincebus_client.h"

#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/temperature_sensor.h"

static temperature_sensor_handle_t s_tsens = NULL;
static SemaphoreHandle_t s_cli_mux = NULL;
static char   *s_cap_buf = NULL;
static size_t  s_cap_cap = 0;
static size_t  s_cap_len = 0;

/* Salida unificada: UART0, TCP CLI (si activo) y buffer de captura Web CLI (si activo) */
void link_out_printf(const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
    if (s_cap_buf && s_cap_len + 1 < s_cap_cap) {
        size_t copy = (size_t)n;
        if (s_cap_len + copy >= s_cap_cap) copy = s_cap_cap - s_cap_len - 1;
        memcpy(s_cap_buf + s_cap_len, buf, copy);
        s_cap_len += copy;
        s_cap_buf[s_cap_len] = '\0';
        return;
    }
    fwrite(buf, 1, (size_t)n, stdout);
    fflush(stdout);
    if (link_wifi_tcp_active()) {
        char tbuf[600];
        int k = 0;
        for (int i = 0; i < n && k < (int)sizeof(tbuf) - 2; i++) {
            if (buf[i] == '\n' && (i == 0 || buf[i - 1] != '\r')) tbuf[k++] = '\r';
            tbuf[k++] = buf[i];
        }
        link_wifi_tcp_write(tbuf, (size_t)k);
    }
}

#define outf link_out_printf

static const char *lb_rc_str(int rc)
{
    switch (rc) {
    case LB_RES_OK:         return "OK";
    case LB_RES_IGNORE:     return "IGNORADA";
    case LB_RES_NAK_FA:     return "FA (bus apagado en puerto / sin LINCE / CRC malo)";
    case LB_RES_TIMEOUT:    return "TIMEOUT (cable / velocidad / direccion / VBUS 5V)";
    case LB_RES_OVERFLOW:   return "OVERFLOW (>94B escapados)";
    case LB_RES_FORBIDDEN:  return "BLOQUEADO POR SEGURIDAD (mod.dat/7300_143.dat/..)";
    case LB_RES_IO_ERR:     return "IO_ERR (puerto USB no conectado)";
    case LB_RES_BUSY_LIMIT: return "BUSY_LIMIT (demasiados 0x80)";
    default:                return "ERR";
    }
}

static bool key_pressed_nonblock(void)
{
    uint8_t ch = 0;
    return uart_read_bytes(UART_NUM_0, &ch, 1, 0) > 0;
}

/* ---- Comandos SYS ---- */
static void cmd_sys(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "info") == 0) {
        esp_chip_info_t ci;
        esp_chip_info(&ci);
        uint32_t flash_sz = 0;
        esp_flash_get_size(NULL, &flash_sz);
        uint8_t mac[6] = {0};
        esp_efuse_mac_get_default(mac);
        uint32_t up = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        link_wifi_status_t ws;
        link_wifi_get_status(&ws);
        outf("=== LINCE-Link ESP32-S3 (Fase 1 + WiFi) ===\n");
        outf("  Chip:       ESP32-S3 rev %u.%u (%d cores, 240 MHz)\n",
             ci.revision / 100, ci.revision % 100, ci.cores);
        outf("  MAC:        %02X:%02X:%02X:%02X:%02X:%02X\n",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        outf("  Flash:      %" PRIu32 " MB\n", flash_sz / (1024u * 1024u));
        outf("  SRAM libre: %u B (min %u B)\n",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
        outf("  PSRAM:      %u B libre / %u B total\n",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_total_size(MALLOC_CAP_SPIRAM));
        outf("  WiFi:       %s %s\n",
             ws.connected ? "CONECTADO" : (ws.configured ? "BUSCANDO" : "SIN CONFIG"),
             ws.ssid[0] ? ws.ssid : "");
        if (ws.connected) {
            outf("  IP / RSSI:  %s (GW %s) | %d dBm ch %u | CLI TCP :%d\n",
                 ws.ip, ws.gw, ws.rssi, ws.channel, LINK_TCP_CLI_PORT);
        }
        outf("  ESP-IDF:    %s\n", esp_get_idf_version());
        outf("  Uptime:     %" PRIu32 " s\n", up);
        return;
    }
    if (strcmp(argv[1], "mem") == 0) {
        outf("INTERNAL: free=%u  min=%u  largest=%u\n",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        outf("SPIRAM:   free=%u  min=%u  largest=%u  total=%u\n",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_total_size(MALLOC_CAP_SPIRAM));
        return;
    }
    if (strcmp(argv[1], "tasks") == 0) {
        char *buf = malloc(2048);
        if (!buf) { outf("Sin memoria\n"); return; }
        outf("Nombre          Est Prio Stack  Num\n");
        vTaskList(buf);
        outf("%s", buf);
        free(buf);
        return;
    }
    if (strcmp(argv[1], "temp") == 0) {
        if (!s_tsens) { outf("Sensor de temperatura no disponible.\n"); return; }
        float t = 0.0f;
        if (temperature_sensor_get_celsius(s_tsens, &t) == ESP_OK) {
            outf("Temperatura interna ESP32-S3: %.1f C\n", t);
        } else {
            outf("Error leyendo temperatura.\n");
        }
        return;
    }
    if (strcmp(argv[1], "reboot") == 0) {
        outf("Reiniciando ESP32-S3...\n");
        vTaskDelay(pdMS_TO_TICKS(150));
        esp_restart();
    }
    outf("Uso: sys <info|mem|tasks|temp|reboot>\n");
}

/* ---- Comandos WIFI / NET ---- */
static void cmd_wifi(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "status") == 0) {
        link_wifi_status_t ws;
        link_wifi_get_status(&ws);
        outf("WiFi config:    %s (%s)\n", ws.configured ? "SI" : "NO", ws.ssid[0] ? ws.ssid : "-");
        outf("Estado:         %s\n", ws.connected ? "CONECTADO" : "DESCONECTADO");
        if (ws.connected) {
            outf("IP / Mascara:   %s / %s\n", ws.ip, ws.mask);
            outf("Gateway:        %s\n", ws.gw);
            outf("RSSI / Canal:   %d dBm / ch %u\n", ws.rssi, ws.channel);
            outf("CLI TCP:        telnet %s %d (activo: %s %s)\n",
                 ws.ip, LINK_TCP_CLI_PORT, ws.tcp_client_active ? "SI" : "NO", ws.tcp_peer);
        }
        outf("Reconexiones:   %" PRIu32 "\n", ws.reconnects);
        return;
    }
    if (strcmp(argv[1], "scan") == 0) {
        link_wifi_scan_print();
        return;
    }
    if (strcmp(argv[1], "set") == 0 && argc >= 3) {
        const char *ssid = argv[2];
        const char *pass = (argc >= 4) ? argv[3] : "";
        if (link_wifi_set_credentials(ssid, pass) == ESP_OK) {
            outf("WiFi '%s' guardado en NVS. Conectando...\n", ssid);
        } else {
            outf("Error guardando credenciales WiFi.\n");
        }
        return;
    }
    if (strcmp(argv[1], "clear") == 0) {
        link_wifi_clear_credentials();
        outf("Credenciales WiFi borradas de NVS.\n");
        return;
    }
    outf("Uso: wifi <status | scan | set <ssid> [pass] | clear>\n");
}

/* ---- Comandos USB ---- */
/* usb corta N [ms]: hace como si se desenchufara. 0, todo; 1 a 7, lo que cuelga de esa boca del hub. Para probar que vuelve solo */
static void usb_corta(int boca, int ms)
{
    struct usbh_hub *const r = &g_usbhost_bus[0].hcd.roothub, *h = r;
    if (boca) { struct usbh_hubport *p = &r->child[0]; h = p->connected ? (struct usbh_hub *)p->config.intf[0].priv : NULL; if (!h || !p->config.intf[0].class_driver || strcmp(p->config.intf[0].class_driver->driver_name, "hub") || boca > h->nports) { outf("No hay hub o no tiene esa boca\n"); return; } }
    const uint8_t b = (uint8_t)(boca ? boca : 1);
    int a = usbh_hub_clear_feature(h, b, HUB_PORT_FEATURE_POWER); vTaskDelay(pdMS_TO_TICKS(ms)); int c = usbh_hub_set_feature(h, b, HUB_PORT_FEATURE_POWER);
    outf("Corte de %d ms: %d %d\n", ms, a, c);
}
static void cmd_usb(int argc, char **argv)
{
    if (argc >= 3 && strcmp(argv[1], "corta") == 0) { const int ms = argc >= 4 ? atoi(argv[3]) : 1000; usb_corta(atoi(argv[2]), ms < 20 ? 20 : ms > 20000 ? 20000 : ms); return; }
    if (argc >= 2 && strcmp(argv[1], "ls") == 0) {
        link_usb_print_devices();
        return;
    }
    link_usb_status_t st;
    link_get_usb_status(&st);
    outf("USB Host ready: %s\n", st.usb_host_ready ? "SI" : "NO");
    if (st.vcp_connected) {
        outf("VCP conectado:  SI (VID=0x%04X PID=0x%04X @ %" PRIu32 " bps, DTR=0, RTS=0)\n",
             st.vid, st.pid, st.vcp_baud);
    } else {
        outf("VCP conectado:  NO\n");
    }
    outf("Contadores:     TX=%" PRIu32 " B  RX=%" PRIu32 " B  drops=%" PRIu32 "  conn=%" PRIu32 "  disc=%" PRIu32 "\n",
         st.tx_bytes, st.rx_bytes, st.rx_drops, st.connect_count, st.disconnect_count);
    extern volatile uint32_t lince_usb_vuelta, lince_usb_otra, lince_usb_falla, lince_usb_apagon;
    outf("Puerto:         HPRT=%08lX  vueltas=%lu  reintentos=%lu  sin respuesta=%lu  lecturas relanzadas=%lu  apagones=%lu\n", (unsigned long)*(volatile uint32_t *)0x60080440, (unsigned long)lince_usb_vuelta, (unsigned long)lince_usb_otra, (unsigned long)lince_usb_falla, (unsigned long)st.relanza, (unsigned long)lince_usb_apagon);
    extern uint32_t lince_usb_to[8]; const uint32_t *const t = lince_usb_to;
    outf("Sin respuesta:  %lu  HCCHAR=%08lX HCINT=%08lX HCTSIZ=%08lX HNPTXSTS=%08lX fase=%lX INTMSK=%08lX HAINTMSK=%08lX\n", (unsigned long)t[0], (unsigned long)t[1], (unsigned long)t[2], (unsigned long)t[3], (unsigned long)t[4], (unsigned long)t[5], (unsigned long)t[6], (unsigned long)t[7]);
    for (int i = 0; i < 8; i++) { volatile uint32_t *const h = (volatile uint32_t *)(0x60080500 + 0x20 * i); const uint32_t c = h[0]; outf("  canal %d: %s aparato %u punto %02X  HCCHAR=%08lX HCINT=%08lX HCTSIZ=%08lX\n", i, c >> 31 ? "en marcha" : "parado   ", (unsigned)(c >> 22 & 127), (unsigned)((c >> 11 & 15) | (c >> 15 & 1) << 7), (unsigned long)c, (unsigned long)h[2], (unsigned long)h[4]); }
    if (!st.vcp_connected) {
        outf("Pista: usa 'usb ls' para ver si el hub/CP2102 de la IC-7300 enumera (requiere 5V en VBUS OTG).\n");
    }
}

/* ---- Comandos RADIO ---- */
static void cmd_radio(int argc, char **argv)
{
    link_config_t cfg;
    link_get_config(&cfg);

    if (argc < 2 || strcmp(argv[1], "config") == 0) {
        outf("Puerto activo:  %s\n", cfg.port == LINK_PORT_USB ? "usb (USB-OTG CP2102)" : "remote (UART1 GPIO17/18)");
        outf("Velocidad:      %" PRIu32 " bps\n", cfg.baud);
        outf("Dir. CI-V:      0x%02X (ESP32=0x%02X)\n", cfg.radio_addr, LB_ADDR_ESP32);
        outf("UART1 TX inv:   %s\n", cfg.uart_tx_inv ? "ON (NPN)" : "OFF (normal/BSS138)");
        outf("Timeout:        %" PRIu32 " ms\n", cfg.timeout_ms);
        return;
    }
    if (strcmp(argv[1], "port") == 0 && argc >= 3) {
        if (strcmp(argv[2], "usb") == 0) {
            link_set_port(LINK_PORT_USB);
            outf("Puerto activo -> USB Host (guardado en NVS).\n");
        } else if (strcmp(argv[2], "remote") == 0) {
            link_set_port(LINK_PORT_REMOTE);
            outf("Puerto activo -> REMOTE UART1 GPIO17/18 (guardado en NVS).\n");
        } else {
            outf("Uso: radio port <usb|remote>\n");
        }
        return;
    }
    if (strcmp(argv[1], "baud") == 0 && argc >= 3) {
        uint32_t b = (uint32_t)strtoul(argv[2], NULL, 10);
        if (link_set_baud(b) == ESP_OK) {
            outf("Velocidad CI-V -> %" PRIu32 " bps (guardada en NVS).\n", b);
        } else {
            outf("Velocidad invalida (1200..230400).\n");
        }
        return;
    }
    if (strcmp(argv[1], "addr") == 0 && argc >= 3) {
        uint8_t a = (uint8_t)strtoul(argv[2], NULL, 16);
        if (link_set_radio_addr(a) == ESP_OK) {
            outf("Direccion CI-V radio -> 0x%02X (guardada en NVS).\n", a);
        } else {
            outf("Direccion invalida (ej: 94).\n");
        }
        return;
    }
    if (strcmp(argv[1], "txinv") == 0 && argc >= 3) {
        bool inv = (atoi(argv[2]) != 0);
        link_set_tx_inv(inv);
        outf("UART1 TX invertido -> %s (guardado en NVS).\n", inv ? "ON" : "OFF");
        return;
    }
    if (strcmp(argv[1], "autobaud") == 0) {
        static const uint32_t BAUDS[] = { 115200, 19200, 9600, 57600, 38400, 4800 };
        outf("Probando velocidades en puerto %s (dir 0x%02X)...\n",
             cfg.port == LINK_PORT_USB ? "USB" : "REMOTE", cfg.radio_addr);
        for (size_t i = 0; i < sizeof(BAUDS) / sizeof(BAUDS[0]); i++) {
            link_set_baud(BAUDS[i]);
            vTaskDelay(pdMS_TO_TICKS(60));
            if (!link_bus_lock(1000)) continue;
            lb_ping_t p;
            int rc = lb_ping(link_bus_client(), &p);
            uint64_t hz = 0;
            int frc = (rc != LB_RES_OK) ? link_civ_query_freq_hz(&hz) : 0;
            link_bus_unlock();
            if (rc == LB_RES_OK) {
                outf("  [OK!] %" PRIu32 " bps -> LINCE-BUS v%u.%u (LINCE 0.%u.%u, %u apps)\n",
                     BAUDS[i], p.bus_ver_maj, p.bus_ver_min, p.lince_ver_maj, p.lince_ver_min, p.num_apps);
                return;
            } else if (rc == LB_RES_NAK_FA || frc == 1) {
                outf("  [CI-V OK, BUS APAGADO] %" PRIu32 " bps -> IC-7300 responde (freq=%" PRIu64 " Hz), pero LINCE-BUS devolvio FA.\n",
                     BAUDS[i], hz);
                outf("  Enciende Puertos LINCE-BUS en ARCHIVOS -> 3 puntos!\n");
                return;
            } else {
                outf("  [---] %" PRIu32 " bps -> %s\n", BAUDS[i], lb_rc_str(rc));
            }
        }
        link_set_baud(cfg.baud);
        outf("Sin respuesta en ninguna velocidad. Comprueba cable, VBUS 5V y direccion CI-V.\n");
        return;
    }
    outf("Uso: radio <config|port|baud|addr|txinv|autobaud>\n");
}

/* ---- Autotest de los 10 vectores del punto 4 directamente en el ESP32-S3 ---- */
static void cmd_lb_vectors(void)
{
    int ok = 0, total = 0;
    struct { const char *name; uint8_t ord; uint8_t seq; uint8_t d[20]; int n; uint8_t exp[32]; int elen; } V[] = {
        { "1. PING", 0x01, 1, {0}, 0,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x01,0x01,0x00,0x7E,0xFD}, 10 },
        { "2. KEY A down", 0x10, 2, {0x41,0x00,0x00,0x01}, 4,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x10,0x02,0x04,0x41,0x00,0x00,0x01,0x84,0xFD}, 14 },
        { "3. KEY A up", 0x10, 3, {0x41,0x00,0x00,0x00}, 4,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x10,0x03,0x04,0x41,0x00,0x00,0x00,0xAA,0xFD}, 14 },
        { "4. KEY Enter down", 0x10, 4, {0x01,0x01,0x00,0x01}, 4,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x10,0x04,0x04,0x01,0x01,0x00,0x01,0x82,0xFD}, 14 },
        { "5. MOUSE LMB", 0x11, 5, {0xB8,0x01,0x02,0x01,0x01,0x00}, 6,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x11,0x05,0x06,0xB8,0x01,0x02,0x01,0x01,0x00,0x59,0xFD}, 16 },
        { "6. MOUSE wheel -1", 0x11, 6, {0xB8,0x01,0x02,0x01,0x00,0xFF}, 6,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x11,0x06,0x06,0xB8,0x01,0x02,0x01,0x00,0xFB,0x04,0x8A,0xFD}, 17 },
        { "7. PAD 2 A+Der", 0x12, 7, {0x01,0x18,0x00,0x00,0x00,0x00,0x00}, 7,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x12,0x07,0x07,0x01,0x18,0x00,0x00,0x00,0x00,0x00,0x5D,0xFD}, 17 },
        { "8. DIAL -5", 0x13, 8, {0xFB,0xFF,0x00,0x00}, 4,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x13,0x08,0x04,0xFB,0x00,0xFB,0x04,0x00,0x00,0xD7,0xFD}, 16 },
        { "9. SD_LS root", 0x20, 9, {0x00,0x00}, 2,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x20,0x09,0x02,0x00,0x00,0x14,0xFD}, 12 },
        { "10. SD_RD FT8LOG.ADI", 0x21, 10, {0,0,0,0,0x27,'F','T','8','L','O','G','.','A','D','I'}, 15,
          {0xFE,0xFE,0x94,0xE8,0x7F,0x21,0x0A,0x0F,0,0,0,0,0x27,'F','T','8','L','O','G','.','A','D','I',0xF6,0xFD}, 25 },
    };
    for (size_t i = 0; i < sizeof(V) / sizeof(V[0]); i++) {
        uint8_t out[LB_TRAMA];
        int got = lb_hace(out, 0x94, V[i].ord, V[i].seq, V[i].n ? V[i].d : NULL, V[i].n);
        bool pass = (got == V[i].elen) && (memcmp(out, V[i].exp, (size_t)got) == 0);
        outf("  [%s] %s (%dB)\n", pass ? "PASS" : "FAIL", V[i].name, got);
        if (pass) ok++;
        total++;
    }
    outf("Resultado en ESP32-S3: %d/%d vectores exactos de guia 08.\n", ok, total);
}

/* ---- Comandos LINCE-BUS (`lb`) ---- */
static void cmd_lb(int argc, char **argv)
{
    if (argc < 2) {
        outf("Uso: lb <ping|diag|handshake|apps|vectors|stress|sd|leido|stats>\n");
        return;
    }
    if (strcmp(argv[1], "vectors") == 0) {
        cmd_lb_vectors();
        return;
    }
    if (strcmp(argv[1], "stats") == 0) {
        lb_client_t *c = link_bus_client();
        if (argc >= 3 && strcmp(argv[2], "reset") == 0) {
            lb_client_reset_stats(c);
            outf("Contadores ESP32 reseteados.\n");
            return;
        }
        uint32_t minr = (c->stats.min_rtt_ms == 0xFFFFFFFFu) ? 0 : c->stats.min_rtt_ms;
        outf("ESP32 LINCE-BUS stats: tx=%" PRIu32 " ok=%" PRIu32 " fa=%" PRIu32 " timeout=%" PRIu32
             " bad_crc=%" PRIu32 " wait80=%" PRIu32 " ign=%" PRIu32 "\n",
             c->stats.tx_frames, c->stats.rx_frames_ok, c->stats.rx_fa, c->stats.rx_timeouts,
             c->stats.rx_bad_crc, c->stats.rx_wait_80, c->stats.rx_ignored);
        outf("RTT ms: min=%" PRIu32 " last=%" PRIu32 " max=%" PRIu32 "  (seq_gen=%u seq_sd=%u)\n",
             minr, c->stats.last_rtt_ms, c->stats.max_rtt_ms, c->seq_gen, c->seq_sd);
        return;
    }

    if (!link_bus_lock(2000)) { outf("Bus ocupado.\n"); return; }
    lb_client_t *c = link_bus_client();

    if (strcmp(argv[1], "ping") == 0) {
        lb_ping_t p;
        int rc = lb_ping(c, &p);
        if (rc == LB_RES_OK) {
            outf("PING OK (%" PRIu32 " ms): bus=%u.%u  LINCE=0.%u.%u  app=%u(0x%02X)  caps=0x%04X  apps=%u  pantalla=%u\n",
                 c->stats.last_rtt_ms, p.bus_ver_maj, p.bus_ver_min,
                 p.lince_ver_maj, p.lince_ver_min, p.app_cargada, p.app_cargada,
                 p.caps, p.num_apps, p.en_pantalla);
        } else {
            outf("PING -> %s\n", lb_rc_str(rc));
        }
    } else if (strcmp(argv[1], "diag") == 0) {
        lb_diag_t d;
        int rc = lb_diag(c, &d);
        if (rc == LB_RES_OK) {
            outf("DIAG radio (%" PRIu32 " ms): buenas=%" PRIu32 "  resp=%" PRIu32 "  malas=%u  teclas_perd=%u  lineas=%" PRIu32 "\n",
                 c->stats.last_rtt_ms, d.buenas, d.respuestas, d.malas, d.teclas_perdidas, d.lineas_leidas);
        } else {
            outf("DIAG -> %s\n", lb_rc_str(rc));
        }
    } else if (strcmp(argv[1], "handshake") == 0) {
        lb_ping_t p;
        uint32_t nl = 0;
        int rc = lb_connect_handshake(c, &p, &nl);
        if (rc == LB_RES_OK) {
            outf("HANDSHAKE OK: LINCE 0.%u.%u, %u apps, cache SD limpiada, prox LEIDO=%" PRIu32 "\n",
                 p.lince_ver_maj, p.lince_ver_min, p.num_apps, nl);
        } else {
            outf("HANDSHAKE -> %s\n", lb_rc_str(rc));
        }
    } else if (strcmp(argv[1], "apps") == 0) {
        for (uint8_t i = 0; i < 64; i++) {
            uint8_t st = 0;
            char name[48];
            int rc = lb_app_name(c, i, &st, name, sizeof(name));
            if (rc != LB_RES_OK) { outf("Error en app %u: %s\n", i, lb_rc_str(rc)); break; }
            if (st == LB_ST_EOF) break;
            if (st == LB_ST_OK) outf("  [%2u] %s\n", i, name);
        }
    } else if (strcmp(argv[1], "abre") == 0 && argc >= 3) {
        uint8_t st = 0; const int rc = lb_app_open(c, (uint8_t)atoi(argv[2]), &st); outf("ABRE -> %s, estado %u\n", lb_rc_str(rc), st);
    } else if (strcmp(argv[1], "cierra") == 0) {
        uint8_t st = 0; const int rc = lb_app_exit(c, &st); outf("CIERRA -> %s, estado %u\n", lb_rc_str(rc), st);
    } else if (strcmp(argv[1], "toca") == 0 && argc >= 4) {
        uint8_t pl[6], rsp[16]; int rl = 0, rc = 0;
        for (int k = 0; k < 3; k++) { lb_build_mouse_payload(pl, atoi(argv[2]), atoi(argv[3]), k == 1, 0); rc = lb_request(c, LB_ORD_MOUSE, pl, 6, rsp, &rl, false); vTaskDelay(pdMS_TO_TICKS(120)); }
        outf("TOCA -> %s\n", lb_rc_str(rc));
    } else if (strcmp(argv[1], "stress") == 0) {
        uint32_t dur_s  = (argc >= 3) ? (uint32_t)strtoul(argv[2], NULL, 10) : 600u;
        uint32_t period = (argc >= 4) ? (uint32_t)strtoul(argv[3], NULL, 10) : 1000u;
        if (period < 50) period = 50;
        link_config_t cfg;
        link_get_config(&cfg);

        lb_diag_t d0 = {0}, d1 = {0};
        int r0 = lb_diag(c, &d0);
        outf("=== STRESS LINCE-BUS: %" PRIu32 " s (cada %" PRIu32 " ms) | puerto=%s @ %" PRIu32 " bps ===\n",
             dur_s, period, cfg.port == LINK_PORT_USB ? "USB" : "REMOTE", cfg.baud);
        if (r0 == LB_RES_OK) {
            outf("DIAG inicial: buenas=%" PRIu32 " malas=%u\n", d0.buenas, d0.malas);
        } else {
            outf("Aviso DIAG inicial: %s\n", lb_rc_str(r0));
        }

        uint32_t t_start = (uint32_t)(esp_timer_get_time() / 1000ULL);
        uint32_t ok_n = 0, fail_n = 0, rtt_sum = 0, rtt_min = 0xFFFFFFFFu, rtt_max = 0;
        uint32_t last_report = t_start;

        while (1) {
            if (key_pressed_nonblock()) { outf("\nDetenido por teclado USB.\n"); break; }
            uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
            if ((now - t_start) >= dur_s * 1000u) break;

            lb_ping_t p;
            int rc = lb_ping(c, &p);
            if (rc == LB_RES_OK) {
                uint32_t rtt = c->stats.last_rtt_ms;
                ok_n++;
                rtt_sum += rtt;
                if (rtt < rtt_min) rtt_min = rtt;
                if (rtt > rtt_max) rtt_max = rtt;
            } else {
                fail_n++;
                outf("  [t=%" PRIu32 "s] FALLO PING: %s\n", (now - t_start) / 1000u, lb_rc_str(rc));
            }
            if ((now - last_report) >= 15000u) {
                last_report = now;
                outf("  [t=%" PRIu32 "/%" PRIu32 "s] ok=%" PRIu32 " fail=%" PRIu32 " rtt(min/avg/max)=%" PRIu32 "/%" PRIu32 "/%" PRIu32 " ms\n",
                     (now - t_start) / 1000u, dur_s, ok_n, fail_n,
                     ok_n ? rtt_min : 0, ok_n ? (rtt_sum / ok_n) : 0, rtt_max);
            }
            vTaskDelay(pdMS_TO_TICKS(period));
        }

        int r1 = lb_diag(c, &d1);
        uint32_t elapsed_s = ((uint32_t)(esp_timer_get_time() / 1000ULL) - t_start) / 1000u;
        if (elapsed_s == 0) elapsed_s = 1;
        outf("=== RESUMEN PUNTO 12 ===\n");
        outf("  Puerto/Baud: %s @ %" PRIu32 " bps  (duracion %" PRIu32 " s)\n",
             cfg.port == LINK_PORT_USB ? "USB" : "REMOTE", cfg.baud, elapsed_s);
        outf("  PINGs:       ok=%" PRIu32 "  fallos=%" PRIu32 "\n", ok_n, fail_n);
        outf("  RTT ms:      min=%" PRIu32 "  media=%" PRIu32 "  max=%" PRIu32 "\n",
             ok_n ? rtt_min : 0, ok_n ? (rtt_sum / ok_n) : 0, rtt_max);
        if (r1 == LB_RES_OK) {
            uint32_t dm = (r0 == LB_RES_OK && d1.malas >= d0.malas) ? (uint32_t)(d1.malas - d0.malas) : d1.malas;
            outf("  DIAG radio:  buenas=%" PRIu32 "  malas_nuevas=%" PRIu32 " (total %u)  teclas_perd=%u\n",
                 d1.buenas, dm, d1.malas, d1.teclas_perdidas);
        }
    } else if (strcmp(argv[1], "sd") == 0 && argc >= 3) {
        if (strcmp(argv[2], "ls") == 0) {
            const char *dir = (argc >= 4) ? argv[3] : "";
            for (uint16_t skip = 0; skip < 200; skip++) {
                lb_sd_entry_t e;
                int rc = lb_sd_ls(c, skip, dir, &e);
                if (rc != LB_RES_OK) { outf("SD LS error: %s\n", lb_rc_str(rc)); break; }
                if (e.estado == LB_ST_EOF) break;
                if (e.estado != LB_ST_OK) { outf("SD LS estado=%u\n", e.estado); break; }
                outf("  %s %10" PRIu32 "  %s\n", e.es_dir ? "[DIR]" : "     ", e.tam, e.nombre);
            }
        } else if (strcmp(argv[2], "stat") == 0 && argc >= 4) {
            uint8_t st = 0;
            uint32_t sz = 0, crc = 0;
            int rc = lb_sd_stat(c, argv[3], &st, &sz, &crc);
            if (rc == LB_RES_OK && st == LB_ST_OK) {
                outf("SD STAT '%s': tam=%" PRIu32 " B  CRC32=0x%08" PRIX32 "\n", argv[3], sz, crc);
            } else {
                outf("SD STAT -> %s (st=%u)\n", lb_rc_str(rc), st);
            }
        } else if (strcmp(argv[2], "read") == 0 && argc >= 4) {
            uint32_t maxb = (argc >= 5) ? (uint32_t)strtoul(argv[4], NULL, 10) : 512u;
            uint32_t off = 0, t0 = (uint32_t)(esp_timer_get_time() / 1000ULL);
            while (off < maxb) {
                uint8_t st = 0, buf[LB_SD_READ_MAX];
                int got = 0;
                uint8_t req = (maxb - off < LB_SD_READ_MAX) ? (uint8_t)(maxb - off) : LB_SD_READ_MAX;
                int rc = lb_sd_read_chunk(c, argv[3], off, req, &st, buf, &got);
                if (rc != LB_RES_OK) { outf("\nSD READ error: %s\n", lb_rc_str(rc)); break; }
                if (st == LB_ST_EOF || got == 0) break;
                if (st != LB_ST_OK) { outf("\nSD READ estado=%u\n", st); break; }
                char chunk[LB_SD_READ_MAX + 1];
                for (int i = 0; i < got; i++) {
                    chunk[i] = ((buf[i] >= 32 && buf[i] < 127) || buf[i] == '\n' || buf[i] == '\r') ? (char)buf[i] : '.';
                }
                chunk[got] = '\0';
                outf("%s", chunk);
                off += (uint32_t)got;
            }
            uint32_t dt = (uint32_t)(esp_timer_get_time() / 1000ULL) - t0;
            if (dt == 0) dt = 1;
            outf("\n--- Leidos %" PRIu32 " B en %" PRIu32 " ms (%" PRIu32 " B/s) ---\n",
                 off, dt, (off * 1000u) / dt);
        } else {
            outf("Uso: lb sd <ls [dir] | stat <ruta> | read <ruta> [max_bytes]>\n");
        }
    } else if (strcmp(argv[1], "leido") == 0) {
        uint32_t n = (argc >= 3 && strcmp(argv[2], "last") != 0)
                     ? (uint32_t)strtoul(argv[2], NULL, 10) : 0xFFFFFFFFu;
        uint8_t st = 0;
        uint32_t out_n = 0;
        char txt[64];
        int rc = lb_leido(c, n, &st, &out_n, txt, sizeof(txt));
        if (rc == LB_RES_OK) {
            outf("LEIDO st=%u num=%" PRIu32 " txt='%s'\n", st, out_n, txt);
        } else {
            outf("LEIDO -> %s\n", lb_rc_str(rc));
        }
    } else {
        outf("Subcomando desconocido '%s'. Usa 'help'.\n", argv[1]);
    }

    link_bus_unlock();
}

/* ---- Comandos CI-V ---- */
static void cmd_civ(int argc, char **argv)
{
    if (argc < 2) {
        outf("Uso: civ <monitor off|raw|decode | query freq|mode|smeter|swr|ptt | send <hex...>>\n");
        return;
    }
    if (strcmp(argv[1], "monitor") == 0) {
        if (argc < 3) {
            civ_mon_mode_t m = link_get_monitor();
            outf("Monitor CI-V: %s\n", m == CIV_MON_OFF ? "off" : m == CIV_MON_RAW ? "raw" : "decode");
            return;
        }
        if (strcmp(argv[2], "off") == 0) link_set_monitor(CIV_MON_OFF);
        else if (strcmp(argv[2], "raw") == 0) link_set_monitor(CIV_MON_RAW);
        else if (strcmp(argv[2], "decode") == 0) link_set_monitor(CIV_MON_DECODE);
        else { outf("Uso: civ monitor <off|raw|decode>\n"); return; }
        outf("Monitor CI-V -> %s\n", argv[2]);
        return;
    }
    if (strcmp(argv[1], "query") == 0 && argc >= 3) {
        if (!link_bus_lock(2000)) { outf("Bus ocupado.\n"); return; }
        if (strcmp(argv[2], "freq") == 0) {
            uint64_t hz = 0;
            if (link_civ_query_freq_hz(&hz) == 1) {
                outf("Frecuencia IC-7300: %" PRIu64 " Hz (%.6f MHz)\n", hz, (double)hz / 1e6);
            } else {
                outf("Sin respuesta a CI-V 0x03.\n");
            }
        } else if (strcmp(argv[2], "mode") == 0) {
            uint8_t mode = 0, filt = 0;
            if (link_civ_query_mode(&mode, &filt) == 1) {
                static const char *MODES[] = {"LSB","USB","AM","CW","RTTY","FM","WFM","CW-R","RTTY-R"};
                outf("Modo IC-7300: %s (0x%02X) FIL%u\n", mode < 9 ? MODES[mode] : "?", mode, filt);
            } else {
                outf("Sin respuesta a CI-V 0x04.\n");
            }
        } else if (strcmp(argv[2], "smeter") == 0) {
            uint16_t v = 0;
            if (link_civ_query_meter(0x02, &v) == 1) outf("S-meter crudo (0..255): %u\n", v);
            else outf("Sin respuesta a CI-V 15 02.\n");
        } else if (strcmp(argv[2], "swr") == 0) {
            uint16_t v = 0;
            if (link_civ_query_meter(0x12, &v) == 1) outf("SWR crudo (0..255): %u\n", v);
            else outf("Sin respuesta a CI-V 15 12.\n");
        } else if (strcmp(argv[2], "ptt") == 0) {
            uint8_t tx = 0;
            if (link_civ_query_ptt(&tx) == 1) outf("Estado PTT: %s\n", tx ? "TX" : "RX");
            else outf("Sin respuesta a CI-V 1C 00.\n");
        } else {
            outf("Uso: civ query <freq|mode|smeter|swr|ptt>\n");
        }
        link_bus_unlock();
        return;
    }
    if (strcmp(argv[1], "send") == 0 && argc >= 3) {
        uint8_t frame[100];
        int n = 0;
        for (int i = 2; i < argc && n < (int)sizeof(frame); i++) {
            frame[n++] = (uint8_t)strtoul(argv[i], NULL, 16);
        }
        if (n < 6 || frame[0] != 0xFE || frame[1] != 0xFE || frame[n - 1] != 0xFD) {
            outf("Trama CI-V invalida (debe empezar por FE FE y terminar en FD).\n");
            return;
        }
        if (link_civ_is_tx_blocked(frame, n)) {
            outf("BLOQUEADO: no se permite transmitir RF (PTT / ATU Tune / Voice / CW TX) hasta Fase 6 con carga artificial.\n");
            return;
        }
        if (!link_bus_lock(2000)) { outf("Bus ocupado.\n"); return; }
        uint8_t rsp[100];
        int rn = link_civ_exchange(frame, n, rsp, sizeof(rsp), 400);
        link_bus_unlock();
        if (rn > 0) {
            char hex[320];
            int p = snprintf(hex, sizeof(hex), "RX (%dB): ", rn);
            for (int i = 0; i < rn && p < (int)sizeof(hex) - 4; i++) {
                p += snprintf(hex + p, sizeof(hex) - (size_t)p, "%02X ", rsp[i]);
            }
            outf("%s\n", hex);
        } else {
            outf("Sin respuesta (rc=%d).\n", rn);
        }
        return;
    }
    outf("Uso: civ <monitor|query|send>\n");
}

static void cmd_hid(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "status") == 0) {
        link_hid_status_t h;
        link_hid_get_status(&h);
        outf("HID activo:     %s (debug=%s)\n", h.enabled ? "SI" : "NO", h.debug ? "ON" : "OFF");
        outf("Raton:          %s  pos=(%d,%d) btns=0x%02X sens=%u\n",
             h.mouse_connected ? "CONECTADO" : "no", h.mouse_x, h.mouse_y, h.mouse_btns, h.mouse_sens);
        outf("Teclado:        %s  layout=%s\n",
             h.kbd_connected ? "CONECTADO" : "no", h.layout == HID_LAYOUT_ES ? "ES" : "EN");
        outf("Gamepads:       P1=%s  P2=%s\n",
             h.pad_connected[0] ? "CONECTADO" : "no",
             h.pad_connected[1] ? "CONECTADO" : "no");
        outf("Enviados:       mouse=%" PRIu32 " key=%" PRIu32 " pad=%" PRIu32 " keepalive=%" PRIu32 " err=%" PRIu32 "\n",
             h.tx_mouse, h.tx_key, h.tx_pad, h.tx_keepalive, h.tx_errors);
        return;
    }
    if (strcmp(argv[1], "enable") == 0 && argc >= 3) {
        bool en = (atoi(argv[2]) != 0);
        link_hid_set_enabled(en);
        outf("HID -> %s\n", en ? "ON" : "OFF");
        return;
    }
    if (strcmp(argv[1], "debug") == 0 && argc >= 3) {
        bool d = (atoi(argv[2]) != 0);
        link_hid_set_debug(d);
        outf("HID debug -> %s\n", d ? "ON" : "OFF");
        return;
    }
    if (strcmp(argv[1], "sens") == 0 && argc >= 3) {
        uint8_t s = (uint8_t)atoi(argv[2]);
        link_hid_set_sens(s);
        outf("Sensibilidad raton -> %u (1..4)\n", s);
        return;
    }
    if (strcmp(argv[1], "layout") == 0 && argc >= 3) {
        if (strcmp(argv[2], "es") == 0) { link_hid_set_layout(HID_LAYOUT_ES); outf("Teclado -> ES\n"); }
        else if (strcmp(argv[2], "en") == 0) { link_hid_set_layout(HID_LAYOUT_EN); outf("Teclado -> EN\n"); }
        else outf("Uso: hid layout <es|en>\n");
        return;
    }
    outf("Uso: hid <status | enable <0|1> | sens <1..4> | layout <es|en> | debug <0|1>>\n");
}

static void cmd_web(int argc, char **argv)
{
    if (argc >= 3 && strcmp(argv[1], "pass") == 0) {
        if (link_web_set_password(argv[2]) == ESP_OK) outf("Clave Web actualizada en NVS.\n");
        else outf("Clave invalida (4..34 chars).\n");
        return;
    }
    link_wifi_status_t ws; link_wifi_get_status(&ws);
    outf("LINCE Web: %s  URL: http://%s/\n", link_web_is_running() ? "ACTIVO (:80)" : "OFF", ws.ip[0] ? ws.ip : "-");
}

static void cmd_remote(int argc, char **argv)
{
    if (argc >= 3 && strcmp(argv[1], "set") == 0) {
        link_remote_set_mask((uint8_t)strtoul(argv[2], NULL, 0));
        outf("Guardado en NVS.\n");
    }
    uint8_t m = link_remote_get_mask();
    outf("rigctld :4532 %s | CI-V TCP :4533 %s | Icom LAN %s   (remote set <0..7>: 1+2+4, sin clave)\n",
         (m & 1) ? "ON" : "OFF", (m & 2) ? "ON" : "OFF", (m & 4) ? "ON" : "OFF");
}

static void cmd_sdr(void)
{
    link_rtlsdr_status_t s; link_rtlsdr_get_status(&s);
    link_sdr_bus_cuenta_t c; link_sdr_bus_cuenta(&c); radio_estado_t r; link_radio_estado(&r);
    outf("Receptor: %s%s  %" PRIu32 " Hz  modo %u  %" PRIu32 " S/s  llegan %" PRIu32 " KB/s  fallos %" PRIu32 "  cuentas %u%% (max %" PRIu32 " us)\n", s.connected ? "si" : "no", s.streaming ? ", en marcha" : "", s.freq_hz, s.demod, s.sample_rate, s.rx_kbps, s.drops, s.dsp_pct, s.dsp_max_us);
    outf("Por el cable: calidad %u  tramas %" PRIu32 "  espectro %" PRIu32 "  recortadas %" PRIu32 "  en cola %" PRIu32 "  descodificador %u  sucesos %u\n", c.calidad, c.tramas, c.espectros, c.recortadas, c.en_cola, c.deco, c.sucesos);
    outf("Radio de Internet: marcha %u  error %u  reserva %u%%  %u kbit/s  %s\n", r.marcha, r.err, r.reserva, r.kbps, r.titulo);
}
static void cmd_bus(int argc, char **argv)      /* bus 7C 01 45 53: una orden 70-7F como si la mandara la radio; la respuesta sale aqui */
{
    uint8_t d[64], r[64]; int n = 0; if (argc < 2) { outf("Uso: bus <orden> [octetos en hex]\n"); return; }
    for (int i = 2; i < argc && n < 64; i++) d[n++] = (uint8_t)strtoul(argv[i], NULL, 16);
    const int k = link_sdr_bus_prueba((uint8_t)strtoul(argv[1], NULL, 16), d, (uint8_t)n, r);
    outf("RESP %d:", k); for (int i = 0; i < k; i++) outf(" %02X", r[i]);
    outf("  "); for (int i = 0; i < k; i++) outf("%c", r[i] >= 32 && r[i] < 127 ? r[i] : '.');
    outf("\n");
}
static void cmd_tareas(void)      /* la pila que le queda a cada tarea, en el peor momento */
{
    static const char *const N[] = { "civ_scope", "rtl_tcp", "sdr_bus", "lora", "rad_red", "rad_mp3", "httpd", "tiT", "link_cli", "usbh_hub", "esp_timer", "wifi" };
    for (size_t i = 0; i < sizeof N / sizeof *N; i++) { TaskHandle_t t = xTaskGetHandle(N[i]); if (t) outf("%-10s %u\n", N[i], (unsigned)uxTaskGetStackHighWaterMark(t)); }
    outf("SRAM %u  bloque mayor %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}

static void cmd_scope(int argc, char **argv)
{
    if (argc >= 2 && (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "off") == 0)) {
        link_scope_set_enabled(strcmp(argv[1], "on") == 0);
        outf("Scope 0x27 -> %s\n", argv[1]);
        return;
    }
    link_scope_status_t ss; link_scope_get_status(&ss);
    outf("Scope 0x27: %s  fps=%.1f  sweeps=%" PRIu32 "  span=%" PRIu64 "..%" PRIu64 " Hz\n",
         ss.enabled ? "ON" : "OFF", (double)ss.fps_x10 / 10.0, ss.sweeps_total, ss.start_hz, ss.end_hz);
    outf("OmniShack:  %s  %s:%u  pkts=%" PRIu32 "\n",
         ss.omni_enabled ? "ON" : "OFF", ss.omni_ip[0] ? ss.omni_ip : "-", ss.omni_port, ss.omni_tx_pkts);
}

static void cmd_gpio(void)
{
    outf("Switches modo: SW0(GPIO%d)=%d  SW1(GPIO%d)=%d  SW2(GPIO%d)=%d  BTN_RST(GPIO%d)=%d\n",
         LINK_SW0_GPIO, gpio_get_level(LINK_SW0_GPIO),
         LINK_SW1_GPIO, gpio_get_level(LINK_SW1_GPIO),
         LINK_SW2_GPIO, gpio_get_level(LINK_SW2_GPIO),
         LINK_BTN_RESET_GPIO, gpio_get_level(LINK_BTN_RESET_GPIO));
    outf("UART1 REMOTE:  TX=GPIO%d  RX=GPIO%d  (USB-OTG: D-=GPIO19 D+=GPIO20)\n",
         LINK_UART1_TX_GPIO, LINK_UART1_RX_GPIO);
}

static void cmd_log(int argc, char **argv)
{
    if (argc < 3 || strcmp(argv[1], "level") != 0) {
        outf("Uso: log level <0=none 1=err 2=warn 3=info 4=debug>\n");
        return;
    }
    int lvl = atoi(argv[2]);
    if (lvl < 0) lvl = 0;
    if (lvl > 4) lvl = 4;
    esp_log_level_set("*", (esp_log_level_t)lvl);
    outf("Log level global -> %d\n", lvl);
}

static void cmd_help(void)
{
    outf(
        "\n=== LINCE-Link CLI de Auditoria (USB + WiFi TCP :23) ===\n"
        "  sys info | mem | tasks | temp | reboot\n"
        "  wifi status | scan | set <ssid> [pass] | clear   (guardado en NVS)\n"
        "  usb status | ls\n"
        "  hid status | enable <0|1> | sens <1..4> | layout <es|en> | debug <0|1>\n"
        "  radio config | port <usb|remote> | baud <bps> | addr <hex> | txinv <0|1> | autobaud\n"
        "  lb ping | diag | handshake | apps | vectors | stats [reset]\n"
        "  lb stress [segundos=600] [periodo_ms=1000]       (prueba 10 min punto 11/12)\n"
        "  lb sd ls [dir] | sd stat <ruta> | sd read <ruta> [maxB]\n"
        "  lb leido [num|last]\n"
        "  civ monitor <off|raw|decode> | query <freq|mode|smeter|swr|ptt> | send <hex...>\n"
        "  web [pass <nueva>] | remote [set <0..7>]\n"
        "  gpio status\n"
        "  log level <0..4>\n\n"
    );
}

static void dispatch_line_locked(char *line)
{
    char *argv[24];
    int argc = 0;
    char *p = line;
    while (*p && argc < 24) {
        while (*p && isspace((unsigned char)*p)) p++;
        if (!*p) break;
        argv[argc++] = p;
        while (*p && !isspace((unsigned char)*p)) p++;
        if (*p) *p++ = '\0';
    }
    if (argc == 0) return;

    if (strcmp(argv[0], "help") == 0 || strcmp(argv[0], "?") == 0) cmd_help();
    else if (strcmp(argv[0], "sys") == 0)   cmd_sys(argc, argv);
    else if (strcmp(argv[0], "wifi") == 0 || strcmp(argv[0], "net") == 0) cmd_wifi(argc, argv);
    else if (strcmp(argv[0], "pide") == 0 && argc > 1) { int st = 0, ms = 0; const int n = link_net_prueba(argv[1], &st, &ms); outf("PIDE: %d octetos, estado %d, %d ms. SRAM %u, bloque %u, minimo %u\n", n, st, ms, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)); }
    else if (strcmp(argv[0], "usb") == 0)   cmd_usb(argc, argv);
    else if (strcmp(argv[0], "hid") == 0)   cmd_hid(argc, argv);
    else if (strcmp(argv[0], "web") == 0)   cmd_web(argc, argv);
    else if (strcmp(argv[0], "remote") == 0) cmd_remote(argc, argv);
    else if (strcmp(argv[0], "scope") == 0) cmd_scope(argc, argv);
    else if (strcmp(argv[0], "radio") == 0) cmd_radio(argc, argv);
    else if (strcmp(argv[0], "lb") == 0)    cmd_lb(argc, argv);
    else if (strcmp(argv[0], "civ") == 0)   cmd_civ(argc, argv);
    else if (strcmp(argv[0], "gpio") == 0)  cmd_gpio();
    else if (strcmp(argv[0], "sdr") == 0)   cmd_sdr();
    else if (strcmp(argv[0], "bus") == 0)   cmd_bus(argc, argv);
    else if (strcmp(argv[0], "tareas") == 0) cmd_tareas();
    else if (strcmp(argv[0], "log") == 0)   cmd_log(argc, argv);
    else outf("Comando desconocido '%s'. Escribe 'help'.\n", argv[0]);
}

void link_cli_exec_remote(char *line)
{
    if (!s_cli_mux) return;
    if (xSemaphoreTake(s_cli_mux, pdMS_TO_TICKS(5000)) == pdTRUE) {
        dispatch_line_locked(line);
        xSemaphoreGive(s_cli_mux);
    }
}

void link_cli_exec_capture(char *line, char *out_buf, size_t out_cap)
{
    if (!s_cli_mux || !out_buf || out_cap < 2) return;
    out_buf[0] = '\0';
    if (xSemaphoreTake(s_cli_mux, pdMS_TO_TICKS(5000)) == pdTRUE) {
        s_cap_buf = out_buf;
        s_cap_cap = out_cap;
        s_cap_len = 0;
        dispatch_line_locked(line);
        s_cap_buf = NULL;
        s_cap_cap = 0;
        s_cap_len = 0;
        xSemaphoreGive(s_cli_mux);
    }
}

static void cli_task(void *arg)
{
    (void)arg;
    uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0);

    temperature_sensor_config_t tcfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&tcfg, &s_tsens) == ESP_OK) {
        temperature_sensor_enable(s_tsens);
    }

    char line[256];
    int pos = 0;
    uint8_t prev_ch = 0;
    printf("\nLINCE-Link ESP32-S3 listo. Escribe 'help' para ver todos los comandos.\n");
    printf("lince> ");
    fflush(stdout);

    while (1) {
        uint8_t ch = 0;
        if (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(100)) <= 0) continue;

        if (ch == '\n' && prev_ch == '\r') {
            prev_ch = ch;
            continue;
        }
        prev_ch = ch;

        if (ch == '\r' || ch == '\n') {
            printf("\n");
            line[pos] = '\0';
            if (pos > 0 && xSemaphoreTake(s_cli_mux, pdMS_TO_TICKS(5000)) == pdTRUE) {
                dispatch_line_locked(line);
                xSemaphoreGive(s_cli_mux);
            }
            pos = 0;
            printf("lince> ");
            fflush(stdout);
        } else if (ch == 0x08 || ch == 0x7F) {
            if (pos > 0) {
                pos--;
                printf("\b \b");
                fflush(stdout);
            }
        } else if (ch >= 0x20 && ch < 0x7F && pos < (int)sizeof(line) - 1) {
            line[pos++] = (char)ch;
            putchar(ch);
            fflush(stdout);
        }
    }
}

void link_cli_start(void)
{
    s_cli_mux = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(cli_task, "lince_cli", 6144, NULL, 5, NULL, 0);
}
