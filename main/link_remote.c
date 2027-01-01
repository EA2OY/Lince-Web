/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Hamlib rigctld (:4532) + CI-V Raw TCP (:4533) + Icom LAN UDP (:50001-50003).
 * Apagados de fábrica: se encienden en Ajustes, en la app LINCE WEB de la radio o con `remote` en la consola.
 * Todos los protocolos respetan estrictamente el Interlock de seguridad RF (TX bloqueado salvo armado).
 */
#include "link_remote.h"
#include "link_transport.h"
#include "link_audio.h"
#include "link_wifi.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs.h"
#include "lwip/sockets.h"

static const char *TAG = "LINK_REM";
#define NVS_REM_NS "lincermt"

static link_remote_status_t s_st = { .enabled = false, .enabled_mask = 0 };   /* de fábrica, cerrados: estos protocolos no tienen clave */

/* ---- 1. HAMLIB rigctld (TCP :4532) ---- */
static const char *civ_to_hamlib_mode(uint8_t m, uint8_t data)
{
    if (data && m == 1) return "PKTUSB";
    if (data && m == 0) return "PKTLSB";
    switch (m) {
    case 0: return "LSB";
    case 1: return "USB";
    case 2: return "AM";
    case 3: return "CW";
    case 4: return "RTTY";
    case 5: return "FM";
    case 7: return "CWR";
    case 8: return "RTTYR";
    default: return "USB";
    }
}

static bool hamlib_to_civ_mode(const char *s, uint8_t *m, int *data)
{
    *data = 0;
    if (strcasecmp(s, "LSB") == 0)    { *m = 0; return true; }
    if (strcasecmp(s, "USB") == 0)    { *m = 1; return true; }
    if (strcasecmp(s, "PKTLSB") == 0) { *m = 0; *data = 1; return true; }
    if (strcasecmp(s, "PKTUSB") == 0) { *m = 1; *data = 1; return true; }
    if (strcasecmp(s, "AM") == 0)     { *m = 2; return true; }
    if (strcasecmp(s, "CW") == 0)     { *m = 3; return true; }
    if (strcasecmp(s, "RTTY") == 0)   { *m = 4; return true; }
    if (strcasecmp(s, "FM") == 0)     { *m = 5; return true; }
    if (strcasecmp(s, "CWR") == 0)    { *m = 7; return true; }
    if (strcasecmp(s, "RTTYR") == 0)  { *m = 8; return true; }
    return false;
}

static void handle_rigctld_line(int cs, const char *line)
{
    char out[384];
    link_radio_state_t rs;
    link_civ_get_cached_state(&rs);
    s_st.rigctld_cmds++;

    if (strcmp(line, "f") == 0 || strcmp(line, "\\get_freq") == 0) {
        snprintf(out, sizeof(out), "%llu\n", (unsigned long long)rs.freq_hz);
    } else if (strncmp(line, "F ", 2) == 0 || strncmp(line, "\\set_freq ", 10) == 0) {
        const char *p = strchr(line, ' ') + 1;
        uint64_t hz = (uint64_t)strtod(p, NULL);
        bool ok = false;
        if (hz >= 30000 && hz <= 74800000 && link_bus_lock(300)) {
            ok = (link_civ_set_freq_hz(hz) > 0);
            link_bus_unlock();
        }
        snprintf(out, sizeof(out), "RPRT %d\n", ok ? 0 : -1);
    } else if (strcmp(line, "m") == 0 || strcmp(line, "\\get_mode") == 0) {
        int pb = (rs.mode == 3 || rs.mode == 7) ? 500 : 2400;
        snprintf(out, sizeof(out), "%s\n%d\n", civ_to_hamlib_mode(rs.mode, rs.data_mode), pb);
    } else if (strncmp(line, "M ", 2) == 0 || strncmp(line, "\\set_mode ", 10) == 0) {
        char mstr[16] = {0}; int pb = 0;
        const char *p = strchr(line, ' ') + 1;
        sscanf(p, "%15s %d", mstr, &pb);
        uint8_t m = 1; int dm = 0; bool ok = false;
        if (hamlib_to_civ_mode(mstr, &m, &dm) && link_bus_lock(300)) {
            ok = (link_civ_set_mode(m, rs.filt ? rs.filt : 1, dm) > 0);
            link_bus_unlock();
        }
        snprintf(out, sizeof(out), "RPRT %d\n", ok ? 0 : -1);
    } else if (strcmp(line, "v") == 0 || strcmp(line, "\\get_vfo") == 0) {
        snprintf(out, sizeof(out), "%s\n", rs.vfo ? "VFOB" : "VFOA");
    } else if (strncmp(line, "V ", 2) == 0 || strncmp(line, "\\set_vfo ", 9) == 0) {
        const char *p = strchr(line, ' ') + 1;
        uint8_t v = (strncasecmp(p, "VFOB", 4) == 0) ? 0x01 : 0x00;
        bool ok = false;
        if (link_bus_lock(300)) { ok = (link_civ_set_cmd1(0x07, v) > 0); link_bus_unlock(); }
        snprintf(out, sizeof(out), "RPRT %d\n", ok ? 0 : -1);
    } else if (strcmp(line, "s") == 0 || strcmp(line, "\\get_split_vfo") == 0) {
        snprintf(out, sizeof(out), "%u\n%s\n", rs.split ? 1u : 0u, rs.vfo ? "VFOA" : "VFOB");
    } else if (strcmp(line, "t") == 0 || strcmp(line, "\\get_ptt") == 0) {
        snprintf(out, sizeof(out), "%u\n", (rs.ptt || link_audio_is_ptt_active()) ? 1u : 0u);
    } else if (strncmp(line, "T ", 2) == 0 || strncmp(line, "\\set_ptt ", 9) == 0) {
        const char *p = strchr(line, ' ') + 1;
        int want = atoi(p);
        if (want && !link_audio_is_tx_armed()) {
            snprintf(out, sizeof(out), "RPRT -11\n"); /* TX bloqueado por seguridad RF */
        } else {
            esp_err_t er = link_audio_set_ptt_remote(want != 0);
            snprintf(out, sizeof(out), "RPRT %d\n", er == ESP_OK ? 0 : -1);
        }
    } else if (strncmp(line, "l ", 2) == 0 || strncmp(line, "\\get_level ", 11) == 0) {
        const char *p = strchr(line, ' ') + 1;
        if (strcasecmp(p, "STRENGTH") == 0) {
            int db = (rs.smeter <= 120) ? (-54 + (rs.smeter * 54) / 120) : (((rs.smeter - 120) * 60) / 121);
            snprintf(out, sizeof(out), "%d\n", db);
        } else if (strcasecmp(p, "RFPOWER") == 0) {
            snprintf(out, sizeof(out), "%.3f\n", rs.rfpwr_lvl / 255.0);
        } else if (strcasecmp(p, "AF") == 0) {
            snprintf(out, sizeof(out), "%.3f\n", rs.af_lvl / 255.0);
        } else if (strcasecmp(p, "RF") == 0) {
            snprintf(out, sizeof(out), "%.3f\n", rs.rf_lvl / 255.0);
        } else if (strcasecmp(p, "SQL") == 0) {
            snprintf(out, sizeof(out), "%.3f\n", rs.sql_lvl / 255.0);
        } else {
            snprintf(out, sizeof(out), "RPRT -11\n");
        }
    } else if (strncmp(line, "S ", 2) == 0 || strncmp(line, "\\set_split_vfo ", 15) == 0) {
        int sp = atoi(strchr(line, ' ') + 1);
        bool ok = false;
        if (link_bus_lock(300)) { ok = (link_civ_set_cmd1(0x0F, sp ? 1 : 0) > 0); link_bus_unlock(); }
        snprintf(out, sizeof(out), "RPRT %d\n", ok ? 0 : -1);
    } else if (strcmp(line, "_") == 0 || strcmp(line, "\\get_info") == 0) {
        snprintf(out, sizeof(out), "IC-7300\n");
    } else if (strcmp(line, "\\chk_vfo") == 0) {
        snprintf(out, sizeof(out), "0\n");
    } else if (strcmp(line, "\\get_powerstat") == 0) {
        snprintf(out, sizeof(out), "%u\n", rs.ok ? 1u : 0u);
    } else if (strcmp(line, "\\dump_state") == 0) {
        snprintf(out, sizeof(out),
                 "1\n3073\n2\n30000.000000 74800000.000000 0x1ff -1 -1 0x1 0x1\n0 0 0 0 0 0 0\n"
                 "1800000.000000 54000000.000000 0x1ff 1000 100000 0x1 0x1\n0 0 0 0 0 0 0\n"
                 "0x1ff 1\n0 0\n0x1ff 2400\n0 0\n9999\n9999\n0\n0\n0\n0\n0\n0\n0\n0\n");
    } else {
        snprintf(out, sizeof(out), "RPRT -11\n");      /* no lo sabemos hacer: decir que sí engañaba al programa */
    }
    send(cs, out, strlen(out), 0);
}

/* ---- 2. Tarea unificada TCP: Hamlib rigctld (:4532) + CI-V Raw TCP (:4533) ---- */
static int open_tcp_listener(uint16_t port)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    int fl = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(fd, 2) != 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static void remote_tcp_task(void *arg)
{
    (void)arg;
    int l_rig = -1, l_civ = -1, c_rig = -1, c_civ = -1;
    char rig_line[128]; int rig_pos = 0;
    uint8_t civ_buf[128]; int civ_pos = 0;

    for (;;) {
        if (l_rig < 0) l_rig = open_tcp_listener(LINK_RIGCTLD_PORT);
        if (l_civ < 0) l_civ = open_tcp_listener(LINK_CIV_TCP_PORT);
        if (l_rig < 0 && l_civ < 0) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }

        fd_set rfds;
        FD_ZERO(&rfds);
        int maxfd = 0;
        if (l_rig >= 0) { FD_SET(l_rig, &rfds); if (l_rig > maxfd) maxfd = l_rig; }
        if (l_civ >= 0) { FD_SET(l_civ, &rfds); if (l_civ > maxfd) maxfd = l_civ; }
        if (c_rig >= 0) { FD_SET(c_rig, &rfds); if (c_rig > maxfd) maxfd = c_rig; }
        if (c_civ >= 0) { FD_SET(c_civ, &rfds); if (c_civ > maxfd) maxfd = c_civ; }

        if (c_rig < 0 && link_audio_ptt_is_remote()) (void)link_audio_set_ptt_remote(false);      /* se fue sin soltar */
        struct timeval tv = { .tv_sec = 0, .tv_usec = 100000 };
        if (select(maxfd + 1, &rfds, NULL, NULL, &tv) <= 0) continue;

        if (l_rig >= 0 && FD_ISSET(l_rig, &rfds)) {
            int n = accept(l_rig, NULL, NULL);
            if (n >= 0) {
                if (!(s_st.enabled_mask & LINK_REM_MASK_RIGCTLD)) {
                    close(n);
                } else {
                    if (c_rig >= 0) close(c_rig);
                    if (link_audio_ptt_is_remote()) (void)link_audio_set_ptt_remote(false);      /* entra otro: se suelta */
                    c_rig = n; rig_pos = 0; s_st.rigctld_client = true;
                    int on = 1, idle = 3, intvl = 1, cnt = 3;      /* si se corta la red, se nota en unos 6 s */
                    setsockopt(n, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
                    setsockopt(n, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
                    setsockopt(n, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
                    setsockopt(n, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
                }
            }
        }
        if (l_civ >= 0 && FD_ISSET(l_civ, &rfds)) {
            int n = accept(l_civ, NULL, NULL);
            if (n >= 0) {
                if (!(s_st.enabled_mask & LINK_REM_MASK_CIV_TCP)) {
                    close(n);
                } else {
                    if (c_civ >= 0) close(c_civ);
                    c_civ = n; civ_pos = 0; s_st.civ_tcp_client = true;
                }
            }
        }
        if (c_rig >= 0 && !(s_st.enabled_mask & LINK_REM_MASK_RIGCTLD)) { close(c_rig); c_rig = -1; s_st.rigctld_client = false; }
        if (c_civ >= 0 && !(s_st.enabled_mask & LINK_REM_MASK_CIV_TCP)) { close(c_civ); c_civ = -1; s_st.civ_tcp_client = false; }
        if (c_rig >= 0 && FD_ISSET(c_rig, &rfds)) {
            char rx[64];
            int r = recv(c_rig, rx, sizeof(rx), 0);
            if (r <= 0) { close(c_rig); c_rig = -1; s_st.rigctld_client = false; }
            else {
                for (int i = 0; i < r; i++) {
                    if (rx[i] == '\n' || rx[i] == '\r') {
                        if (rig_pos > 0) {
                            rig_line[rig_pos] = '\0';
                            if (strcmp(rig_line, "q") == 0) { close(c_rig); c_rig = -1; s_st.rigctld_client = false; break; }
                            handle_rigctld_line(c_rig, rig_line);
                            rig_pos = 0;
                        }
                    } else if (rig_pos < (int)sizeof(rig_line) - 1) {
                        rig_line[rig_pos++] = rx[i];
                    }
                }
            }
        }
        if (c_civ >= 0 && FD_ISSET(c_civ, &rfds)) {
            uint8_t rx[64];
            int r = recv(c_civ, rx, sizeof(rx), 0);
            if (r <= 0) { close(c_civ); c_civ = -1; s_st.civ_tcp_client = false; }
            else {
                for (int i = 0; i < r; i++) {
                    if (civ_pos < (int)sizeof(civ_buf)) civ_buf[civ_pos++] = rx[i];
                    if (rx[i] == 0xFD) {
                        if (civ_pos >= 6 && civ_buf[0] == 0xFE && civ_buf[1] == 0xFE) {
                            s_st.civ_tcp_frames++;
                            uint8_t rsp[96];
                            if (link_civ_is_tx_blocked(civ_buf, civ_pos)) {
                                const uint8_t ng[6] = { 0xFE, 0xFE, 0xE0, 0x94, 0xFA, 0xFD };
                                send(c_civ, ng, sizeof(ng), 0);
                            } else if (link_bus_lock(300)) {
                                int n = link_civ_exchange(civ_buf, civ_pos, rsp, sizeof(rsp), 250);
                                link_bus_unlock();
                                if (n > 0) send(c_civ, rsp, n, 0);
                            }
                        }
                        civ_pos = 0;
                    }
                }
            }
        }
    }
}

/* ---- 3. Emulador Icom LAN UDP (:50001 Control + :50002 CI-V) para wfview / RS-BA1 ---- */
static void icom_lan_task(void *arg)
{
    (void)arg;
    int fd_ctrl = socket(AF_INET, SOCK_DGRAM, 0);
    int fd_civ  = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ctrl < 0 || fd_civ < 0) { vTaskDelete(NULL); return; }

    struct sockaddr_in sa1 = { .sin_family = AF_INET, .sin_port = htons(LINK_ICOM_CTRL_PORT), .sin_addr.s_addr = htonl(INADDR_ANY) };
    struct sockaddr_in sa2 = { .sin_family = AF_INET, .sin_port = htons(LINK_ICOM_CIV_PORT),  .sin_addr.s_addr = htonl(INADDR_ANY) };
    bind(fd_ctrl, (struct sockaddr *)&sa1, sizeof(sa1));
    bind(fd_civ,  (struct sockaddr *)&sa2, sizeof(sa2));

    uint8_t rx[256];
    for (;;) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd_ctrl, &rfds);
        FD_SET(fd_civ, &rfds);
        int maxfd = (fd_ctrl > fd_civ ? fd_ctrl : fd_civ) + 1;
        struct timeval tv = { .tv_sec = 0, .tv_usec = 150000 };
        if (select(maxfd, &rfds, NULL, NULL, &tv) <= 0) continue;

        struct sockaddr_in from; socklen_t flen = sizeof(from);
        if (FD_ISSET(fd_ctrl, &rfds)) {
            int n = recvfrom(fd_ctrl, rx, sizeof(rx), 0, (struct sockaddr *)&from, &flen);
            if (n >= 16 && (s_st.enabled_mask & LINK_REM_MASK_ICOM_LAN)) {
                s_st.icom_lan_pkts++;
                s_st.icom_lan_client = true;
                uint16_t ptype = (uint16_t)(rx[4] | ((uint16_t)rx[5] << 8));
                uint8_t tx[16] = {0};
                memcpy(tx, rx, 16);
                /* Intercambiar sentid/rcvdid (offsets 8..11 <-> 12..15) */
                memcpy(tx + 8,  rx + 12, 4);
                memcpy(tx + 12, rx + 8,  4);
                if (ptype == 0x03) { /* ARE_YOU_THERE -> I_AM_HERE (0x04) */
                    tx[4] = 0x04; tx[5] = 0x00;
                    sendto(fd_ctrl, tx, 16, 0, (struct sockaddr *)&from, flen);
                } else if (ptype == 0x06) { /* ARE_YOU_READY -> I_AM_READY (0x06) */
                    sendto(fd_ctrl, tx, 16, 0, (struct sockaddr *)&from, flen);
                } else if (ptype == 0x07 && n >= 21) { /* PING -> PING REPLY */
                    uint8_t pr[21]; memcpy(pr, rx, 21);
                    memcpy(pr + 8, rx + 12, 4); memcpy(pr + 12, rx + 8, 4);
                    pr[16] = 0x01; /* reply flag */
                    sendto(fd_ctrl, pr, 21, 0, (struct sockaddr *)&from, flen);
                }
            }
        }
        if (FD_ISSET(fd_civ, &rfds)) {
            int n = recvfrom(fd_civ, rx, sizeof(rx), 0, (struct sockaddr *)&from, &flen);
            if (n >= 27 && rx[16] == 0xC1 && (s_st.enabled_mask & LINK_REM_MASK_ICOM_LAN)) { /* Icom UDP CI-V data packet */
                s_st.icom_lan_pkts++;
                uint16_t dlen = (uint16_t)(rx[17] | ((uint16_t)rx[18] << 8));
                if (21 + dlen <= n && !link_civ_is_tx_blocked(rx + 21, dlen) && link_bus_lock(250)) {
                    uint8_t rsp[96];
                    int rn = link_civ_exchange(rx + 21, dlen, rsp, sizeof(rsp), 200);
                    link_bus_unlock();
                    if (rn > 0 && 21 + rn <= 128) {
                        uint8_t up[128] = {0};
                        uint32_t tot = (uint32_t)(21 + rn);
                        memcpy(up, &tot, 4);
                        memcpy(up + 8, rx + 12, 4); memcpy(up + 12, rx + 8, 4);
                        up[16] = 0xC1; up[17] = (uint8_t)(rn & 0xFF); up[18] = (uint8_t)(rn >> 8);
                        memcpy(up + 21, rsp, rn);
                        sendto(fd_civ, up, tot, 0, (struct sockaddr *)&from, flen);
                    }
                }
            }
        }
    }
}

esp_err_t link_remote_init(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_REM_NS, NVS_READONLY, &h) == ESP_OK) {
        uint8_t m = 0;
        if (nvs_get_u8(h, "mask", &m) == ESP_OK) s_st.enabled_mask = (m & LINK_REM_MASK_ALL);
        nvs_close(h);
    }
    s_st.enabled = (s_st.enabled_mask != 0);
    xTaskCreatePinnedToCore(remote_tcp_task, "rem_tcp", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(icom_lan_task,   "icom_lan", 4096, NULL, 3, NULL, 0);
    ESP_LOGI(TAG, "Protocolos remotos activos (mask=0x%02X): Hamlib rigctld :%d | CI-V TCP :%d | Icom LAN UDP :%d/%d",
             s_st.enabled_mask, LINK_RIGCTLD_PORT, LINK_CIV_TCP_PORT, LINK_ICOM_CTRL_PORT, LINK_ICOM_CIV_PORT);
    return ESP_OK;
}

void link_remote_get_status(link_remote_status_t *out) { if (out) *out = s_st; }
uint8_t link_remote_get_mask(void) { return s_st.enabled_mask; }

esp_err_t link_remote_set_mask(uint8_t mask)
{
    s_st.enabled_mask = (mask & LINK_REM_MASK_ALL);
    s_st.enabled = (s_st.enabled_mask != 0);
    if (!(s_st.enabled_mask & LINK_REM_MASK_ICOM_LAN)) s_st.icom_lan_client = false;
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_REM_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        nvs_set_u8(h, "mask", s_st.enabled_mask);
        nvs_commit(h);
        nvs_close(h);
    }
    return err;
}
