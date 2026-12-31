/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Servidores de protocolos estándar de la industria:
 *   1) Hamlib rigctld (TCP :4532) — WSJT-X, JTDX, FLDIGI, JS8Call, Log4OM, GridTracker, SDR++
 *   2) CI-V Raw TCP   (TCP :4533) — N1MM+, OmniRig, HRD, puerto COM virtual
 *   3) Icom LAN UDP   (UDP :50001 Control, :50002 CI-V, :50003 Audio) — wfview, RS-BA1, SDR-Control
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_RIGCTLD_PORT      4532
#define LINK_CIV_TCP_PORT      4533
#define LINK_ICOM_CTRL_PORT    50001
#define LINK_ICOM_CIV_PORT     50002
#define LINK_ICOM_AUDIO_PORT   50003

#define LINK_REM_MASK_RIGCTLD  0x01
#define LINK_REM_MASK_CIV_TCP  0x02
#define LINK_REM_MASK_ICOM_LAN 0x04
#define LINK_REM_MASK_ALL      0x07

typedef struct {
    bool     enabled;
    uint8_t  enabled_mask;
    bool     rigctld_client;
    bool     civ_tcp_client;
    bool     icom_lan_client;
    uint32_t rigctld_cmds;
    uint32_t civ_tcp_frames;
    uint32_t icom_lan_pkts;
} link_remote_status_t;

esp_err_t link_remote_init(void);
void      link_remote_get_status(link_remote_status_t *out);
uint8_t   link_remote_get_mask(void);
esp_err_t link_remote_set_mask(uint8_t mask);

#ifdef __cplusplus
}
#endif
