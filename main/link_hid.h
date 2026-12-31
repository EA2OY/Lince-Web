/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Fase 2: USB Host HID (Ratón, Teclado ES/EN, hasta 2 Gamepads)
 * hacia LINCE-BUS v1 cumpliendo todas las trampas de la guía 08.
 */
#ifndef LINK_HID_H
#define LINK_HID_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HID_LAYOUT_ES = 0,
    HID_LAYOUT_EN = 1,
} hid_layout_t;

typedef struct {
    bool         enabled;
    bool         debug;
    uint8_t      mouse_sens;      /* 1..4 (divisor inverso / paso) */
    hid_layout_t layout;
    bool         mouse_connected;
    bool         kbd_connected;
    bool         pad_connected[2];
    int16_t      mouse_x;
    int16_t      mouse_y;
    uint8_t      mouse_btns;
    uint32_t     tx_mouse;
    uint32_t     tx_key;
    uint32_t     tx_pad;
    uint32_t     tx_keepalive;
    uint32_t     tx_errors;
} link_hid_status_t;

esp_err_t link_hid_init(void);
void      link_hid_get_status(link_hid_status_t *out);
void      link_hid_set_enabled(bool en);
void      link_hid_set_debug(bool dbg);
void      link_hid_set_sens(uint8_t sens);
void      link_hid_set_layout(hid_layout_t lay);

#ifdef __cplusplus
}
#endif

#endif /* LINK_HID_H */
