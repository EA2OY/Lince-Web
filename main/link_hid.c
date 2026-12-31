/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Fase 2: CherryUSB Host HID (Ratón, Teclado ES/EN, 2 Gamepads)
 * -> LINCE-BUS v1, cumpliendo todas las trampas de la guía 08.
 */
#include "link_hid.h"
#include "link_transport.h"
#include "link_cli.h"
#include "lincebus_client.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "usbh_core.h"
#include "usbh_hid.h"

static const char *TAG = "LINK_HID";

typedef struct {
    int                role; /* 1=mouse, 2=kbd, 10=pad0, 11=pad1 */
    volatile bool      is_active;
    esp_timer_handle_t timer;
    uint8_t           *buffer;
} hid_ctx_t;

typedef struct {
    int      role;
    uint16_t len;
    uint8_t  data[64];
} hid_raw_msg_t;

typedef struct {
    uint8_t  scancode;
    uint16_t lb_code;
} active_key_t;

typedef struct {
    uint16_t code;
    bool     down;
} kbd_evt_t;

static QueueHandle_t s_raw_q = NULL;
static QueueHandle_t s_kbd_q = NULL;

static link_hid_status_t s_st = {
    .enabled    = true,
    .debug      = false,
    .mouse_sens = 1,
    .layout     = HID_LAYOUT_ES,
    .mouse_x    = 240,
    .mouse_y    = 136,
};

static portMUX_TYPE s_spin = portMUX_INITIALIZER_UNLOCKED;

/* Ratón */
static bool     s_mouse_dirty = false;
static bool     s_mouse_urgent = false;
static int16_t  s_mx = 240, s_my = 136;
static uint8_t  s_mbtns = 0;
static int16_t  s_mwheel = 0;
static struct usbh_hid *s_mouse_cls = NULL;

/* Teclado */
static active_key_t s_keys_down[6];
static int          s_keys_down_n = 0;
static struct usbh_hid *s_kbd_cls = NULL;

/* Gamepads */
typedef struct {
    struct usbh_hid *cls;
    uint16_t buttons;
    int8_t   lx, ly, rx, ry;
    bool     dirty;
    uint32_t last_tx_ms;
} pad_slot_t;
static pad_slot_t s_pads[2];

/* ---- Traductor USB HID Usage ID (página 0x07) -> LINCE-BUS ASCII / especiales ---- */
static uint16_t scancode_to_lb(uint8_t sc, uint8_t mod, hid_layout_t lay)
{
    bool shift = (mod & (HID_MODIFIER_LSHIFT | HID_MODIFIER_RSHIFT)) != 0;
    bool altgr = (mod & HID_MODIFIER_RALT) != 0;

    if (sc >= 0x04 && sc <= 0x1D) { /* A..Z */
        return (uint16_t)((shift ? 'A' : 'a') + (sc - 0x04));
    }

    switch (sc) {
    case 0x28: case 0x58: return 0x0101u; /* Enter / KP Enter */
    case 0x29:            return 0x0102u; /* Esc */
    case 0x2A:            return 0x0103u; /* Backspace */
    case 0x2B:            return 0x0104u; /* Tab */
    case 0x4C:            return 0x0105u; /* Delete */
    case 0x52:            return 0x0106u; /* Up */
    case 0x51:            return 0x0107u; /* Down */
    case 0x50:            return 0x0108u; /* Left */
    case 0x4F:            return 0x0109u; /* Right */
    case 0x4A:            return 0x010Au; /* Home */
    case 0x4D:            return 0x010Bu; /* End */
    case 0x2C:            return ' ';     /* Space */
    default: break;
    }
    if (sc >= 0x3A && sc <= 0x45) return (uint16_t)(0x0111u + (sc - 0x3A)); /* F1..F12 */

    /* Keypad */
    if (sc >= 0x59 && sc <= 0x61) return (uint16_t)('1' + (sc - 0x59));
    if (sc == 0x62) return '0';
    if (sc == 0x54) return '/';
    if (sc == 0x55) return '*';
    if (sc == 0x56) return '-';
    if (sc == 0x57) return '+';
    if (sc == 0x63) return '.';

    if (lay == HID_LAYOUT_ES) {
        if (altgr) {
            switch (sc) {
            case 0x1E: return '|';
            case 0x1F: return '@';
            case 0x20: return '#';
            case 0x21: return '~';
            case 0x2F: return '[';
            case 0x30: return ']';
            case 0x34: return '{';
            case 0x32: return '}';
            case 0x35: return '\\';
            default: break;
            }
        }
        static const char ES_LO[10] = { '1','2','3','4','5','6','7','8','9','0' };
        static const char ES_HI[10] = { '!','"',' ','$','%','&','/','(',')','=' };
        if (sc >= 0x1E && sc <= 0x27) {
            char ch = shift ? ES_HI[sc - 0x1E] : ES_LO[sc - 0x1E];
            return (ch == ' ') ? 0 : (uint16_t)ch;
        }
        switch (sc) {
        case 0x2D: return shift ? '?' : '\'';
        case 0x2F: return shift ? '^' : '`';
        case 0x30: return shift ? '*' : '+';
        case 0x36: return shift ? ';' : ',';
        case 0x37: return shift ? ':' : '.';
        case 0x38: return shift ? '_' : '-';
        case 0x64: return shift ? '>' : '<';
        default:   return 0;
        }
    } else {
        static const char EN_LO[10] = { '1','2','3','4','5','6','7','8','9','0' };
        static const char EN_HI[10] = { '!','@','#','$','%','^','&','*','(',')' };
        if (sc >= 0x1E && sc <= 0x27) {
            return (uint16_t)(shift ? EN_HI[sc - 0x1E] : EN_LO[sc - 0x1E]);
        }
        switch (sc) {
        case 0x2D: return shift ? '_' : '-';
        case 0x2E: return shift ? '+' : '=';
        case 0x2F: return shift ? '{' : '[';
        case 0x30: return shift ? '}' : ']';
        case 0x31: case 0x32: return shift ? '|' : '\\';
        case 0x33: return shift ? ':' : ';';
        case 0x34: return shift ? '"' : '\'';
        case 0x35: return shift ? '~' : '`';
        case 0x36: return shift ? '<' : ',';
        case 0x37: return shift ? '>' : '.';
        case 0x38: return shift ? '?' : '/';
        default:   return 0;
        }
    }
}

/* ---- Mapa genérico de campos de ratón extraído del HID Report Descriptor ---- */
typedef struct {
    bool     valid;
    uint8_t  report_id; /* 0 = sin Report ID */
    uint16_t btn_bit;
    uint8_t  btn_bits;
    uint16_t x_bit;
    uint8_t  x_bits;
    uint16_t y_bit;
    uint8_t  y_bits;
    uint16_t w_bit;
    uint8_t  w_bits;
} mouse_map_t;

static mouse_map_t s_mmap = {
    .valid = false, .report_id = 0,
    .btn_bit = 0,  .btn_bits = 8,
    .x_bit   = 8,  .x_bits   = 8,
    .y_bit   = 16, .y_bits   = 8,
    .w_bit   = 24, .w_bits   = 8,
};

static int32_t read_bits_signed(const uint8_t *buf, size_t len, uint16_t bit_off, uint8_t nbits)
{
    if (nbits == 0 || nbits > 32) return 0;
    if ((size_t)(bit_off + nbits + 7u) / 8u > len) return 0;
    uint32_t v = 0;
    for (uint8_t i = 0; i < nbits; i++) {
        uint16_t b = bit_off + i;
        if (buf[b >> 3] & (1u << (b & 7u))) v |= (1u << i);
    }
    if (nbits < 32 && (v & (1u << (nbits - 1u)))) {
        v |= (~0u << nbits); /* extensión de signo (8, 12, 16 bits...) */
    }
    return (int32_t)v;
}

static uint32_t read_bits_unsigned(const uint8_t *buf, size_t len, uint16_t bit_off, uint8_t nbits)
{
    if (nbits == 0 || nbits > 32) return 0;
    if ((size_t)(bit_off + nbits + 7u) / 8u > len) return 0;
    uint32_t v = 0;
    for (uint8_t i = 0; i < nbits; i++) {
        uint16_t b = bit_off + i;
        if (buf[b >> 3] & (1u << (b & 7u))) v |= (1u << i);
    }
    return v;
}

/* Parser ligero de HID Report Descriptor para encontrar Buttons, X, Y y Wheel en cualquier ratón */
static bool parse_mouse_report_desc(const uint8_t *d, size_t len, mouse_map_t *out)
{
    mouse_map_t m;
    memset(&m, 0, sizeof(m));

    uint16_t usage_page = 0;
    uint16_t usages[16];
    int      n_usages = 0;
    uint16_t umin = 0, umax = 0;
    uint16_t rep_size = 0, rep_count = 0;
    uint8_t  cur_id = 0;
    uint16_t bit_pos_by_id[32];
    memset(bit_pos_by_id, 0, sizeof(bit_pos_by_id));

    bool found_x = false, found_y = false;

    for (size_t i = 0; i < len; ) {
        uint8_t b = d[i++];
        if (b == 0xFE) { /* long item */
            if (i + 1 >= len) break;
            uint8_t dsz = d[i];
            i += 2 + dsz;
            continue;
        }
        uint8_t sz = b & 0x03u;
        if (sz == 3) sz = 4;
        uint8_t type = (b >> 2) & 0x03u;
        uint8_t tag  = (b >> 4) & 0x0Fu;
        if (i + sz > len) break;
        uint32_t val = 0;
        for (uint8_t k = 0; k < sz; k++) val |= ((uint32_t)d[i + k] << (8u * k));
        i += sz;

        if (type == 1) { /* Global */
            if (tag == 0) usage_page = (uint16_t)val;
            else if (tag == 7) rep_size = (uint16_t)val;
            else if (tag == 8) cur_id = (uint8_t)val;
            else if (tag == 9) rep_count = (uint16_t)val;
        } else if (type == 2) { /* Local */
            if (tag == 0 && n_usages < 16) usages[n_usages++] = (uint16_t)val;
            else if (tag == 1) umin = (uint16_t)val;
            else if (tag == 2) umax = (uint16_t)val;
        } else if (type == 0) { /* Main */
            if (tag == 8) { /* Input */
                uint8_t slot = (cur_id < 32) ? cur_id : 0;
                uint16_t bp = bit_pos_by_id[slot];
                bool is_const = (val & 0x01u) != 0;
                if (!is_const) {
                    if (usage_page == 0x09 && m.btn_bits == 0) { /* Button page */
                        m.report_id = cur_id;
                        m.btn_bit   = bp;
                        m.btn_bits  = (uint8_t)(rep_size * rep_count > 16 ? 16 : rep_size * rep_count);
                    } else if (usage_page == 0x01) { /* Generic Desktop: X=0x30, Y=0x31, Wheel=0x38 */
                        for (uint16_t c = 0; c < rep_count; c++) {
                            uint16_t u = (c < (uint16_t)n_usages) ? usages[c] : (umin ? (uint16_t)(umin + c) : 0);
                            uint16_t fbit = (uint16_t)(bp + c * rep_size);
                            if (u == 0x30 && !found_x) {
                                m.report_id = cur_id; m.x_bit = fbit; m.x_bits = (uint8_t)rep_size; found_x = true;
                            } else if (u == 0x31 && !found_y) {
                                m.report_id = cur_id; m.y_bit = fbit; m.y_bits = (uint8_t)rep_size; found_y = true;
                            } else if (u == 0x38 && m.w_bits == 0) {
                                m.w_bit = fbit; m.w_bits = (uint8_t)rep_size;
                            }
                        }
                    }
                }
                bit_pos_by_id[slot] = (uint16_t)(bp + rep_size * rep_count);
            }
            n_usages = 0; umin = umax = 0;
        }
    }

    if (found_x && found_y) {
        m.valid = true;
        *out = m;
        return true;
    }
    return false;
}

/* ---- Procesadores de reportes ---- */
static void handle_mouse_report(const uint8_t *data, size_t len)
{
    if (len < 3) return;
    if (s_st.debug) {
        char hx[64];
        int p = snprintf(hx, sizeof(hx), "[HID MOUSE] len=%u: ", (unsigned)len);
        for (size_t i = 0; i < len && i < 10; i++) p += snprintf(hx + p, sizeof(hx) - (size_t)p, "%02X ", data[i]);
        link_out_printf("%s\n", hx);
    }

    const uint8_t *rep = data;
    size_t rlen = len;
    if (s_mmap.valid && s_mmap.report_id != 0) {
        if (data[0] != s_mmap.report_id) return; /* otro Report ID (ej. teclas multimedia) */
        rep  = data + 1;
        rlen = len - 1;
    }

    uint8_t btns = 0;
    int32_t dx = 0, dy = 0, wh = 0;
    if (s_mmap.valid) {
        btns = (uint8_t)(read_bits_unsigned(rep, rlen, s_mmap.btn_bit, s_mmap.btn_bits) & 0x03u);
        dx   = read_bits_signed(rep, rlen, s_mmap.x_bit, s_mmap.x_bits);
        dy   = read_bits_signed(rep, rlen, s_mmap.y_bit, s_mmap.y_bits);
        if (s_mmap.w_bits) wh = read_bits_signed(rep, rlen, s_mmap.w_bit, s_mmap.w_bits);
    } else {
        btns = (uint8_t)(data[0] & 0x03u);
        dx   = (int8_t)data[1];
        dy   = (int8_t)data[2];
        wh   = (len >= 4) ? (int8_t)data[3] : 0;
    }
    int mult = (s_st.mouse_sens >= 1 && s_st.mouse_sens <= 4) ? (int)s_st.mouse_sens : 1;

    portENTER_CRITICAL(&s_spin);
    int nx = (int)s_mx + (int)dx * mult;
    int ny = (int)s_my + (int)dy * mult;
    if (nx < 0) nx = 0; else if (nx > 479) nx = 479;
    if (ny < 0) ny = 0; else if (ny > 271) ny = 271;

    bool btn_changed = (btns != s_mbtns);
    bool moved       = (nx != s_mx || ny != s_my);
    s_mx = (int16_t)nx;
    s_my = (int16_t)ny;
    s_mbtns = btns;
    if (wh != 0) {
        int nw = (int)s_mwheel + (int)wh;
        if (nw > 127) nw = 127; else if (nw < -127) nw = -127;
        s_mwheel = (int16_t)nw;
    }
    if (btn_changed || wh != 0) {
        s_mouse_urgent = true;
        s_mouse_dirty = true;
    } else if (moved) {
        s_mouse_dirty = true;
    }
    s_st.mouse_x = s_mx;
    s_st.mouse_y = s_my;
    s_st.mouse_btns = s_mbtns;
    portEXIT_CRITICAL(&s_spin);
}

static void handle_kbd_report(const uint8_t *data, size_t len)
{
    if (len < 8) return;
    uint8_t mod = data[0];
    const uint8_t *now = data + 2;

    if (s_st.debug) {
        link_out_printf("[HID KBD] mod=%02X keys=%02X %02X %02X %02X %02X %02X\n",
                        mod, now[0], now[1], now[2], now[3], now[4], now[5]);
    }

    for (int i = 0; i < s_keys_down_n; ) {
        bool still = false;
        for (int j = 0; j < 6; j++) {
            if (now[j] == s_keys_down[i].scancode) { still = true; break; }
        }
        if (!still) {
            kbd_evt_t ev = { .code = s_keys_down[i].lb_code, .down = false };
            if (s_kbd_q) xQueueSend(s_kbd_q, &ev, 0);
            s_keys_down[i] = s_keys_down[s_keys_down_n - 1];
            s_keys_down_n--;
        } else {
            i++;
        }
    }

    for (int j = 0; j < 6; j++) {
        uint8_t sc = now[j];
        if (sc <= 3) continue;
        bool already = false;
        for (int i = 0; i < s_keys_down_n; i++) {
            if (s_keys_down[i].scancode == sc) { already = true; break; }
        }
        if (already) continue;
        uint16_t code = scancode_to_lb(sc, mod, s_st.layout);
        if (code == 0) continue;
        if (s_keys_down_n < 6) {
            s_keys_down[s_keys_down_n].scancode = sc;
            s_keys_down[s_keys_down_n].lb_code  = code;
            s_keys_down_n++;
        }
        kbd_evt_t ev = { .code = code, .down = true };
        if (s_kbd_q) xQueueSend(s_kbd_q, &ev, 0);
    }
}

static int8_t u8_axis_to_s8(uint8_t v)
{
    int x = (int)v - 128;
    if (x < -127) x = -127;
    if (x > 127)  x = 127;
    if (x > -10 && x < 10) x = 0;
    return (int8_t)x;
}

static void handle_gamepad_report(int slot, const uint8_t *data, size_t len)
{
    if (slot < 0 || slot > 1 || len < 4) return;
    if (s_st.debug) {
        char h[96];
        int p = snprintf(h, sizeof(h), "[HID PAD%d] len=%u: ", slot + 1, (unsigned)len);
        for (size_t i = 0; i < len && i < 12; i++) p += snprintf(h + p, sizeof(h) - (size_t)p, "%02X ", data[i]);
        link_out_printf("%s\n", h);
    }

    int8_t lx = u8_axis_to_s8(data[0]);
    int8_t ly = u8_axis_to_s8(data[1]);
    uint16_t btns = 0;
    if (len >= 7) {
        uint8_t hat = data[5] & 0x0Fu;
        if (hat == 0 || hat == 1 || hat == 7) btns |= 0x0001u;
        if (hat == 3 || hat == 4 || hat == 5) btns |= 0x0002u;
        if (hat == 5 || hat == 6 || hat == 7) btns |= 0x0004u;
        if (hat == 1 || hat == 2 || hat == 3) btns |= 0x0008u;
        uint8_t b5 = data[5] >> 4;
        if (b5 & 0x01) btns |= 0x0020u;
        if (b5 & 0x02) btns |= 0x0010u;
        if (b5 & 0x04) btns |= 0x0040u;
        if (b5 & 0x08) btns |= 0x0080u;
        uint8_t b6 = data[6];
        if (b6 & 0x01) btns |= 0x0400u;
        if (b6 & 0x02) btns |= 0x0800u;
        if (b6 & 0x10) btns |= 0x2000u;
        if (b6 & 0x20) btns |= 0x1000u;
    }

    portENTER_CRITICAL(&s_spin);
    if (s_pads[slot].buttons != btns || s_pads[slot].lx != lx || s_pads[slot].ly != ly) {
        s_pads[slot].buttons = btns;
        s_pads[slot].lx = lx;
        s_pads[slot].ly = ly;
        s_pads[slot].dirty = true;
    }
    portEXIT_CRITICAL(&s_spin);
}

/* ---- Callbacks ISR de CherryUSB HID ---- */
static void hid_urb_cb(void *arg, int nbytes)
{
    struct usbh_hid *cls = (struct usbh_hid *)arg;
    hid_ctx_t *ctx = cls ? (hid_ctx_t *)cls->user_data : NULL;
    if (!ctx) return;

    BaseType_t woken = pdFALSE;
    if (nbytes > 0 && s_raw_q) {
        hid_raw_msg_t msg;
        msg.role = ctx->role;
        msg.len  = (nbytes > (int)sizeof(msg.data)) ? (uint16_t)sizeof(msg.data) : (uint16_t)nbytes;
        memcpy(msg.data, ctx->buffer, msg.len);
        xQueueSendFromISR(s_raw_q, &msg, &woken);
    }
    ctx->is_active = false;
    if (woken == pdTRUE) portYIELD_FROM_ISR();
}

static void hid_poll_timer_cb(void *arg)
{
    struct usbh_hid *cls = (struct usbh_hid *)arg;
    hid_ctx_t *ctx = cls ? (hid_ctx_t *)cls->user_data : NULL;
    if (!ctx || ctx->is_active) return;

    usbh_int_urb_fill(&cls->intin_urb, cls->hport, cls->intin, ctx->buffer,
                      cls->intin->wMaxPacketSize, 0, hid_urb_cb, cls);
    ctx->is_active = true;
    int ret = usbh_submit_urb(&cls->intin_urb);
    if (ret != 0) {
        ctx->is_active = false;
        if (ret == -USB_ERR_NOTCONN) {
            esp_timer_stop(ctx->timer);
        }
    }
}

void usbh_hid_run(struct usbh_hid *cls)
{
    if (!cls || !cls->intin) return;
    uint8_t sub   = cls->hport->config.intf[cls->intf].altsetting[0].intf_desc.bInterfaceSubClass;
    uint8_t proto = cls->hport->config.intf[cls->intf].altsetting[0].intf_desc.bInterfaceProtocol;

    int role = 0;
    const char *rname = "UNKNOWN";
    if (proto == HID_PROTOCOL_MOUSE && !s_mouse_cls) {
        role = 1; rname = "MOUSE";
    } else if (proto == HID_PROTOCOL_KEYBOARD && !s_kbd_cls) {
        role = 2; rname = "KEYBOARD";
    } else if (proto == HID_PROTOCOL_NONE) {
        if (!s_pads[0].cls) { role = 10; rname = "GAMEPAD P1"; }
        else if (!s_pads[1].cls) { role = 11; rname = "GAMEPAD P2"; }
    }
    if (role == 0) return;

    if (role == 1) {
        /* Leer HID Report Descriptor para soportar ratones de 8, 12 o 16 bits con/sin Report ID y rueda */
        s_mmap.valid = false;
        uint16_t rsz = cls->report_size;
        if (rsz > 0 && rsz <= 512) {
            uint8_t *rdesc = heap_caps_aligned_alloc(CONFIG_USB_ALIGN_SIZE, rsz, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
            if (rdesc) {
                if (usbh_hid_get_report_descriptor(cls, rdesc, rsz) >= 0) {
                    if (parse_mouse_report_desc(rdesc, rsz, &s_mmap)) {
                        (void)usbh_hid_set_protocol(cls, HID_PROTOCOL_REPORT);
                        ESP_LOGI(TAG, "Raton Report map: id=%u btn@%u(%ub) X@%u(%ub) Y@%u(%ub) W@%u(%ub)",
                                 s_mmap.report_id, s_mmap.btn_bit, s_mmap.btn_bits,
                                 s_mmap.x_bit, s_mmap.x_bits, s_mmap.y_bit, s_mmap.y_bits,
                                 s_mmap.w_bit, s_mmap.w_bits);
                    }
                }
                heap_caps_free(rdesc);
            }
        }
        if (!s_mmap.valid && sub == HID_SUBCLASS_BOOTIF) {
            (void)usbh_hid_set_protocol(cls, HID_PROTOCOL_BOOT);
            ESP_LOGI(TAG, "Raton en modo BOOT 8-bit por defecto");
        }
    } else if (role == 2 && sub == HID_SUBCLASS_BOOTIF) {
        (void)usbh_hid_set_protocol(cls, HID_PROTOCOL_BOOT);
    }

    hid_ctx_t *ctx = heap_caps_calloc(1, sizeof(hid_ctx_t), MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL);
    if (!ctx) return;
    ctx->role   = role;
    ctx->buffer = heap_caps_aligned_alloc(CONFIG_USB_ALIGN_SIZE, cls->intin->wMaxPacketSize,
                                          MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!ctx->buffer) { heap_caps_free(ctx); return; }

    esp_timer_create_args_t tcfg = {
        .callback              = hid_poll_timer_cb,
        .arg                   = cls,
        .dispatch_method       = ESP_TIMER_TASK,
        .name                  = "hid_poll",
        .skip_unhandled_events = true,
    };
    if (esp_timer_create(&tcfg, &ctx->timer) != ESP_OK) {
        heap_caps_free(ctx->buffer);
        heap_caps_free(ctx);
        return;
    }

    cls->user_data = ctx;
    if (role == 1) { s_mouse_cls = cls; s_st.mouse_connected = true; }
    else if (role == 2) { s_kbd_cls = cls; s_st.kbd_connected = true; }
    else if (role == 10 || role == 11) {
        int s = role - 10;
        s_pads[s].cls = cls;
        s_st.pad_connected[s] = true;
    }

    uint64_t interval_us = USBH_GET_URB_INTERVAL(cls->intin->bInterval, cls->hport->speed);
    if (interval_us < 8000ULL) interval_us = 8000ULL; /* >= 8 ms para no saturar el bus */
    esp_timer_start_periodic(ctx->timer, interval_us);

    ESP_LOGI(TAG, "CherryUSB HID %s listo (VID:PID=%04X:%04X intf=%u proto=%u int=%" PRIu64 "us)",
             rname, cls->hport->device_desc.idVendor, cls->hport->device_desc.idProduct,
             cls->intf, proto, interval_us);
}

void usbh_hid_stop(struct usbh_hid *cls)
{
    if (!cls || !cls->user_data) return;
    hid_ctx_t *ctx = (hid_ctx_t *)cls->user_data;
    int role = ctx->role;

    esp_timer_stop(ctx->timer);
    esp_timer_delete(ctx->timer);
    cls->user_data = NULL;
    heap_caps_free(ctx->buffer);
    heap_caps_free(ctx);

    if (role == 1 && s_mouse_cls == cls) {
        s_mouse_cls = NULL;
        s_st.mouse_connected = false;
        portENTER_CRITICAL(&s_spin);
        if (s_mbtns != 0) { s_mbtns = 0; s_mouse_urgent = true; s_mouse_dirty = true; }
        portEXIT_CRITICAL(&s_spin);
    } else if (role == 2 && s_kbd_cls == cls) {
        s_kbd_cls = NULL;
        s_st.kbd_connected = false;
        for (int i = 0; i < s_keys_down_n; i++) {
            kbd_evt_t ev = { .code = s_keys_down[i].lb_code, .down = false };
            if (s_kbd_q) xQueueSend(s_kbd_q, &ev, 0);
        }
        s_keys_down_n = 0;
    } else if (role == 10 || role == 11) {
        int s = role - 10;
        if (s_pads[s].cls == cls) {
            s_pads[s].cls = NULL;
            s_st.pad_connected[s] = false;
            portENTER_CRITICAL(&s_spin);
            s_pads[s].buttons = 0;
            s_pads[s].lx = s_pads[s].ly = s_pads[s].rx = s_pads[s].ry = 0;
            s_pads[s].dirty = true;
            portEXIT_CRITICAL(&s_spin);
        }
    }
    ESP_LOGW(TAG, "CherryUSB HID desconectado (rol=%d)", role);
}

/* Tarea de decodificación de reportes crudos */
static void hid_decode_task(void *arg)
{
    (void)arg;
    hid_raw_msg_t msg;
    while (1) {
        if (xQueueReceive(s_raw_q, &msg, portMAX_DELAY) != pdTRUE) continue;
        if (msg.role == 1) handle_mouse_report(msg.data, msg.len);
        else if (msg.role == 2) handle_kbd_report(msg.data, msg.len);
        else if (msg.role == 10 || msg.role == 11) handle_gamepad_report(msg.role - 10, msg.data, msg.len);
    }
}

/* Tarea de envío 1-a-1 por LINCE-BUS */
static void hid_dispatch_task(void *arg)
{
    (void)arg;
    uint32_t last_mouse_ms = 0;
    uint32_t last_keepalive_ms = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10));
        if (!s_st.enabled) continue;

        link_config_t cfg;
        link_get_config(&cfg);
        if (cfg.port == LINK_PORT_USB) {
            link_usb_status_t ust;
            link_get_usb_status(&ust);
            if (!ust.vcp_connected) continue;
        }

        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
        uint8_t resp[LB_MAX_DATOS];
        int rlen = 0;

        /* 1. Ratón (0x11) */
        bool send_m = false;
        int16_t mx = 0, my = 0, mw = 0;
        uint8_t mb = 0;
        portENTER_CRITICAL(&s_spin);
        if (s_mouse_dirty && (s_mouse_urgent || (now - last_mouse_ms) >= 25u)) {
            send_m = true;
            mx = s_mx; my = s_my; mb = s_mbtns; mw = s_mwheel;
            s_mwheel = 0;
            s_mouse_dirty = false;
            s_mouse_urgent = false;
        }
        portEXIT_CRITICAL(&s_spin);

        if (send_m && link_bus_lock(50)) {
            uint8_t pl[6];
            int8_t w8 = (mw > 127) ? 127 : (mw < -127 ? -127 : (int8_t)mw);
            lb_build_mouse_payload(pl, (uint16_t)mx, (uint16_t)my, mb, w8);
            int rc = lb_request(link_bus_client(), LB_ORD_MOUSE, pl, 6, resp, &rlen, false);
            link_bus_unlock();
            last_mouse_ms = now;
            if (rc == LB_RES_OK) { s_st.tx_mouse++; last_keepalive_ms = now; }
            else s_st.tx_errors++;
        }

        /* 2. Teclado (0x10) */
        kbd_evt_t kev;
        while (xQueueReceive(s_kbd_q, &kev, 0) == pdTRUE) {
            if (link_bus_lock(100)) {
                lb_client_t *c = link_bus_client();
                if (!c->connected || c->last_ping.en_pantalla) {
                    uint8_t pl[4];
                    lb_build_key_payload(pl, kev.code, 0, kev.down);
                    int rc = lb_request(c, LB_ORD_KEY, pl, 4, resp, &rlen, false);
                    if (rc == LB_RES_OK) { s_st.tx_key++; last_keepalive_ms = now; }
                    else s_st.tx_errors++;
                }
                link_bus_unlock();
            }
        }

        /* 3. Gamepads P1 y P2 (0x12) */
        for (int s = 0; s < 2; s++) {
            bool send_p = false;
            uint16_t pb = 0;
            int8_t lx = 0, ly = 0, rx = 0, ry = 0;
            portENTER_CRITICAL(&s_spin);
            bool active = (s_pads[s].buttons != 0 || s_pads[s].lx != 0 || s_pads[s].ly != 0);
            if (s_pads[s].dirty || (s_st.pad_connected[s] && active && (now - s_pads[s].last_tx_ms) >= 450u)) {
                send_p = true;
                pb = s_pads[s].buttons;
                lx = s_pads[s].lx; ly = s_pads[s].ly;
                rx = s_pads[s].rx; ry = s_pads[s].ry;
                s_pads[s].dirty = false;
                s_pads[s].last_tx_ms = now;
            }
            portEXIT_CRITICAL(&s_spin);

            if (send_p && link_bus_lock(50)) {
                uint8_t pl[7];
                lb_build_pad_payload(pl, (uint8_t)s, pb, lx, ly, rx, ry);
                int rc = lb_request(link_bus_client(), LB_ORD_PAD, pl, 7, resp, &rlen, false);
                link_bus_unlock();
                if (rc == LB_RES_OK) { s_st.tx_pad++; last_keepalive_ms = now; }
                else s_st.tx_errors++;
            }
        }

        /* 4. Trampa 1: mantener viva tecla/botón pulsado con PING cada 500 ms */
        bool any_held = (s_keys_down_n > 0) || (s_mbtns != 0);
        if (any_held && (now - last_keepalive_ms) >= 480u) {
            if (link_bus_lock(50)) {
                lb_ping_t p;
                if (lb_ping(link_bus_client(), &p) == LB_RES_OK) s_st.tx_keepalive++;
                link_bus_unlock();
                last_keepalive_ms = now;
            }
        }
    }
}

esp_err_t link_hid_init(void)
{
    s_raw_q = xQueueCreate(32, sizeof(hid_raw_msg_t));
    s_kbd_q = xQueueCreate(32, sizeof(kbd_evt_t));
    if (!s_raw_q || !s_kbd_q) return ESP_ERR_NO_MEM;

    xTaskCreatePinnedToCore(hid_decode_task, "hid_dec", 4096, NULL, 15, NULL, 1);
    xTaskCreatePinnedToCore(hid_dispatch_task, "hid_tx", 4096, NULL, 14, NULL, 1);
    ESP_LOGI(TAG, "CherryUSB HID tareas listas (Raton + Teclado ES/EN + 2 Gamepads)");
    return ESP_OK;
}

void link_hid_get_status(link_hid_status_t *out) { if (out) *out = s_st; }
void link_hid_set_enabled(bool en)               { s_st.enabled = en; }
void link_hid_set_debug(bool dbg)                { s_st.debug = dbg; }
void link_hid_set_sens(uint8_t sens)             { if (sens >= 1 && sens <= 4) s_st.mouse_sens = sens; }
void link_hid_set_layout(hid_layout_t lay)       { s_st.layout = lay; }
