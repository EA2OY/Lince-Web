/* SPDX-License-Identifier: GPL-3.0-only
 * LINCE-Link (ESP32-S3) — Transporte dual CI-V (USB Host CP2102 + UART1 REMOTE)
 * y motor de auditoría / sniffer / passthrough CI-V.
 */
#ifndef LINK_TRANSPORT_H
#define LINK_TRANSPORT_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"
#include "lincebus_client.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Pinout estándar ESP32-S3-N16R8 DevKitC-1 (evita GPIO 33..37 de Octal PSRAM) */
#define LINK_UART1_TX_GPIO    17
#define LINK_UART1_RX_GPIO    18
#define LINK_SW0_GPIO         4
#define LINK_SW1_GPIO         5
#define LINK_SW2_GPIO         6
#define LINK_BTN_RESET_GPIO   7

typedef enum {
    LINK_PORT_USB    = 0,  /* USB-OTG Host -> CP2102 interno de la IC-7300 */
    LINK_PORT_REMOTE = 1,  /* UART1 GPIO 17/18 -> Jack REMOTE 3,5 mm */
} link_port_t;

typedef enum {
    CIV_MON_OFF    = 0,
    CIV_MON_RAW    = 1,
    CIV_MON_DECODE = 2,
} civ_mon_mode_t;

typedef struct {
    link_port_t port;
    uint32_t    baud;
    uint8_t     radio_addr;
    bool        uart_tx_inv;
    uint32_t    timeout_ms;
} link_config_t;

typedef struct {
    bool        usb_host_ready;
    bool        vcp_connected;
    uint16_t    vid;
    uint16_t    pid;
    uint32_t    vcp_baud;
    uint32_t    tx_bytes;
    uint32_t    rx_bytes;
    uint32_t    rx_drops;
    uint32_t    connect_count;
    uint32_t    disconnect_count;    uint32_t    relanza;
} link_usb_status_t;

esp_err_t link_transport_init(void);

/* Acceso protegido al cliente LINCE-BUS */
bool         link_bus_lock(uint32_t timeout_ms);
void         link_bus_unlock(void);
lb_client_t *link_bus_client(void);

/* Configuración (persistida en NVS) */
void      link_get_config(link_config_t *out);
esp_err_t link_set_port(link_port_t port);
esp_err_t link_set_baud(uint32_t baud);
esp_err_t link_set_radio_addr(uint8_t addr);
esp_err_t link_set_tx_inv(bool inv);

/* Estado USB Host y enumeración de todos los dispositivos conectados */
void link_get_usb_status(link_usb_status_t *out);
void link_usb_print_devices(void);

/* Sniffer CI-V / LINCE-BUS en vivo */
void           link_set_monitor(civ_mon_mode_t mode);
civ_mon_mode_t link_get_monitor(void);
void           link_print_frame_decoded(bool is_tx, const uint8_t *frame, int len);

/* Passthrough CI-V estándar (con bloqueo de seguridad contra PTT ON 1C 00 01 / Tune TX) */
bool link_civ_is_tx_blocked(const uint8_t *frame, int len);
int  link_civ_exchange(const uint8_t *tx_frame, int tx_len,
                       uint8_t *rx_frame, int rx_cap, uint32_t timeout_ms);
int  link_civ_query_freq_hz(uint64_t *out_hz);
int  link_civ_query_mode(uint8_t *out_mode, uint8_t *out_filt);
int  link_civ_query_data_mode(uint8_t *out_data, uint8_t *out_filt);
int  link_civ_query_meter(uint8_t subcmd, uint16_t *out_val);
int  link_civ_query_level(uint8_t subcmd, uint16_t *out_val);
int  link_civ_query_ptt(uint8_t *out_tx);
int  link_civ_query_cmd1(uint8_t cmd, uint8_t *out_val);
int  link_civ_query_func(uint8_t cmd, uint8_t subcmd, uint8_t *out_val);
int  link_civ_query_rit(uint8_t *out_on, int16_t *out_hz);

/* Estado completo sincronizado de la IC-7300 (lectura rápida + caché round-robin) */
typedef struct {
    bool     ok;
    uint64_t freq_hz;
    uint8_t  mode;       /* 0=LSB,1=USB,2=AM,3=CW,4=RTTY,5=FM,7=CW-R,8=RTTY-R */
    uint8_t  filt;       /* 1..3 */
    uint8_t  data_mode;  /* 0=OFF, 1=DATA ON (LSB-D / USB-D) */
    uint8_t  vfo;        /* 0=VFO A, 1=VFO B */
    uint8_t  split;      /* 0=OFF, 1=ON */
    uint8_t  rit_on;     /* 0=OFF, 1=ON */
    int16_t  rit_hz;     /* -9999..+9999 Hz */
    uint8_t  att;        /* 0x00=OFF, 0x20=20dB */
    uint8_t  preamp;     /* 0=OFF, 1=P.AMP1, 2=P.AMP2 */
    uint8_t  agc;        /* 1=FAST, 2=MID, 3=SLOW */
    uint8_t  nb;         /* 0/1 */
    uint8_t  nr;         /* 0/1 */
    uint8_t  anf;        /* 0/1 Auto Notch */
    uint8_t  mn;         /* 0/1 Manual Notch */
    uint8_t  ip_plus;    /* 0/1 IP+ */
    uint8_t  tuner;      /* 0=OFF, 1=ON (memoria RX/bypass; 2=TUNE TX bloqueado) */
    uint8_t  ptt;        /* 0=RX, 1=TX (solo lectura) */
    uint16_t smeter;     /* 0..241 */
    uint16_t swr;        /* 0..255 */
    uint16_t po;         /* 0..255 */
    uint16_t alc;        /* 0..255 */
    uint16_t vd;         /* 0..255 */
    uint16_t af_lvl;     /* 0..255 */
    uint16_t rf_lvl;     /* 0..255 */
    uint16_t sql_lvl;    /* 0..255 */
    uint16_t nr_lvl;     /* 0..255 */
    uint16_t nb_lvl;     /* 0..255 */
    uint16_t rfpwr_lvl;  /* 0..255 */
    uint16_t comp_m;     /* medidor COMP, 0..255 */
    uint16_t id_m;       /* medidor de corriente, 0..255 */
    uint16_t pbt1, pbt2; /* 0..255, 128 = centro */
    uint8_t  bw;         /* ancho del filtro, número CI-V 1A 03 */
    uint8_t  comp, mon, vox, bkin;
    uint8_t  sql_open;   /* 1 = silenciador abierto */
    uint8_t  ovf;        /* 1 = entrada saturada */
    uint64_t other_hz;   /* el otro VFO */
    uint8_t  other_mode;
    uint64_t tx_hz;      /* frecuencia de transmisión */
} link_radio_state_t;

/* Consulta telemetría con el bus ya bloqueado (link_bus_lock) sin saturar 0x27 */
int  link_civ_poll_state_locked(link_radio_state_t *out);
void link_civ_get_cached_state(link_radio_state_t *out);
void link_lbus_get_cached(bool *out_ok, lb_ping_t *out_ping, lb_diag_t *out_diag);

typedef void (*link_rig_fast_cb_t)(const link_radio_state_t *st);
void link_civ_register_fast_cb(link_rig_fast_cb_t cb);

/* Controles CI-V seguros (solo RX/sintonía/DSP, NUNCA TX) */
int  link_civ_set_freq_hz(uint64_t hz);
int  link_civ_set_mode(uint8_t mode, uint8_t filt, int data_mode); /* data_mode: -1=no tocar, 0=OFF, 1=ON */
int  link_civ_set_cmd1(uint8_t cmd, uint8_t val);                  /* 7B: 0x07 VFO, 0x0F Split, 0x11 ATT */
int  link_civ_set_func(uint8_t cmd, uint8_t subcmd, uint8_t val);  /* 8B: 0x16 DSP, 0x1C 01 Tuner 0/1 */
int  link_civ_set_level(uint8_t subcmd, uint16_t val_0_255);       /* 9B: 0x14 Levels */
int  link_civ_set_rit(int rit_on, int set_offset, int16_t offset_hz); /* 0x21 01 + 0x21 00 */
int  link_civ_set_datetime(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t min); /* 1A 05 00 94/95 */
int  link_civ_query_datetime(uint16_t *year, uint8_t *month, uint8_t *day, uint8_t *hour, uint8_t *min);
int  link_civ_set_ptt_armed(bool on); /* Solo permite PTT ON si link_audio_is_tx_armed()==true */
bool link_civ_ptt_off_now(void);      /* sin esperar el turno del bus */
bool link_civ_ptt_off_confirm(void);  /* true = la radio ha contestado FB */
int  link_civ_send_raw(const uint8_t *frame, int len); /* Envío seguro (bloquea TX RF) */
void link_civ_set_flujo(bool on);         /* hay espectro seguido por el bus: 13 ms entre tramas y menos preguntas a la radio */
void link_civ_set_sound(bool on);         /* hay sonido por el bus: 13 ms entre tramas y casi sin preguntar a la radio */
int64_t link_civ_last_tx_us(void);        /* cuando empezo la ultima trama mandada */

#ifdef __cplusplus
}
#endif

#endif /* LINK_TRANSPORT_H */
