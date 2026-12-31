# Guía LINCE-BUS CFG (`0x60..0x66`) — App Gestor ESP32 / LINCE-Web en la IC-7300

Contrato binario **ya implementado y activo** en el firmware del ESP32-S3 (`esp32-link/main/link_wifi.c` y `link_net.c`). Permite crear una app táctil nativa en LINCE-7300 (`ESP32 / LINCE-WEB`) para ver IPs, escanear y configurar redes WiFi con el teclado en pantalla de la emisora, cambiar el modo de red del ESP32 y gestionar HID sin usar un PC.

## Protocolo
Tramas `LINCE-BUS v1` iniciadas por la radio (`0x94 -> 0xE8`, comando `0x7F`, escape `0xFB`, CRC-8/SMBUS). El ESP32-S3 responde inmediatamente (`0xE8 -> 0x94`) con el mismo `ord` y `seq`.

| Orden | Nombre | Petición Radio (`0x94 -> 0xE8`) | Respuesta ESP32 (`0xE8 -> 0x94`) |
|---|---|---|---|
| `0x60` | `CFG_SUMMARY` | `[]` (0 B) | `[st, wifi_mode, flags, rssi_i8, saved_n, wifi_ip(4B), eth_ip(4B), ap_ip(4B), hid_sens, hid_lay]` (19 B) |
| `0x61` | `CFG_SCAN_GO` | `[]` (0 B) | `[st, num_aps(0..16)]` (bloquea ~1,5 s mientras escanea WiFi) |
| `0x62` | `CFG_SCAN_GET` | `[idx]` (1 B) | `[st (OK/EOF), rssi_i8, ch, auth(0=abierta,1=WPA), ssid_ascii(1..32B)]` |
| `0x63` | `CFG_SAVED_GET` | `[idx]` (1 B) | `[st (OK/EOF), total_saved, ssid_ascii(1..32B)]` |
| `0x64` | `CFG_WIFI_SAVE` | `[ssid_len, ssid..., pass...]` | `[st (OK/ERR/BAD)]` — guarda en NVS (hasta 6 redes) y conecta |
| `0x65` | `CFG_WIFI_DEL` | `[idx]` (1 B) | `[st (OK/ERR)]` — borra red guardada |
| `0x66` | `CFG_SET_OPT` | `[opt_id, val...]` | `[st (OK/ERR)]` |

### Detalles de `CFG_SUMMARY (0x60)`
- `wifi_mode`: `0=OFF`, `1=STA` (con fallback AP automático), `2=AP` (`LINCE-7300-AP`), `3=AP+STA`.
- `flags`:
  - Bit 0 (`0x01`): WiFi STA conectado
  - Bit 1 (`0x02`): WiFi AP activo (`192.168.4.1`)
  - Bit 2 (`0x04`): Ethernet USB con enlace UP
  - Bit 3 (`0x08`): Salida real a Internet OK
  - Bit 4 (`0x10`): Audio USB `PCM2901` RX activo
  - Bit 5 (`0x20`): Puente HID activo
- `wifi_ip`, `eth_ip`, `ap_ip`: 4 bytes IPv4 en orden de red (`0.0.0.0` si inactiva).

### Opciones de `CFG_SET_OPT (0x66)`
- `opt_id = 0`: Cambiar `wifi_mode` (`val[0] = 0..3`).
- `opt_id = 1`: Cambiar clave WPA2 del AP `LINCE-7300-AP` (`val = ascii >= 8 chars`, defecto `12345678`).
- `opt_id = 2`: HID activo (`0/1`).
- `opt_id = 3`: Sensibilidad ratón HID (`1..4`).
- `opt_id = 4`: Distribución teclado HID (`0=ES`, `1=EN`).
- `opt_id = 5`: Cambiar contraseña de acceso a LINCE Web (`val = ascii >= 4 chars`).
- `opt_id = 6`: Reiniciar el ESP32-S3 (`esp_restart()`).

## Pantalla recomendada para la app en LINCE-7300 (`480×272`)
1. **Cabecera de estado:** IP WiFi, IP Ethernet, IP AP (`192.168.4.1`), RSSI, iconos `INET` / `ETH` / `AUDIO` / `HID`.
2. **Pestaña / Vista WiFi:** botón `ESCANEAR` (`0x61` + `0x62`), lista táctil de redes con barra de señal; al tocar una red se abre el teclado táctil de LINCE para introducir la clave y guardar (`0x64`); lista de redes guardadas (`0x63`) con botón `BORRAR` (`0x65`).
3. **Pestaña / Vista Ajustes ESP32:** selector de modo (`AP+STA` / `STA` / `AP` / `OFF`), cambiar clave del AP, cambiar clave Web, ajustes HID (`ON/OFF`, sensibilidad `1×..4×`, `ES/EN`) y botón `REINICIAR ESP32`.
