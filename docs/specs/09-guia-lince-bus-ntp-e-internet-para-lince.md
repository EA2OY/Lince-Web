# Guía LINCE-BUS: Sincronización de Hora NTP y Puente de Internet ESP32-S3 (`0x50..0x56`)

Documento de contrato binario **ya implementado y activo** en el firmware del ESP32-S3 (`esp32-link/main/link_net.c` y `link_web.c`). El agente de firmware de LINCE-7300 debe implementar únicamente el lado de la IC-7300 siguiendo exactamente este formato.

---

## Parte A — Sincronización de Hora Sub-Segundo por `SITIO (0x32)`

Hoy `SITIO (0x32)` recibe 16 octetos: `[0..9]` reservados (hoy ignorados) + `[10..15]` locator Maidenhead de 6 caracteres.

### Extensión 100 % retrocompatible en `sdk/src/bus.c`:
- Añadir ajuste configurable en LINCE-BUS (desactivado o activable por el usuario: *"Sincronizar hora desde ESP32"*).
- Cuando llegue `SITIO (0x32)` con longitud `>= 16`:
  - Si los 10 octetos `d[0..9]` son todos `0x00`: comportamiento actual intacto (solo actualizar locator).
  - Si `d[0..7]` no son todos `0x00`:
    - `uint64_t epoch_ms_utc` = `d[0..7]` (little-endian, milisegundos desde `1970-01-01 00:00:00 UTC`).
    - `int16_t tz_offset_min` = `d[8..9]` (little-endian, minutos de desplazamiento local, `0` = UTC).
    - Validar rango: `epoch_ms_utc` entre `1735689600000ULL` (2025-01-01) y `2524608000000ULL` (2050-01-01).
    - Aplicar ajuste preciso de desfase (`ms`) al reloj interno de las apps digitales (`FT8 / FT4 / FT2 / LQ8-4-2-16 / JS8 / WSPR / LOGBOOK / RELOJ`) y, si procede, sincronizar el RTC interno sin romper la deriva automática cuando el ESP32 no esté conectado.
- **Además:** el ESP32-S3 ya sincroniza también el reloj hardware de la IC-7300 por CI-V `1A 05 00 94/95` con precisión al `:00`. `SITIO 0x32` añade precisión **sub-segundo (±10 ms)** inmediata en cualquier instante.

---

## Parte B — Puente de Internet `LINCE-BUS NET` (`0x50..0x56`)

El ESP32-S3 escucha de forma pasiva todas las tramas `LINCE-BUS v1` iniciadas por la radio (`0x94 -> 0xE8`, comando `0x7F`, escape `0xFB`, CRC-8/SMBUS idéntico al punto 4 de la guía `08`) con código de orden en el rango **`0x50..0x56`**, y responde inmediatamente (`0xE8 -> 0x94`) con el mismo `ord` y `seq`.

**Comprobación automática de salida real a Internet:** el ESP32-S3 comprueba periódicamente conectividad real (WiFi + salida TCP `1.1.1.1:53`). Si no hay WiFi o la red no tiene salida a Internet, responde inmediatamente `LB_ST_NOENT (0x01)` para que las apps de LINCE muestren *"Sin conexión a Internet"* sin bloquearse.

### Tabla de órdenes `0x50..0x56`

| Orden | Nombre | Petición Radio (`0x94 -> 0xE8`) | Respuesta ESP32 (`0xE8 -> 0x94`) |
|---|---|---|---|
| `0x50` | `NET_STATUS` | `[]` (0 B) | `[st, flags, rssi_i8, ip4[4], ntp_ok, epoch_s_u64_LE(8B), tz_i16_LE(2B)]` (18 B) |
| `0x51` | `NET_HTTP_REQ` | `[req_id, method, flags, chunk_idx, url_ascii...]` | `[st (OK / WAIT 0x80 / NOENT), req_id]` |
| `0x52` | `NET_HTTP_READ` | `[req_id, offset_u32_LE(4B), max_len(1..56)]` | `[st (OK / WAIT / EOF / ERR), http_status_u16_LE(2B), total_len_u32_LE(4B), data(0..56B)]` |
| `0x53` | `NET_TCP_OPEN` | `[sock_id(0..1), port_u16_LE(2B), host_ascii...]` | `[st (OK / ERR / NOENT), sock_id]` |
| `0x54` | `NET_TCP_SEND` | `[sock_id, payload(1..58B)]` | `[st, sent_len]` |
| `0x55` | `NET_TCP_RECV` | `[sock_id, max_len(1..56)]` | `[st (OK / EOF / ERR), avail_more_u16_LE(2B), data(0..56B)]` |
| `0x56` | `NET_TCP_CLOSE` | `[sock_id]` | `[st=OK]` |

### Detalles clave para implementar las apps en LINCE-7300
1. **`NET_STATUS (0x50)` `flags`:**
   - Bit 0 (`0x01`): WiFi conectado.
   - Bit 1 (`0x02`): **Salida real a Internet OK**.
   - Bit 2 (`0x04`): Hora NTP sincronizada (`epoch_s_u64_LE` válido).
   - Bit 3 (`0x08`): Descarga HTTP lista para leer.
   - Bit 4 (`0x10`): Al menos un socket TCP abierto.
2. **`NET_HTTP_REQ (0x51)` (HTTP y HTTPS/TLS con bundle CA en el ESP32-S3, hasta 64 KB en PSRAM):**
   - `method`: `0` = `GET` raw (JSON/APIs POTA, SOTA, Solar, DXSummit), `1` = `POST`, **`2` = `GET_READER_TEXT`** (el ESP32-S3 elimina `<script>`, `<style>` y etiquetas HTML y entrega texto limpio listo para renderizar en la pantalla `480×272` de un mini navegador web!).
   - `chunk_idx`: para URLs largas (> 54 caracteres), enviar trozos `0, 1, 2...` y marcar el último trozo con bit 7 (`chunk_idx | 0x80`). Para URLs cortas de un solo paquete, enviar `chunk_idx = 0x80`.
   - Al recibir el último trozo, el ESP32 devuelve `LB_ST_WAIT (0x80)` y descarga en segundo plano (Core 0) sin bloquear CI-V ni `0x27`. La radio consulta `NET_HTTP_READ (0x52)` cada ~100 ms hasta que deje de devolver `LB_ST_WAIT` y pase a `LB_ST_OK` (con los primeros 56 bytes) o `LB_ST_ERR`.
3. **Sockets TCP/Telnet (`0x53..0x56`):**
   - Hasta **2 sockets simultáneos** (`sock_id = 0` o `1`), cada uno con buffer RX de `4 KB` en PSRAM del ESP32-S3.
   - Ideal para apps nativas de **DX Cluster Telnet** (`dxfun.com:8000`, `ea4ure.com:7300`, `dxc.ve7cc.net:23`, `reversebeacon.net:7000`) o clientes ligeros de texto directamente en la pantalla de la IC-7300.
4. **Reglas de oro:**
   - Respetar el tope de `94 B` de cuerpo escapado (`100 B` totales por trama) y escape `0xFB`.
   - Nunca transmitir RF ni tocar `mod.dat` / `7300_143.dat`.
