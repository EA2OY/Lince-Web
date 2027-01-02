<div align="center">

# LINCE-Web · ESP32-S3 para Icom IC-7300 MK1 + LINCE

**Servidor WebSDR, audio USB bidireccional, 15 modos digitales en navegador, DX Cluster multi-fuente, Libro de Guardia ADIF en SD, Ethernet USB, HID (ratón/teclado/mandos) y puente de Internet para la Icom IC-7300 MK1 sobre un ESP32-S3-N16R8.**

[![Grabar desde el navegador](https://img.shields.io/badge/Flasher%20Web-Grabar%20ESP32--S3-24b6ff?style=for-the-badge&logo=espressif&logoColor=white)](https://ea2oy.github.io/Lince-Web/)
[![LINCE 7300](https://img.shields.io/badge/Para-LINCE--7300-2ea44f?style=for-the-badge&logo=github&logoColor=white)](https://github.com/EA2OY/LINCE-7300)
[![Ko-fi](https://img.shields.io/badge/Ko--fi-Invítame%20a%20un%20café-ff5e5b?style=for-the-badge&logo=kofi&logoColor=white)](https://ko-fi.com/ea2oy)

[![Placa: ESP32-S3-N16R8](https://img.shields.io/badge/hardware-ESP32--S3--N16R8%20(16MB%2F8MB)-555)](#-requisitos-de-hardware)
[![Radio: Icom IC-7300 MK1](https://img.shields.io/badge/radio-Icom%20IC--7300%20MK1%20%2B%20LINCE-2ea44f)](#-qué-añade-lince-web-a-tu-ic-7300-mk1)
[![Licencia GPL v3](https://img.shields.io/badge/licencia-GPL%20v3-blue)](LICENSE)

[Capturas](#-capturas-de-pantalla) · [Funciones](#-qué-añade-lince-web-a-tu-ic-7300-mk1) · [Hardware](#-requisitos-de-hardware) · [Instalar](#-instalación-rápida-flasher-web) · [Configurar WiFi y Red](#-configuración-rápida-y-conexión-wifi) · [Seguridad RF](#-seguridad-rf) · [English](#-english-simplified-technical-english--asd-ste100)

</div>

---

## Lo nuevo de la 0.9.3 beta

- **Receptor RTL-SDR.** Enchúfalo al hub, junto a la radio. Se oye de 0,5 a 1766 MHz en la pestaña del receptor y en las apps de la 7300.
- **Para las apps de [LINCE 7300](https://github.com/EA2OY/LINCE-7300) 0.9.3:** SDR, el panel con tres VFO, MESHTASTIC, MESHCORE, LORA APRS y RADIO MUNDO. Necesitan esta versión.
- **Lee sin ordenador:** LoRa, APRS de 2 metros, barcos (AIS) y radiosondas. Solo recibe.
- **Radios de Internet** en MP3, por el altavoz de la 7300.
- **Los aparatos USB ya no se pierden.** Si la radio o el receptor se caen del hub, vuelven solos. La placa no se reinicia.
- **La página se abre antes** y se lee mejor: textos cortos, en español y en inglés, y más cómoda en el móvil.

Se actualiza por WiFi, desde `Placa y Memorias`. Si vienes de la 0.9.1 o anterior, hazlo por cable.

**Probado en una IC-7300 real, sin transmitir:** el receptor, su sonido por la radio, RADIO MUNDO, la página y la recepción de LoRa (nodos de MESHTASTIC). **Sin probar con señales de verdad:** APRS, barcos y radiosondas. Con señales hechas en el ordenador, aciertan.

## Lo nuevo de la 0.9.2 beta

- **La pantalla de la 7300 en el navegador:** abre `http://lince.local/panel`. Trae frecuencia, espectro, cascada, medidores, menús y dial. También va en el móvil.
- **Actualizar por WiFi:** desde la pestaña `Placa y Memorias`. Si la versión nueva no arranca bien, vuelve la anterior.
- **`http://lince.local`:** ya no hace falta saber la IP.
- **HTTPS:** el navegador lo exige para usar el micrófono. Avisará la primera vez, porque el certificado lo hace la placa.
- **Memorias de la radio:** leer, cambiar, guardar y cargar los 99 canales.
- **También:** copia de ajustes, registro de la placa, lista de aparatos USB, avisos del cluster, exportar a Cabrillo y página en inglés.

### Por qué conviene actualizar

- Al soltar el PTT con la radio ocupada, la orden se podía perder y la radio seguía transmitiendo. Ahora se repite hasta que la radio contesta.
- El audio y la consola del puerto 23 ya piden la clave.
- El bloqueo de transmisión ya no se puede saltar con varias órdenes juntas.
- Un texto del cluster o de una red WiFi ya no puede ejecutar código en la página.
- El espectro ya no pierde barridas.

### Qué cambia al actualizar

- **La primera vez, por cable,** con el Flasher Web. Cambia el reparto de la memoria. **No marques `Erase device`** y conservarás la WiFi, la clave y los ajustes.
- **Con la clave de fábrica no se puede transmitir ni actualizar.** Cámbiala por una de 8 letras o más.
- **Los puertos de control remoto vienen apagados.** Enciéndelos en los ajustes, en `Control remoto`. No piden clave: úsalos solo en tu red.

### Qué se ha probado

- **En una IC-7300 real:** la web, el panel, HTTPS, `lince.local`, el espectro y el enlace con LINCE.
- **Sin probar en la placa:** actualizar por WiFi, copia de ajustes, memorias y registro.
- **Sin probar con la radio transmitiendo:** la suelta del PTT y transmitir por Hamlib. Haz la primera prueba con carga artificial.

---

## Capturas de pantalla

### La pantalla de la radio, en `/panel`

| Espectro, cascada y spots | Medidores |
| :---: | :---: |
| ![Panel con espectro](docs/screenshots/08-panel-espectro.jpg) | ![Panel con medidores](docs/screenshots/09-panel-medidores.jpg) |

### Cabinas y temas en vivo (espectro `0x27` 3DSS + cascada)

| ★ ShackCore Desk (Dual VU + 3DSS) | Icom IC-7610 Glass |
| :---: | :---: |
| ![ShackCore Desk Dual VU](docs/screenshots/01-shackcore-desk-3dss.png) | ![Icom IC-7610 Glass](docs/screenshots/02-theme-ic7610-glass.png) |

| Yaesu FTDX-101 / Aguja + Banderas DX | DX Cluster multi-fuente & Propagación NOAA |
| :---: | :---: |
| ![Yaesu FTDX-101](docs/screenshots/03-theme-yaesu-ftdx101.png) | ![DX Cluster y Propagación](docs/screenshots/04-dx-cluster-propagation.png) |

| Suite Digital Web (15 modos) | Tarjeta SD & Libro de Guardia ADIF |
| :---: | :---: |
| ![Suite Digital](docs/screenshots/05-digital-modes-suite.png) | ![SD y Log ADIF](docs/screenshots/06-sd-logbook-adif.png) |

| Toolkit, Consola CLI, WiFi AP/STA y Ajustes |
| :---: |
| ![Toolkit y Ajustes](docs/screenshots/07-settings-wifi-toolkit.png) |

---

## Qué añade LINCE-Web a tu IC-7300 MK1

Conecta una placa `ESP32-S3-N16R8` al puerto USB de la IC-7300 MK1 con [LINCE-7300](https://github.com/EA2OY/LINCE-7300). La emisora gana estas funciones sin necesidad de un ordenador dedicado:

- **Control remoto WebSDR completo:** VFO con rueda por dígito, bandas HF+6m, modos (`LSB/USB/CW/RTTY/AM/FM/DATA`), filtros `FIL1-3`, `VFO A/B`, `SPLIT`, `RIT`, `TWIN PBT1/PBT2`, `LOCK`, `POWER` (`18 01/00`), teclado numérico `F-INP`, **16 memorias en NVS con `SCAN`**, perfiles automáticos por modo y atajos de teclado.
- **Panadapter y cascada `0x27` en tiempo real:** interpolación Catmull-Rom a 60 fps, vista **2D / 3D (`3DSS`)**, **Auto-Tune Peak** (`±10 kHz`), banderas DX clicables sobre el espectro y puente UDP nativo para **OmniShack**.
- **8 cabinas con cambio real de disposición:** `Icom IC-7300`, **`ShackCore Desk` (con doble vúmetro analógico `Dual VU`)**, `IC-7610`, `Yaesu`, `Kenwood`, `SmartSDR`, `Daylight` y `CRT`.
- **Audio USB full-duplex (`PCM2901`):** escucha la emisora en directo en el navegador (`16 kHz PCM16` sin compresión) con filtros DSP (`SSB/ESSB/CW/DIGI/Wide`), Audio AGC, Notch manual `-32 dB` y grabador `.WAV`.
- **Estudio TX profesional:** ecualizador vocal de 3 bandas (`Standard/Local/DX/ESSB`), compresor, **Voice Keyer (DVK) de 4 bancos**, Roger Beep y monitor local sin RF.
- **Suite Digital Web de 15 modos:** cascada AF `0–3000 Hz` en vivo para `FT8`, `FT4`, `FT2`, `JS8Call`, `WSPR`, `LQ8/4/2/16`, `CW`, `RTTY` (osciloscopio XY), `BPSK31/63/125` (constelación), `Feld-Hell`, `SSTV/WEFAX` (canvas `320×256` + Slant + PNG), `NAVTEX`, `APRS/Packet`, `Olivia/MFSK` y `FreeDV`.
- **DX Cluster multi-fuente y propagación solar:** hasta 3 clusters Telnet simultáneos en el ESP32 (`DXFUN`, `URE`, `VE7CC`, `RBN`, `NC7J`, Custom) + `POTA`, `SOTA`, `WWFF`, `Spothole`, mapa mundial con terminador solar, balizas NCDXF/IARU y datos solares **NOAA SWPC** (`SFI`, `Kp`, `A`).
- **Libro de Guardia ADIF en la SD de la IC-7300:** escritura atómica en `LINCELOG.ADI` vía `LINCE-BUS`, entrada en una línea, detección de duplicados y soporte para 9 programas (`POTA`, `SOTA`, `WWFF`, `LLOTA`, `WWBOTA`, `IOTA`, `DME`, `DVGE`, `DCE`).
- **Sincronización horaria NTP → IC-7300:** ajusta la fecha y hora de la emisora por SNTP con modo de precisión al segundo `:00` (`±50 ms` para FT8/WSPR).
- **Periféricos USB HID para LINCE:** conecta ratón, teclado (ES/EN) y hasta 2 gamepads USB al hub para controlar las apps y juegos de LINCE.
- **Puente de Internet `LINCE-BUS NET (0x50..0x56)`:** da acceso HTTP/HTTPS (con modo texto limpio *Reader* para mini navegador) y 2 sockets TCP/Telnet a las apps internas de la IC-7300 cuando el ESP32 tiene salida a Internet. Ver [especificación del protocolo](docs/specs/09-guia-lince-bus-ntp-e-internet-para-lince.md).
- **Ethernet USB real (multi-chip):** conecta un cable RJ45 mediante un hub USB con Ethernet. Prioridad automática sobre WiFi con DHCP.
- **Control remoto desde otros programas.** Viene apagado; se enciende en `Control remoto`: **Hamlib `rigctld` (`TCP :4532`)** para WSJT-X, JTDX, FLDIGI, JS8Call, Log4OM, GridTracker y SDR++; **CI-V Raw TCP (`:4533`)** para N1MM+, OmniRig y HRD. El bloqueo de transmisión vale para todos. **Icom LAN UDP (`:50001/:50002`) está sin acabar:** wfview, RS-BA1 y SDR-Control todavía no funcionan con él.

---

## Requisitos de hardware

1. **Placa obligatoria:** `ESP32-S3-N16R8 DevKitC-1` (16 MB Flash Quad/Octal + **8 MB Octal PSRAM**, doble puerto USB-C: `UART` y `USB-OTG`). Otras placas sin PSRAM no tienen memoria suficiente para la cascada, el audio y el proxy HTTPS.
2. **Hub USB con alimentación externa (obligatorio si usas el puerto USB-OTG estándar):** la placa DevKitC-1 no entrega 5 V por el puerto `USB-OTG` salvo que sueldes el puente de alimentación `5V/VBUS` en la PCB o inyectes 5 V externos. Usa un **hub USB alimentado externamente** entre el puerto `USB-OTG` del ESP32-S3 y la IC-7300.
3. **Si quieres Ethernet por cable:** usa un **hub USB con Ethernet integrado** (alimentado externamente o con modificación de línea 5 V VBUS). Chips compatibles:
   - `ASIX AX88179` / `AX88178A` (probado en placa real)
   - `ASIX AX88772` / `AX88772B`
   - `Realtek RTL8152` / `RTL8153`
   - `USB CDC-ECM`, `USB CDC-NCM` y `USB RNDIS`
4. **En la IC-7300:** configura `CI-V USB Baud Rate = 115200`, `CI-V USB Port = Unlink from [REMOTE]` (o `Link` si usas jack REMOTE) y `CI-V Address = 94h`.

---

## Instalación rápida (Flasher Web)

1. Abre el **[Flasher Web de LINCE-Web](https://ea2oy.github.io/Lince-Web/)** en Google Chrome o Microsoft Edge.
2. Conecta el puerto **UART / COM** de la `ESP32-S3-N16R8` al PC.
3. Pulsa **Grabar LINCE-Web en ESP32-S3** y selecciona el puerto serie.
4. Si pregunta `Erase device`, márcalo solo en una placa nueva. Si ya tenías LINCE-Web, déjalo sin marcar: borra la WiFi y los ajustes.
5. Espera a que termine la grabación y el reinicio automático.

Desde la 0.9.2, las siguientes versiones se ponen por WiFi. Baja `lince_link.bin` de [Releases](https://github.com/EA2OY/Lince-Web/releases) y cárgalo en `Placa y Memorias`.

> El firmware publicado viene limpio: no contiene contraseñas WiFi ni indicativos personales (usa `N0CALL` por defecto).

---

## Configuración rápida y conexión WiFi

### Paso 1: Conectar a tu red WiFi
1. Con la placa conectada al PC por el puerto **UART / COM**, abre un monitor serie a **`115200 bps`** (o usa la consola del propio navegador en el Flasher Web).
2. Ejecuta:
   ```text
   wifi connect NOMBRE_DE_TU_WIFI CLAVE_DE_TU_WIFI
   ```
3. El ESP32 guarda las credenciales en memoria NVS, se conecta y muestra su dirección IP (ejemplo: `192.168.1.50`). También puedes consultar la IP en cualquier momento con `wifi status`.
4. **Si usas Ethernet USB:** conecta el cable RJ45 al hub. El ESP32 obtiene IP por DHCP automáticamente y prioriza Ethernet sobre WiFi.

### Paso 2: Primer acceso en el navegador
1. Conecta el puerto **USB-OTG** del ESP32-S3 al hub USB alimentado, y el cable USB de la IC-7300 al mismo hub.
2. Abre `http://lince.local` en tu navegador. Si no responde, usa `http://<IP_DEL_ESP32>/`.
3. Inicia sesión con la contraseña por defecto: **`lince7300`**.
4. Ve a la pestaña **Toolkit, Doctor, CLI & Ajustes**:
   - Cambia la contraseña web en **Seguridad de Sesión Web**. Con la de fábrica no se puede transmitir.
   - Introduce tu **indicativo** (sustituye `N0CALL`) y tu **locator Maidenhead** (o usa `Detectar GPS` / `Pinchar QTH` en el mapa).
   - En **Operación / Radio**, pulsa **Cascada 0x27** y **Escuchar RX** para recibir espectro y audio en directo.

---

## Seguridad RF

- El firmware arranca siempre en modo **SOLO RX (`TX DESARMADO`)**.
- Las líneas serie USB se mantienen en `DTR=0` y `RTS=0` para evitar disparos accidentales de PTT/CW.
- Para transmitir es obligatorio pulsar **Armar TX** y confirmar conexión de carga artificial o antena. Incluye **Watchdog de 1,5 s** (corta PTT `1C 00 00` y silencia audio si se pierde la red) y **TOT configurable (`30–180 s`)**.
- Los archivos protegidos de la SD (`MOD.DAT`, `7300_143.DAT`, `*.DAT`, `*.ICM`, `*.ICF`) están ocultos y bloqueados en firmware.

---

## English (Simplified Technical English — ASD-STE100)

**LINCE-Web** runs on an `ESP32-S3-N16R8 DevKitC-1` board connected to an **Icom IC-7300 MK1** with [LINCE-7300](https://github.com/EA2OY/LINCE-7300). It adds full remote operation and Internet access to the transceiver without a dedicated PC.

### New in 0.9.3 beta
- **RTL-SDR receiver.** Plug it into the hub next to the radio. It hears 0.5 to 1766 MHz, in the browser and in the apps of the 7300.
- **For the apps of LINCE 7300 0.9.3:** SDR, the three-VFO panel, MESHTASTIC, MESHCORE, LORA APRS and WORLD RADIO need this version.
- **It decodes with no computer:** LoRa, 2 m APRS, ships (AIS) and radiosondes. Receive only.
- **Internet radio** in MP3, from the speaker of the 7300.
- **USB devices come back by themselves** when they drop from the hub. The board does not restart.
- **The page opens faster,** has shorter texts, and fits phones better.
- **Tested on the air:** LoRa reception (MESHTASTIC nodes). **Not yet:** APRS, AIS and radiosondes. Signals made on a computer decode correctly.

### New in 0.9.2 beta
- **Your 7300 screen in the browser:** open `http://lince.local/panel`. It also works on your phone.
- **Update over WiFi,** HTTPS for the microphone, radio memories, settings backup, board log, and an English page.
- **Safety fixes.** The PTT release could get lost while the radio was busy, and the radio kept transmitting. Now it repeats until the radio answers. Port 23 and the audio now ask for the password.
- **Update by cable this time.** Use the web flasher and **do not select `Erase device`**: your WiFi and settings stay.
- **Change the factory password.** You cannot transmit or update until you do.
- **Not tested yet:** WiFi update, settings backup, radio memories and log on the board; PTT release and Hamlib transmit on a real radio. Use a dummy load first.

### Features Added to the IC-7300 MK1
- **WebSDR Console:** Full CAT/CI-V control (`VFO A/B`, `SPLIT`, `RIT`, `TWIN PBT`, `LOCK`, `POWER`, `F-INP`, 16 NVS memories with `SCAN`, per-mode profiles, keyboard shortcuts) and 8 layout skins including **ShackCore Desk** with **Dual Vintage Analog VU meters**.
- **Real-Time `0x27` Panadapter:** 60 fps Catmull-Rom spectrum, **2D / 3D (`3DSS`)** perspective view, **Auto-Tune Peak** (`±10 kHz`), clickable DX flags, and native UDP bridge for **OmniShack**.
- **Full-Duplex USB Audio (`PCM2901`):** Uncompressed `16 kHz PCM16` live RX audio in the browser with DSP filters (`SSB/ESSB/CW/DIGI/Wide`), Audio AGC, manual Notch, and `.WAV` recorder.
- **Broadcast TX Console:** 3-band Voice EQ (`Standard/Local/DX/ESSB`), compressor, 4-bank **Voice Keyer (DVK)**, Roger Beep, local monitor without RF, 2-step TX arming interlock, **1.5 s Watchdog**, and configurable **TOT (`30–180 s`)**.
- **15-Mode WebAudio Digital Suite:** Live `0–3000 Hz` AF waterfall for `FT8`, `FT4`, `FT2`, `JS8Call`, `WSPR`, `LQ8/4/2/16`, `CW`, `RTTY` (XY scope), `BPSK31/63/125` (constellation), `Feld-Hell`, `SSTV/WEFAX`, `NAVTEX`, `APRS/Packet`, `Olivia/MFSK`, and `FreeDV`.
- **Multi-Source DX Cluster & Solar Monitor:** Up to 3 simultaneous Telnet clusters on the ESP32 (`DXFUN`, `URE`, `VE7CC`, `RBN`, `NC7J`, Custom) plus `POTA`, `SOTA`, `WWFF`, `Spothole`, greyline map, NCDXF beacons, and live **NOAA SWPC** solar data (`SFI`, `Kp`, `A`).
- **SD Logbook & NTP Sync:** Atomic ADIF writes to `LINCELOG.ADI` on the IC-7300 SD card (9 activation programs) and SNTP clock sync to the `:00` second (`±50 ms`).
- **USB HID & Internet Bridge:** USB mouse, keyboard (ES/EN), and 2 gamepads for LINCE apps; `LINCE-BUS NET (0x50..0x56)` HTTPS/Reader/TCP Internet bridge for IC-7300 apps.
- **Universal USB-Ethernet:** Native support for `ASIX AX88179/AX88178A`, `AX88772/B`, `Realtek RTL8152/8153`, `CDC-ECM`, `CDC-NCM`, and `RNDIS` with automatic DHCP.
- **Remote control from other programs (off by default):** **Hamlib `rigctld` (`TCP :4532`)** for WSJT-X, JTDX, FLDIGI, JS8Call, Log4OM, GridTracker, and SDR++; **CI-V Raw TCP (`:4533`)** for N1MM+, OmniRig, and HRD. Turn them on in Settings, `Remote control`. These ports do not ask for a password: use them only on your own network. **Icom LAN UDP (`:50001/:50002`) is not finished:** wfview, RS-BA1, and SDR-Control do not work with it yet.

### Hardware Requirements
- **Board:** `ESP32-S3-N16R8 DevKitC-1` (16 MB Flash, 8 MB Octal PSRAM, dual USB-C).
- **USB Hub:** Externally powered USB hub (or 5 V VBUS jumper modification on the board so the `USB-OTG` port powers the hub).
- **Ethernet (optional):** Powered USB hub with integrated Ethernet adapter (supported chips listed above).

### Quick Install and WiFi Setup
1. Open the **[LINCE-Web Flasher](https://ea2oy.github.io/Lince-Web/)** in Chrome or Edge and connect the `UART / COM` port.
2. Click **Grabar LINCE-Web en ESP32-S3** and select the serial port. Select `Erase device` only on a new board: it deletes your settings.
3. Open a serial terminal at `115200 bps` and run: `wifi connect YOUR_SSID YOUR_PASSWORD` (or plug an RJ45 cable into the USB-Ethernet hub).
4. Connect the `USB-OTG` port to the powered USB hub together with the IC-7300 USB cable.
5. Open `http://lince.local` (or `http://<ESP32_IP>/`) in your browser. Default password: `lince7300`. Change the password and replace `N0CALL` with your callsign in **Settings**.

---

## Compilar / Build

Con ESP-IDF v6.1.1: `idf.py set-target esp32s3`, `idf.py build` y `idf.py -p COMx flash`. No uses `erase-flash`: borra los ajustes.

---

## Licencia / License

GPL-3.0-only. Basado en ESP-IDF y CherryUSB.

---

## Créditos y Agradecimientos / Acknowledgements

- **[ShackCore (`F1FQN/shackcore-headless`)](https://github.com/F1FQN/shackcore-headless)** ([shackcore.eu](https://shackcore.eu/en/)) — Inspiración estética y funcional para la cabina **ShackCore Desk**, los vúmetros analógicos dobles (**Dual VU**) y la disposición ergonómica de control WebSDR.
- **[LINCE-7300](https://github.com/EA2OY/LINCE-7300)** y **[OmniShack](https://github.com/EA2OY/OmniShack)** — Ecosistema base de firmware, protocolos `LINCE-BUS` y puente UDP.
- **CherryUSB** & **ESP-IDF** — Pila USB Host (CP2102, PCM2901 UAC1, HID y USB-Ethernet) sobre `ESP32-S3-N16R8`.
