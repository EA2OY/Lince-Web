# Guía Técnica y Arquitectura SDR Extensible (`RTL-SDR V3` en ESP32-S3 → LINCE-Web & LINCE-7300 "IC-9700 RX")

## 1. Arquitectura de Hardware y Límites Reales (ESP32-S3 USB 1.1 Full-Speed)

- **Pincho base validado (2 pinchos diferentes probados en hardware real a `~290 KB/s`, `drops=0`):** `RTL-SDR Blog V3` (`RTL2832U + R820T2 + TCXO 1 PPM + Bias-T 4.5V GPIO0 + Direct Sampling HF Q-branch`, VID `0x0BDA`, PID `0x2838` / `0x2832`).
- **Pasarela SDR USB sin Raspberry Pi (`rtl_tcp :1234` + WebSocket `/ws/sdr`):** convierte al propio ESP32-S3 en un servidor SDR de red estándar al que pueden conectarse directamente **SDR++**, **SDRangel**, **SDR#**, **GQRX**, **SDR Touch** y **LINCE-Web** sin necesidad de ninguna Raspberry Pi.
- **Bus USB Host ESP32-S3:** USB 1.1 Full-Speed (`12 Mbps` teóricos ≈ `850–950 KB/s` útiles compartidos con `CP2102`, `PCM2901` y `AX88179`).
- **Tasa de muestreo óptima:** **`250 kSPS`** (`500 KB/s` I/Q 8-bit) hasta **`300 kSPS`** (`600 KB/s`).
  - **Cero tráfico en reposo:** el Bulk IN del RTL-SDR solo arranca cuando hay un cliente `rtl_tcp :1234` o WebSDR conectado.
  - **No compatible por límite físico USB 1.1:** ADS-B (`1090 MHz`, requiere `2.0 MSPS`), DAB+ / DVB-T.

---

## 2. Catálogo Completo de Servicios VHF / UHF / SHF / HF (que caben en `250–300 kSPS`)

### A. Radioafición VHF / UHF / 23cm y 3er VFO
- **2 m (`144–146 MHz`)** y **70 cm (`430–440 MHz`)**: NFM (repetidores, simplex, ISS voz `145.800 MHz`), USB/CW (satélites lineales, tropo, balizas), 23 cm (`1296 MHz`).
- **3er VFO en paralelo a la IC-7300:** monitorizar otra banda HF/VHF/UHF mientras operas en la 7300.
- **Monitor / Analizador de TX de la IC-7300:** usando Direct Sampling HF (con atenuador / antena cercana) para auditar envolvente, ancho de banda y pureza espectral de tu propia transmisión.

### B. Redes Mesh y Telemetría LoRa (España / Europa)
- **LoRa APRS Radioaficionado:** `433.775 MHz` (BW `125 kHz`, SF12, CR 4/5) → cabe holgado en `250 kSPS`.
- **Meshtastic (`EU_868`, `869.525 MHz`):**
  - `LongFast` (BW `250 kHz`, SF11)
  - `MediumFast` (BW `250 kHz`, SF9)
  - `ShortFast` (BW `250 kHz`, SF7)
  - `ShortFast Narrow` (preset popular español, BW `62.5 / 125 kHz`)
- **MeshCore (`EU/UK Narrow`, `869.618 MHz`):** BW `62.5 kHz`, SF8, CR 4/8 → cabe sobrado en `250 kSPS`.

### C. Satélites Meteo, Aviación, Marítimo e ISM
- **NOAA APT (`137.100 / 137.620 / 137.9125 MHz`, BW 40 kHz)** → decodificación de imágenes meteo en vivo.
- **Meteor-M2 LRPT (`137.100 / 137.900 MHz`, BW ~120 kHz)**.
- **APRS 2m (`144.800 MHz`)** e **ISS Packet (`145.825 MHz`)**.
- **AIS Barcos (`161.975 & 162.025 MHz`)** → ambos canales simultáneos dentro de `250 kSPS`.
- **Banda Aérea AM (`118–137 MHz`)** y **ACARS (`131.525 / 131.725 MHz`)**.
- **Radiosondas Meteorológicas (`400–406 MHz`, RS41/DFM)**, **Marina VHF (`156.800 MHz` Ch 16)**, **PMR446**, **POCSAG/FLEX** e **ISM 433.92 / 868 MHz** (estaciones meteo, TPMS).

---

## 3. Referencias de Interfaz: SDR++ (Community Fork) + SDRangel

- **De SDR++ (Community Fork):** estética limpia de cascada dominante, paneles plegables laterales (Source, Radio, Demod, Band Plan, Recorders), cambio de modo con 1 clic (`NFM / WFM / AM / USB / LSB / CW / RAW`) y zoom de espectro fluido.
- **De SDRangel:** ecosistema de **plugins/decodificadores especializados por servicio** (APRS, AIS, LoRa/Meshtastic, APT, Radiosondas, ACARS) seleccionables por canal sobre la misma cascada.

---

## 4. Propuesta para LINCE-7300: Panel "IC-9700 RX" y App SDR sobre `LINCE-BUS`

El ESP32-S3 ya implementa el driver USB y el servidor **`rtl_tcp` (`TCP :1234`)**. Para el agente de LINCE-7300, se propone una extensión `LINCE-BUS SDR (0x70..0x76)`:
- `0x70 SDR_STATUS`: devuelve `[ok, connected, r820t, bias_t, direct_sampling, freq_u32_le, rate_u32_le, gain_i16_le]`.
- `0x71 SDR_SET_FREQ`: `[freq_u32_le]`.
- `0x72 SDR_SET_OPT`: `[opt, val]` (`0=rate`, `1=gain`, `2=bias_t`, `3=direct_sampling`, `4=demod_mode`).
- `0x73 SDR_GET_SPECTRUM`: devuelve 128 o 256 bins (8-bit dB) calculados por FFT ligera en el ESP32-S3 para pintar la cascada VHF/UHF en la pantalla `480×272` de la IC-7300.

### Interfaz sugerida en la IC-7300 (480×272 táctil)
1. **Panel "IC-9700 RX"**: estética fiel a la Icom IC-9700 (doble VFO virtual: VFO-A = IC-7300 HF, VFO-B = RTL-SDR VHF/UHF `144/430/1296 MHz`), indicador `BIAS-T 4.5V`, `LNA`, `NFM/AM/SSB`, y cascada inferior en tiempo real.
2. **App "SDR Scanner / Servicios"**: presets táctiles de 1 toque (`2m`, `70cm`, `Aérea`, `ISS`, `NOAA 137`, `AIS`, `APRS 144.8`, `LoRa 433.775`, `Meshtastic 869.525`, `MeshCore 869.618`, `Monitor TX 7300`).

---

## 5. Extensibilidad Futura (Otros SDR, ESP32-P4, DAB+, DVB-T2 y TX)
- La capa `link_rtlsdr` está aislada tras una interfaz limpia (`set_freq`, `set_sample_rate`, `set_gain`, `set_bias_t`), permitiendo añadir en el futuro `Airspy HF+/Mini`, `SDRplay` o transceptores con TX (`HackRF`, `ADALM-Pluto`) manteniendo el interlock de seguridad RF.
- **Salto futuro a `ESP32-P4` (USB 2.0 High-Speed 480 Mbps, mismo código ESP-IDF):**
  - Desbloquea **`2.048–2.4 MSPS`** en el mismo `RTL-SDR V3`: **ADS-B (`1090 MHz`)** y **DAB+ (`174–230 MHz`, `2.048 MSPS`)** directos por USB.
  - **DVB-T2 (TDT España, 8 MHz):** además del USB 2.0 High-Speed del `ESP32-P4`, requiere un sintonizador con demodulador DVB-T2 hardware (ej. `Si2168` / `CXD2837ER`), ya que el `RTL2832U` solo soporta DVB-T1.
- **ADS-B en el `ESP32-S3` actual (sin USB 2.0):** viable mediante módulo dedicado `1090 MHz` por UART/GPIO (ej. `GNS5892R` / `AD8313` + comparador).

---

## 6. Puente Completo `LINCE-BUS SDR (0x70..0x76)` para Apps y Pantalla de la IC-7300

El ESP32-S3 actúa como coprocesador SDR completo para la IC-7300 vía `LINCE-BUS` (`CI-V 0x7F`), permitiendo al agente de LINCE-7300 desarrollar un ecosistema entero de apps en la pantalla táctil `480×272`:

### Órdenes `LINCE-BUS SDR` propuestas (0x70..0x76)
| Orden | Nombre | Dirección | Payload / Función |
| :--- | :--- | :--- | :--- |
| `0x70` | `SDR_STATUS` | 7300 → ESP32 | Devuelve `[ok, conn, r820t, bias_t, ds, demod, stereo, pilot_pct, freq_u32, rate_u32, bw_u32, gain_i16, ppm_i16, sig_db_i8, floor_db_i8]` |
| `0x71` | `SDR_TUNE` | 7300 → ESP32 | `[freq_u32, demod_u8, bw_u32]` — sintoniza al instante sin colisión USB |
| `0x72` | `SDR_SET_OPT` | 7300 → ESP32 | `[opt, val_i32]` (`0=rate`, `1=gain`, `2=bias_t`, `3=ds`, `4=ppm`, `5=offset_hz`) |
| `0x73` | `SDR_SPECTRUM` | 7300 → ESP32 | Devuelve 128 o 256 bins (8-bit dB) + `sig_db` + `floor_db` para cascada en tiempo real `480×272` |
| `0x74` | `SDR_EVENTS_POP` | 7300 → ESP32 | Cola FIFO de eventos decodificados en JSON/binario compacto: **RDS FM (PI/PS/RT)**, **Meshtastic (nodo/mensaje/telemetría)**, **MeshCore (`ADVERT`/`GRP_TXT`)**, **LoRa APRS (`<\xff\x01`)**, **APRS 2m**, **AIS barcos**, **Radiosondas RS41** |
| `0x75` | `SDR_SAT_LINE` | 7300 → ESP32 | Envía líneas de imagen meteo en escala de grises (128/240 px por línea) para ir pintando fotos de satélites en vivo en la pantalla de la IC-7300 y guardarlas en SD |
| `0x76` | `SDR_SWEEP_LINE` | 7300 → ESP32 | Barrido panorámico *Looking Glass* multi-MHz (`f_start, step, bins[]`) para analizar bandas enteras (`2m`, `70cm`, `Aérea`, `PMR446`) en la 7300 |

### Nota técnica sobre Audio SDR en la IC-7300 vs LINCE-Web
- **Datos y visualización en la IC-7300:** el 100 % del espectro (`0x73`), barrido (`0x76`), fotos de satélites (`0x75`), RDS FM, nodos/mensajes **Meshtastic**, **MeshCore**, **LoRa APRS**, **APRS 2m**, **AIS** y **Radiosondas** (`0x74`) fluyen directamente por `LINCE-BUS` a la pantalla táctil `480×272` y a la tarjeta SD de la IC-7300.
- **Audio del RTL-SDR:** la IC-7300 no enruta audio USB externo hacia su altavoz frontal en modo RX (su códec `PCM2901` USB-OUT solo modula el transmisor en TX). Por tanto, el audio Hi-Fi del RTL-SDR se escucha en **LINCE-Web** (móvil/PC/tablet vía `/ws/sdr` @ `16 kHz PCM16`), en **SDR++ / SDR#** (`rtl_tcp :1234`), o conectando un pequeño DAC I2S (`MAX98357A` / `PCM5102A`, ~2 €) opcional al ESP32-S3 si se desea altavoz físico dedicado junto a la emisora.

### Apps recomendadas para que el agente de LINCE-7300 implemente
1. **Panel "IC-9700 RX"**: interfaz fiel a la Icom IC-9700 (VFO-A = IC-7300 HF, VFO-B = RTL-SDR VHF/UHF `144/430/1296 MHz`), indicador `STEREO/RDS`, `BIAS-T 4.5V`, cascada inferior y presets rápidos.
2. **App "Meshtastic / MeshCore Monitor"**: lista de nodos recibidos, telemetría (batería, SNR, saltos) y lector de mensajes de canales públicos (`SFN 869.618`, `LongFast 869.525`, `MeshCore 869.618`) guardando log en la SD.
3. **App "LoRa APRS / AIS / Radiosondas"**: lista de estaciones, barcos y sondas con distancia/azimut desde el QTH de la IC-7300.
4. **App "Receptor FM + RDS"**: dial FM táctil en la 7300 con nombre de emisora (`PS`), RadioText (`RT`) y memorias.
5. **App "Satélites Meteo & Looking Glass"**: recepción y guardado en SD de imágenes meteo + analizador de espectro multi-MHz (estilo PortaPack Looking Glass) y modo Foxhunt/QRM.
