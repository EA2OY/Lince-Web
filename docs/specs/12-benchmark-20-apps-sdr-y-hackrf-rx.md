# Benchmark de 20 Apps SDR + Ecosistema HackRF/PortaPack Mayhem (Solo-RX) para LINCE-Web & LINCE-7300

> Generado mediante investigación técnica (ESP32-S3 USB 1.1 FS `225–300 kSPS` + RTL-SDR Blog V3 `R820T2` + Navegador WebAudio/Canvas + Pasarela `rtl_tcp :1234`).

---

## Parte 1: Benchmark de 20 Aplicaciones SDR de Referencia

### Patrones clave adoptados
- **Escritorio (`SDR++`, `SDR++ Brown`, `GQRX`, `CubicSDR`)**: etiquetas no solapadas de bookmarks sobre la cascada, escáner sobre lista con squelch, UI oscura modular.
- **Análisis RF (`SDR#`, `SDR Console V3`, `HDSDR`, `SDRangel`)**: Zoom FFT, Peak Hold + auto-level, NB/NR/Notch, S-Meter + SNR real, persistencia fósforo.
- **Comercial (`SDRuno/SDRconnect`, `Flex SmartSDR`, `SDR-Control`, `wfview`)**: *panadapter-first*, spots/etiquetas clicables sobre el espectro, ergonomía táctil, telemetría de ingeniería en 1 línea.
- **WebSDR (`OpenWebRX+`, `KiwiSDR`, `PhantomSDR+`, `WebSDR`)**: bandplan + bookmarks sobre la cascada, passband arrastrable, perfiles automáticos de servicio en 1 clic.
- **Decodificadores dedicados (`SatDump`, `rtl_433`, `multimon-ng/DireWolf`, `AIS-catcher`)**: `rtl_433` nativo a `250 kSPS`, `AIS-catcher` soporta `288 kSPS` oficial, `multimon-ng/DireWolf` sobre audio FM flat.

### Presets estrella para `250–300 kSPS`
- **PMR446 Live (`446.100 MHz` @ `250 kSPS`)**: los **16 canales PMR446 enteros** en 1 sola captura con carriles verticales y escáner FFT sin retardo de PLL.
- **LoRa EU868 Dual (`869.570 MHz` @ `288–300 kSPS`)**: cubre **simultáneamente** `869.525 MHz` (Meshtastic `LongFast/MediumFast/ShortFast`) y `869.618 MHz` (Meshtastic `SFN` España + `MeshCore EU/UK Narrow`).
- **LoRa APRS (`433.775 MHz`, SF12, BW 125 kHz, SW `0x12`, prefijo `<\xff\x01`)**.
- **AIS Dual (`162.000 MHz` @ `288 kSPS`)**: Ch A (`161.975`, `-25 kHz`) y Ch B (`162.025`, `+25 kHz`), ambos libres de DC spike.
- **FM + RDS (`87.5–108 MHz`, `250–300 kSPS`)**: piloto 19 kHz + RDS 57 kHz + de-énfasis europeo `50 µs`.
- **Nota crítica satélites meteo**: NOAA-15/18/19 fueron decomisados en 2025 → marcar NOAA APT como *Legado / Test* y priorizar **Meteor-M LRPT (`137.9 / 137.1 MHz`)**.

---

## Parte 2: Funciones RX del Ecosistema HackRF / PortaPack Mayhem / URH / Inspectrum / SigDigger / QSpectrumAnalyzer

- **P0 — Looking Glass + Baseline Diff (`PortaPack` + `QSpectrumAnalyzer`)**: barrido multi-MHz por saltos de `200 kHz` (`~4–5 MHz/s` en ESP32-S3: `2m` en `0.5 s`, `Marina` en `1.5 s`, `70cm` en `2–3 s`, `Airband` en `4–5 s`), con captura de referencia de ruido (`actual - baseline`) y clic en cualquier pico para sintonizar en vivo.
- **P0 — Level / Foxhunt Mode (`PortaPack`)**: medidor RSSI/SNR gigante + gráfico temporal 60 s + tono Geiger/sonar WebAudio cuya cadencia sube al acercarse a la baliza / fuente de QRM.
- **P0 — Recon / Escáner con Historial Inteligente (`PortaPack`)**: tabla de hits (`UTC · freq · pico dB · SNR · duración · hits`), botón `Ignorar/Lockout` para espurios y `1 clic → Bookmarks` + exportación CSV/JSON.
- **P0 — Inspectrum Mini**: congelar ráfaga + 2 cursores arrastrables (`Δt`, `Baudrate estimado`, `Δf`).
- **P1 — Triggered Burst Capture (`PortaPack Capture` + `SigDigger`)**: grabación automática con pre-trigger al superar `SNR > umbral` en WAV o `cu8 + .sigmf-meta`.
- **P1 — Sub-GHz ProtoView (`URH` + `rtl_433`)**: vista de pulsos OOK/ASK/FSK en `433.92 / 868.3 MHz`, histograma de anchos (µs), diff de colores entre 2 capturas y exportación `.sub` / JSON.
- **P1 — TPMS EU (`433.92 MHz`) & Weather Sub-GHz Feed**.
- **P1 — Mini-Constelación XY + Medidor de desviación FM pico (`±kHz`) y profundidad AM (`%`)**.
- **P2 — Autocorrelación automática**, **Pipeline DSP visual estilo GNU Radio**, **Mapa de ocupación Duty Cycle % por canal** y **RF Trap (alerta de proximidad/actividad)**.
