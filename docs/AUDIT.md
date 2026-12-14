# Repository audit (15 Dec 2026, before the v2.1 upgrade)

What the repository contained before this upgrade, and what was missing.

## Hardware assumptions found

| | Breadboard build (docs/BUILD.md) | v2 board (hardware/v2) |
|---|---|---|
| CT input | GPIO1 (ADC1_CH0), ESP32 ADC | ADS1115 on I2C, GPIO8/9 |
| CT model and scaling | SCT-013-030, voltage output, 30 A/V, no burden | SCT-013-000, 33 Ω burden, 60.6 A/V, about 70 A |
| ADC protection | 1 kΩ, 100 nF, 1 MΩ, BAT54S | 1 kΩ per input, BAT54S, 100 nF differential |
| Bias | 10k/10k + 10 µF from 3V3 | the same, no filtering of 3V3 |
| Accelerometer | ADXL345 on SPI, GPIO10-13 | ADXL345 on SPI over a 6-pin cable |
| LED | GPIO4 | GPIO21 |
| Power | DevKit USB | USB-C, USBLC6 ESD, AMS1117; no fuse, TVS or bulk capacitor |

## Signal processing and states (firmware 2.0)

- Current: 800 samples at 4 kHz (200 ms). The window mean is subtracted, so
  bias drift is removed. RMS minus a fixed noise floor, in quadrature.
- Vibration: 1024 samples at 1600 Hz with a Hann window and FFT. RMS in four
  bands (10-50-120-300-750 Hz), total RMS and peak frequency.
- States: OFF below 0.8 A; ACTIVE when vibration is at or above the work
  threshold, held 20 s; otherwise IDLE; FAULT on sensor errors, tilt over 25°,
  or a minute of vibration with no current. Single thresholds, so no hysteresis.
- Anomaly: any band over twice its idle baseline for 30 windows, judged only
  while idle.
- Calibration: serial `cal idle`, `cal work` and `cal base`, 60 s each.

## Server API contract (2.0)

- `POST /api/telemetry` with header `X-Api-Key`, JSON: device, boot, seq,
  age_s, off_s, idle_s, active_s, fault_s, idle_wh, active_wh, amps, vib_mg,
  peak_hz, state (OFF/IDLE/ACTIVE/FAULT), anomaly. Returns 200, 400 or 401.
- `GET /` and `GET /api/summary` behind basic auth.
- Alerts: 15 minutes idle within one global shift, offline, anomaly, fault.

## Gaps fixed in 2.1

| Gap | Fix |
|---|---|
| Motor inrush could look like work when current decides "work" | `InrushFilter`: current not trusted for 3 s after switch-on |
| No hysteresis: states could flicker on a threshold | on and off levels for current and vibration |
| A moved sensor was a generic FAULT | `DETACHED` state from a low-pass filtered gravity vector |
| Wi-Fi, server and key compiled in (`secrets.h`) | NVS settings, SoftAP setup portal, BOOT held 3 s |
| No watchdog, no I2C recovery, no OTA | task watchdog, 9-clock bus recovery, `/update` with login |
| Outage queue untested | `RingBuffer` in the core with wraparound tests |
| No way to check wiring on day 1 | `diag`/`i2c` commands, `/diag` JSON, automatic hints |
| One global shift, no breaks, OFF and OFFLINE mixed | per-machine shifts and breaks in `factory.json`, heartbeat OFFLINE |
| No downtime reasons, cost or wear trend | tagging with snooze, Pareto, hourly cost, CSV, shift digest, 7-day wear watch |
| v2 used an external ADC, unlike the target front-end | ESP32 ADC1 (GPIO4), `analogReadMilliVolts()` |
| v2 power input unprotected | polyfuse, SMBJ5.0A, 470 µF, AP2112K low-dropout regulator |

## Arduino-ESP32 core 2.0.9 vs 3.x

| API | 2.0.x (ESP-IDF 4.4) | 3.x (ESP-IDF 5) | Handling |
|---|---|---|---|
| `esp_task_wdt_init` | `(timeout_s, panic)` | takes a config struct; watchdog already running | `#if ESP_ARDUINO_VERSION_MAJOR >= 3`: reconfigure, else init |
| ADC attenuation | `ADC_11db` | 12 dB naming in ESP-IDF | `ADC_11db` through the Arduino wrapper |
| LEDC (PWM) | `ledcSetup`/`ledcAttachPin` | `ledcAttach` | not used |
| HTTPClient, WebServer, HTTPUpdateServer, Preferences, Wire | same | same | no change |

Firmware 2.1 compiles on core 2.0.9 (71% flash, 48% RAM). Core 3.x could not
be installed in the build environment (its tools download host is blocked), so
**3.x is untested**.
