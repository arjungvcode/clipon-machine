# Blueprint and build guide

Two ways to build the same monitor, with the same pins and firmware:

- **Breadboard/perfboard:** ESP32-S3-DevKitC-1 plus a few parts (this guide).
- **PCB:** `hardware/v2/` (schematic, routed layout, BOM, Gerbers). Read its README first.

After building, follow `docs/DAY1_BRINGUP.md`. To try everything without
hardware, run the virtual factory (section 7).

## 1. System

```mermaid
flowchart LR
  CT[Split-core CT<br/>one phase conductor] --> ESP
  ACC[ADXL345 / LIS3DH on magnet<br/>motor housing] -->|I2C| ESP
  ESP[ESP32-S3<br/>RMS + FFT + state] -->|Wi-Fi, JSON every 30 s| SRV[Server: SQLite + rules]
  SRV --> WEB[Fleet dashboard]
  SRV --> MSG[Telegram / WhatsApp]
```

| State | Rule |
|---|---|
| OFF | current below the "on" level (hysteresis: off again below a lower level) |
| IDLE | powered, but vibration below the work level |
| ACTIVE | vibration at the work level (current too, if calibration had to use it), held 20 s between strokes |
| FAULT | sensor missing or broken, or a minute of working vibration with no current |
| DETACHED | sensor tilted more than 25° from its calibrated mounting, or not reading 1 g |
| OFFLINE | decided by the server: no heartbeat for 2 minutes. Not the same as OFF |

FAULT, DETACHED and OFFLINE time is never counted as idle.

## 2. Safety and the one design constraint

- **A CT only reads when it surrounds a single conductor.** Around a whole
  3-phase or live+neutral cable the fields cancel and it reads about zero.
- So most machines cannot be fitted purely from outside. The single core is
  usually reachable only in the isolator, starter or terminal box. Opening
  these is electrician work. Check this at each site before promising a
  2-minute install.
- A licensed electrician fits the CT with the supply isolated and locked out.
- **Never let a current-output CT (SCT-013-000) clamp a live conductor while
  unplugged.** Without its burden the secondary voltage can rise high. Plug the
  CT into the board first, then clamp it. (The SCT-013-000 has an internal
  surge clamp, but do not rely on it.)
- Power the monitor from a certified USB charger. Never build your own mains supply.
- Use an insulated (plastic) enclosure and strain-relieve both cables.
- Keep the sensor, cable and magnet clear of belts, chucks and dies.

## 3. Pins (single source: `firmware/monitor/hw_config.h`)

| Signal | ESP32-S3 pin | Notes |
|---|---|---|
| CT input | GPIO4 (ADC1_CH3) | must be ADC1: ADC2 stops working while Wi-Fi is on |
| Accelerometer SDA | GPIO8 | 2.2 kΩ pull-up to 3V3, 100 Ω series at the cable |
| Accelerometer SCL | GPIO9 | the same |
| Status LED | GPIO21 | 330 Ω to the LED |
| BOOT button | GPIO0 | hold 3 s at power-up = setup mode; press = next calibration step |
| USB | GPIO19/20 | native USB (PCB). On the DevKit use either USB port |

I2C runs at 100 kHz: ADXL345 at 800 samples/s, LIS3DH at 400 samples/s.

## 4. Current transformer scaling

Amps per volt = turns ÷ burden (current-output CT), or the rating (voltage-output CT).
The ESP32 ADC is linear over about ±1.0 V around the 1.65 V bias, so the
usable range is about 1414 ÷ burden ohms (amps rms) for a 2000-turn CT.

| CT | Burden | A per V | Linear to about |
|---|---|---|---|
| SCT-013-000 (100 A : 50 mA) | **47 Ω (default)** | 42.6 | 30 A rms |
| SCT-013-000 | 33 Ω | 60.6 | 43 A rms |
| SCT-013-000 | 22 Ω | 90.9 | 64 A rms |
| SCT-013-030 (voltage output) | none (remove R3) | 30 | 30 A rms |
| SCT-013-050 (voltage output) | none (remove R3) | 50 | 50 A rms |

Change the CT without code: in setup mode, or over serial with
`set ct current`, `set turns 2000`, `set burden 33`, or
`set ct voltage` and `set apv 30`. The `diag` output shows the result and the
firmware flags clipping as "exceeds the CT input range".

## 5. Parts for one breadboard unit

| Qty | Part | Notes |
|---|---|---|
| 1 | ESP32-S3-DevKitC-1 | any flash/PSRAM variant |
| 1 | SCT-013-000 current transformer | current output, 100 A : 50 mA |
| 1 | 3.5 mm stereo jack breakout | for the CT plug (tip and sleeve used) |
| 1 | 47 Ω 1% resistor | burden, soldered across the jack tip and sleeve |
| 1 | ADXL345 (GY-291) or LIS3DH breakout | I2C. ADXL345: tie CS to 3V3 and SDO to GND |
| 2 | 10 kΩ 1% | bias divider |
| 1 each | 1 kΩ, 330 Ω | ADC series, LED |
| 2 | 2.2 kΩ | I2C pull-ups |
| 2 | 100 Ω | I2C series resistors at the cable |
| 1 | 600 Ω ferrite bead (or 10 Ω) | filters 3V3 for the bias (3V3_ANA) |
| 3 | 100 nF ceramic | ADC filter, bias, 3V3_ANA |
| 1 | 10 µF ceramic | bias |
| 1 | BAT54S | clamps the ADC pin to 3V3/GND |
| 1 | LED | status |
| 1 | 4-core shielded cable, under 1 m | to the accelerometer |
| 1 | Neodymium pot magnet | plus epoxy and a small potting box for the sensor |
| 1 | 5 V 1 A certified USB charger and cable | |
| 1 | Plastic enclosure (about 100 × 70 × 40 mm), cable glands | |

Tools: soldering iron, **multimeter**. Borrow a clamp power analyser for
installation (power factor). Server: any always-on PC or Raspberry Pi.

## 6. Wiring

![Wiring diagram](../hardware/wiring.svg)

| From | To |
|---|---|
| 3V3 → ferrite bead → 3V3_ANA | 100 nF to GND |
| 3V3_ANA → 10 kΩ → BIAS → 10 kΩ → GND | BIAS also has 10 µF and 100 nF to GND |
| CT jack sleeve | BIAS |
| CT jack tip | 47 Ω to sleeve (burden), and 1 kΩ to GPIO4 |
| GPIO4 | 100 nF to GND (with the 1 kΩ: 1.6 kHz low-pass) |
| BAT54S pin 1 / 2 / 3 | GND / 3V3 / GPIO4 |
| Accelerometer VCC, GND | 3V3, GND |
| Accelerometer SDA, SCL | 100 Ω to GPIO8, GPIO9; 2.2 kΩ from GPIO8 and GPIO9 to 3V3 |
| GPIO21 → 330 Ω → LED | GND |

Connect the cable shield to GND at the enclosure end only.

## 7. Day-1 electrical safety and pre-power multimeter check

Do this on every new board, with **no CT plugged in and USB unplugged**.

1. **No shorts.** Meter on resistance. 3V3 to GND: must not read near 0 Ω
   (it climbs as capacitors charge). 5V/VBUS to GND: the same.
2. **Burden.** Across the CT jack's tip and sleeve contacts: 47 Ω ±1 Ω
   (33 Ω or 22 Ω if you fitted those). Open circuit means the burden is missing:
   do not use a current-output CT until it is fixed.
3. **CT itself.** Across the CT plug's tip and sleeve: about 100 Ω (its winding).
   Open means a broken CT. Plugged into the board you then read about 32 Ω.
4. **Power on (USB, still no CT).** Meter on DC volts, black on GND:
   - 3V3: 3.25–3.35 V
   - 3V3_ANA (after the ferrite): the same
   - **BIAS (jack sleeve): 1.60–1.70 V.** Do not plug in the CT if it is outside this.
   - GPIO4: the same as BIAS (no current flowing)
5. **Single conductor.** At the machine, the electrician clamps the CT around
   **one** phase conductor, jaws fully closed, arrow pointing toward the load.
   Plug the CT into the board **before** clamping.

## 8. Flash, set up and run

**Server**

```bash
cd server
cp .env.example .env                 # set API_KEY, DASHBOARD_PASSWORD, alerts
cp factory.example.json factory.json # machines, shifts, breaks, hourly cost
python3 app.py                       # open http://<server-ip>:8000
```

On Windows also run `pip install tzdata` (time zones). Keep the server on the
factory LAN, or put it behind an HTTPS reverse proxy before exposing it.

**Firmware (no source edits needed)**

1. Arduino IDE 2: add
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json` to
   the board manager URLs and install **esp32 by Espressif**, version **2.0.9**
   (compile-checked; 3.x untested).
2. Open `firmware/monitor/monitor.ino`. Board **ESP32S3 Dev Module**. For the
   PCB set **USB CDC On Boot: Enabled**. Upload. Serial monitor 115200.
3. Change `SETUP_AP_PASSWORD` in `hw_config.h` once for your fleet, if you
   like. That is the only edit, and it is optional.
4. On first boot the monitor opens Wi-Fi **clipon-XXXX**. Join it from a phone
   and fill in Wi-Fi, server URL, the API key, machine ID and an admin password.
   It restarts and joins your network.

Later firmware updates: `http://<device-ip>/update` (user `admin`, your admin
password), with the `.bin` from Sketch → Export Compiled Binary.

**Virtual factory (no hardware)**

```bash
cd server && FACTORY_FILE=../sim/demo-factory.json IDLE_ALERT_MINUTES=2 python3 app.py
python3 sim/virtual_factory.py      # in a second terminal; type help
```

`sim/demo-factory.json` has a 24-hour shift, so the dashboard counts at any hour.

## 9. Troubleshooting

| Symptom | Likely cause |
|---|---|
| FAULT all the time | accelerometer not found: cable, SDA/SCL swapped, ADXL345 CS not tied to 3V3 |
| DETACHED | magnet slid or fell. Refit at the marked spot; recalibrate if the spot changed |
| About 0 A while running | CT around the whole cable or live+neutral, jaws open, CT unplugged |
| Current reads low on big machines | input clipping: smaller burden (section 4) |
| Idle and work look the same | sensor too far from the work; calibration then falls back to current |
| OFFLINE on the dashboard | power or Wi-Fi; the device buffers 12 h and back-fills when it reconnects |
| Nothing on the dashboard | wrong server URL or API key in setup, server firewall, 5 GHz-only Wi-Fi |
| No WhatsApp message | template not approved, or number not allowed in your Meta app |

## 10. Known limits

- kWh and cost of energy are estimates: voltage and power factor are assumed,
  and one CT assumes balanced phases. Idle cost uses your hourly machine cost.
- The anomaly check notices a large rise in idle vibration; the wear watch
  notices a 25% rise in working vibration or current over 7 days. Neither
  diagnoses the cause, and a very large idle rise can look like work.
- Unsent readings are kept for up to 12 hours in RAM and lost on power-off.
- An unplugged CT reads like zero current (the burden stays on the board).
  FAULT is raised only if the machine also vibrates at working level.
- No built-in cellular. For dead zones use a 4G Wi-Fi router.
- All on-device behaviour is **[SIMULATED]** until tested on real hardware.
