# Blueprint and build guide

For the custom PCB version, see `hardware/v2/README.md`. This guide describes the
DevKit breadboard build.

## 1. System

```mermaid
flowchart LR
  CT[Split-core CT<br/>one phase core] --> ESP
  ACC[ADXL345 on magnet<br/>motor housing] -->|SPI| ESP
  ESP[ESP32-S3<br/>RMS + FFT + state] -->|Wi-Fi, JSON every 30 s| SRV[Server: SQLite + rules]
  SRV --> WEB[Web dashboard]
  SRV --> MSG[Telegram / WhatsApp]
```

| State | Rule |
|---|---|
| OFF | current below the off threshold |
| ACTIVE | vibration above the work threshold, held 20 s to bridge strokes |
| IDLE | powered, but no work vibration |
| FAULT | sensor missing, moved or unplugged, or a minute of working-level vibration with no current; never counted as idle |

## 2. Safety and the one design constraint

- **A CT only reads when it surrounds a single conductor.** Around a whole
  3-phase or live+neutral cable the fields cancel and it reads about zero.
- So most machines cannot be fitted purely from outside. The single core is
  usually reachable only in the isolator, starter or terminal box. Opening
  these is electrician work, and may matter for the machine's warranty.
  Check this at each site before promising a 2-minute install.
- A licensed electrician fits the CT with the supply isolated and locked out.
- Power the monitor from a certified USB charger. Never build your own mains supply.
- Use an insulated (plastic) enclosure and strain-relieve both cables.
- Keep the sensor, cable and magnet clear of belts, chucks and dies.

## 3. Parts for one unit

| Qty | Part | Notes |
|---|---|---|
| 1 | ESP32-S3-DevKitC-1 | any flash/PSRAM variant |
| 1 | SCT-013-030 current transformer | the **voltage output** type, 30 A : 1 V. Above 28 A running current use SCT-013-050 |
| 1 | 3.5 mm jack breakout | for the CT plug |
| 1 | ADXL345 breakout | must expose CS and SDO (SPI) |
| 2 | 10 kΩ resistor | bias divider |
| 1 | 1 kΩ, 1 MΩ, 330 Ω resistor | one each |
| 1 | 100 nF ceramic, 10 µF capacitor | one each |
| 1 | BAT54S (or two BAT85) | protects the ADC pin from start-up surges |
| 1 | LED | status |
| 1 | 6-core shielded cable, 50 cm | to the accelerometer |
| 1 | Neodymium disc or pot magnet | plus epoxy and a small potting box for the sensor |
| 1 | 5 V 1 A certified USB charger and cable | |
| 1 | Plastic enclosure (about 100 × 70 × 40 mm), cable glands | |
| 1 | Perfboard, headers, wire | breadboard is fine for bench tests only |

Tools: soldering iron, multimeter. Borrow or hire a clamp **power analyser**
for installation (see step 6). Server: any always-on PC or Raspberry Pi.

## 4. Wiring

![Wiring diagram](../hardware/wiring.svg)

| From | To |
|---|---|
| 3V3 → 10 kΩ → BIAS → 10 kΩ → GND | BIAS also has 10 µF to GND |
| CT jack sleeve | BIAS |
| CT jack tip → 1 kΩ | GPIO1 |
| GPIO1 | 100 nF to GND, 1 MΩ to GND, clamp diodes |
| BAT54S pin 1 / 2 / 3 | GND / 3V3 / GPIO1 |
| ADXL345 VCC, GND | 3V3, GND |
| ADXL345 CS, SDA, SCL, SDO | GPIO10, 11, 12, 13 |
| GPIO4 → 330 Ω → LED | GND |

Connect the cable shield to GND at the enclosure end only.

## 5. Flash and run

**Server**

```bash
cd server
cp .env.example .env      # set API_KEY, DASHBOARD_PASSWORD, shift, tariff, alerts
python3 app.py            # open http://<server-ip>:8000
```

On Windows also run `pip install tzdata`. Keep the server on the factory LAN,
or put it behind an HTTPS reverse proxy before exposing it to the internet.

**Firmware** (Arduino IDE 2)

1. Add `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
   under Preferences → Additional boards manager URLs, then install
   **esp32 by Espressif Systems**, version **2.0.9** (the version this code was
   compiled with; 3.x is untested).
2. In `firmware/monitor/`, copy `config.example.h` to `config.h` and
   `secrets.example.h` to `secrets.h`, then edit both.
3. Open `monitor.ino`, choose **ESP32S3 Dev Module**, plug into the UART port,
   upload, and open the serial monitor at 115200.

**Bench test before going near a machine**

1. CT plugged in, not clamped: `status` shows bias 1500-1800 mV, about 0 A, OFF.
2. Unplug the CT: state becomes FAULT.
3. Clamp the CT on one core of an appliance's supply using a ready-made
   line splitter (never strip a cable). Compare amps with a meter.
4. Tap the accelerometer while current flows: ACTIVE, then IDLE 20 s later.

## 6. Commissioning on each machine (about 10 minutes)

1. Mount the sensor on bare, flat metal near the tool or bearing. Note the spot.
2. Machine off: `status` should show about 0 A. If not, raise `CT_NOISE_AMPS`.
3. Motor running, not working: type `cal idle`, wait 60 s.
4. Working normally: type `cal work`, wait 60 s. The work threshold is now set.
5. Motor running idle and known healthy: type `cal base`, wait 60 s. This stores
   the vibration baseline and the sensor's orientation.
6. With the power analyser, read the power factor while idle and while working.
   Put them in `PF_IDLE` and `PF_ACTIVE` and upload again. An unloaded motor's
   power factor is often very low, so skipping this can overstate idle cost badly.

`cal clear` starts over.

## 7. Troubleshooting

| Symptom | Likely cause |
|---|---|
| FAULT all the time | ADXL345 wiring (check CS and SDO), CT unplugged, bias resistors |
| About 0 A while running | CT around the whole cable, or jaws not fully closed |
| Idle and work look the same | sensor too far from where work happens; on some machines vibration cannot separate them |
| Nothing on the dashboard | wrong `SERVER_URL` or `API_KEY`, server firewall, 5 GHz-only Wi-Fi |
| No WhatsApp message | template not approved, or number not allowed in your Meta app |

## 8. Known limits of this first version

- kWh and cost are estimates from current. Voltage and power factor are assumed,
  and one CT assumes the three phases are balanced.
- The anomaly check only notices a large rise in idle vibration (up to 750 Hz).
  It does not diagnose bearing wear or belt slip, and a very large rise can
  look like work.
- Unsent readings are kept for up to 12 hours in RAM and lost on power-off.
- No built-in cellular. For dead zones use a 4G Wi-Fi router.
- WhatsApp needs a Meta business account and an approved template. Telegram is
  much quicker for pilots.
