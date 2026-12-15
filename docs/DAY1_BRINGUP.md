# Day 1: bring-up, wiring doctor and calibration

About an hour for the first unit, 15 minutes after that. Everything below
marked **[SIMULATED]** has only been exercised in the simulator so far: note
what really happens and fix the docs.

## 1. Before power (10 min)

Do section 7 of `docs/BUILD.md`: no shorts, burden 47 Ω across the jack,
about 100 Ω across the CT plug, then on USB power 3V3 = 3.25–3.35 V and
**BIAS = 1.60–1.70 V before the CT is plugged in**.

## 2. Flash and set up (10 min)

1. Flash `firmware/monitor` with core 2.0.9 (BUILD.md section 8).
2. Serial monitor at 115200 shows `SETUP MODE: join Wi-Fi 'clipon-XXXX'`.
3. On a phone join that network (password `SETUP_AP_PASSWORD`, default
   `clipon-setup`). The setup page opens; if not, browse to `http://192.168.4.1/`.
4. Fill in: Wi-Fi name and password (2.4 GHz), server URL such as
   `http://192.168.1.10:8000`, the API key from `server/.env`, a machine ID
   such as `lathe-01` (match `factory.json`), and an admin password.
   Leave the CT at SCT-013-000, 2000 turns, 47 Ω unless you built otherwise.
5. Save. It restarts and prints `Wi-Fi connected: http://<ip>/`.

To get back into setup later: hold BOOT while powering up for 3 s, or type
`setup` on serial.

## 3. Wiring doctor (60 s)

Open `http://<device-ip>/` (user `admin`), or type `diag` and `i2c` on serial.
The page refreshes every 2 s and lists hints in orange. Work down this table:

| Check | Expect | If not |
|---|---|---|
| `i2c` | `0x53` (ADXL345) or `0x18`/`0x19` (LIS3DH) | cable, 3V3/GND, SDA↔SCL swapped, ADXL345 CS not at 3V3 |
| `accel.who_am_i` | `0xE5` (ADXL345) or `0x33` (LIS3DH) | wrong or fake part |
| `accel.hz` | 800 (ADXL345) or 400 (LIS3DH) | not configured: run `i2c` again |
| `accel.gravity_total_mg` lying flat | 950–1050 | loose sensor or wrong scale |
| `accel.vib_rms_mg` on a desk / tapped | under 10 / rises to 50+ | `stuck` = wiring; `overrun` = I2C too slow |
| `ct.bias_mv` | 1550–1750 | bias resistors, ferrite, 3V3_ANA |
| `ct.p2p_mv` with no current | under 30 | noise: check GND and the shield |
| `ct.amps` with no current | under 0.3 | raise the floor: `set noise 0.3` |
| `wifi.rssi` | above -75 dBm | move the unit or add an access point |
| `hints` | only "Not calibrated yet" | follow each hint's text |

**Bench current check:** run a 1–2 kW heater through a mains line splitter
(never strip a cable), clamp the CT on the splitter's single-conductor loop and
compare `ct.amps` with a clamp meter. Target within 5%. [SIMULATED]

**Fault hint check:** with current flowing, unplug the CT for a minute while
tapping the sensor: the hint "Vibration but no current" appears. [SIMULATED]

## 4. Fit to the machine

1. Electrician isolates and locks out, clamps the CT around **one** phase
   conductor with the jaws fully closed, CT **already plugged into the board**.
2. Mount the accelerometer on bare, flat metal near the spindle bearing or
   tool, on its magnet. Mark the spot with paint.
3. Power the monitor. The dashboard shows the machine within 30 s.

## 5. Three-step calibration (about 2 minutes)

From the dashboard card (Calibrate and diagnose), the device page, or by
pressing BOOT once per step. Each step records for 20 s; the LED double-blinks
meanwhile.

| Step | Machine condition | What it records |
|---|---|---|
| 1. Off | main switch off | noise floor, mounted orientation (gravity vector) |
| 2. Idle | motor running, not cutting or pressing | idle current, idle vibration, healthy baseline spectrum |
| 3. Working | normal production | working current and vibration |

After step 3 the device computes the on/off current levels and the work
vibration levels (with hysteresis), saves them, and reports for example
`saved: on 1.66 A, work 90 mg`. Possible messages:

| Message | Meaning and fix |
|---|---|
| `idle current is too close to off current` | CT around more than one conductor, jaws open, or CT range too large: check, redo |
| `vibration barely changes when working; using current instead` | accepted; works if cutting load raises current. Moving the sensor closer to the work is better |
| `idle and working look the same on both sensors` | move the sensor closer to the tool or bearing, redo all steps |
| `step failed: too few good readings` | a sensor fault during the step, or the motor was still starting: redo that step |

Then read the power factor idle and working with the power analyser and set
`set pfidle 0.2` and `set pfactive 0.8` (values from your meter).

## 6. Confirm in production

- Watch the card for a few cycles: ACTIVE while cutting, IDLE between parts.
- Tag a downtime reason on an idle event; it appears in the Pareto chart.
- Tilt the sensor by hand: DETACHED within about 3 readings. [SIMULATED]
- Unplug the router briefly: the card shows OFFLINE, then back-fills. [SIMULATED]

## 7. Troubleshooting

| Symptom | Fix |
|---|---|
| No `clipon-XXXX` network | not in setup mode: hold BOOT at power-up for 3 s |
| Setup page rejects the form | read the red message: API key 16+ chars, admin password 8+, https needs a CA certificate |
| `Upload failed: 401` on serial | API key differs from `server/.env` |
| `Upload failed: -1` | server URL, firewall, or server not running |
| DETACHED right after calibration | the magnet moved during step 1: redo all steps |
| Reset loop | serial shows the reason; the watchdog restarts after 30 s of a stuck task |

## 2.2 settings (serial `set <key> <value>`, or the setup page)

| Key | Meaning |
|---|---|
| `server` | `http://host:8000`, or `auto` to find the server over mDNS (`_clipon._tcp`) |
| `sign` | `on` (default): upload HMAC-signed, the key never leaves the device. `off`: send the plain key |
| `grace` | seconds ACTIVE must be absent before the state falls to IDLE (2-600, default 30) |
| `cycsrc` | what the part counter watches: `activity` (default), `current` (fast presses), `vibration` |
| `cycmin`, `cycdeb`, `cycspan` | shortest cycle ms, debounce ms, smallest pulse (envelope units) |

After a calibration the unit keeps six numbers per condition (mean and spread). If the dashboard
shows low classifier confidence on a machine that runs at several spindle speeds, calibrate the
ACTIVE step at the speed you use most and expect the others to be flagged, not guessed.
All of this is [SIMULATED] until a unit has run it on a real machine.
