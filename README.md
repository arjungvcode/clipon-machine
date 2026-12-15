# Clip-on machine monitor

Retrofit monitor for older factory machines. A split-core current sensor and a
magnetic accelerometer on an ESP32-S3 tell OFF, IDLE (powered, not producing)
and ACTIVE apart. A small Python server shows the fleet, counts idle cost per
shift, tracks downtime reasons and alerts on Telegram or WhatsApp when a
machine sits idle in paid time.

**Status: prototype, never run on hardware.** Logic, server and simulator are
tested; the firmware compiles for ESP32-S3 on Arduino core 2.0.9 (3.x
untested). On-device behaviour is [SIMULATED] until built. The PCB is routed
and passes KiCad DRC, but has never been manufactured.

## Try it now, without hardware

```bash
cd server
API_KEY=demo-key-1234567890 DASHBOARD_PASSWORD=demopass1 \
  FACTORY_FILE=../sim/demo-factory.json IDLE_ALERT_MINUTES=2 python3 app.py
# second terminal, from the repo root:
API_KEY=demo-key-1234567890 python3 sim/virtual_factory.py
```

Open http://localhost:8000 (any user name, password `demopass1`). In the
simulator type `help`: `idle lathe`, `detach press`, `dropout cnc 120`,
`wear cnc`, `lunch`, `unplug drill`, and so on.

## What 2.2 adds

- **Accuracy engine** (firmware, `monitor_core.h`): six features per second (true RMS current,
  load variance, crest factor, and vibration in three bands from a 256-point FFT), a classifier
  trained on your own three calibration steps with a confidence figure, and asymmetric
  hysteresis (fast into ACTIVE, 30 s grace out of it, backdated so the grace costs no accuracy).
  Neighbour floor shock, VFD harmonics, part-swap pauses and motor-start surges are handled; see
  `docs/ACCURACY.md` for the measured error against the old threshold logic and the limits.
- **Physical intelligence**: setup versus unattended idle (`IDLE_SETUP`, `IDLE_ABANDONED`), a fault
  matrix (`MOTOR_STALL_JAM`, `GHOST_ACTIVE_DRY_RUN`, `TOOL_BEARING_WEAR`), part counting, and a
  measurement of every motor start (peak current, time to settle).
- **Plant side**: OEE (availability, performance against a target cycle time), micro / minor / major
  stops, energy and idle waste, an escalation ladder, two-way Telegram and WhatsApp commands
  (`/status`, `/today`, `/cost`, reply with a reason to tag a stop), a wall board (`/tv`), a phone
  page with QR labels (`/labels`), an outbound webhook, database backup, signed uploads and mDNS discovery.
- OTA images roll back unless the new firmware reaches the server.

## What 2.3 adds

- **12 machine profiles** (`docs/PROFILES.md`): CNC lathe and VMC, manual lathe or mill, mechanical
  punch press, hydraulic press, injection moulder, welder, air compressor, bandsaw or grinder,
  power loom, pump or blower, packaging conveyor. A profile sets the classifier weights, timing,
  accelerometer range and what counts as a part: strokes from impact peaks on a flywheel press, platen
  movement (not heater current) on a moulder, arc time from the mains current alone on a welder,
  dry-run cavitation on a pump, ISO 20816-3 velocity and zone for rotating machines.
- **One source**: `server/machine_profiles.json`; `tools/gen_machine_profiles.py` writes the firmware header.
- **Setup wizard** on every dashboard card (machine type, how to fit the sensors, 3-step calibration)
  and profile-native KPIs: parts and cycle against the golden cycle, Arc-On %, load duty and night-leak
  cost, ISO zone badge, idle barrel-heater waste, loom stops per hour.
- **Simulator**: `python3 sim/virtual_factory.py --profiles all`.

## Folders

| Folder | Contents |
|---|---|
| `docs/BUILD.md` | blueprint: safety, pins, CT scaling, parts, wiring, pre-power checks |
| `docs/DAY1_BRINGUP.md` | flashing, setup portal, wiring doctor, calibration |
| `docs/AUDIT.md` | what changed in 2.1 and why; core 2.x vs 3.x notes |
| `docs/ACCURACY.md` | 2.2 engine: how it decides, measured error, limits, what is still untested |
| `docs/PROFILES.md` | 2.3 machine profiles: the twelve, what each changes, wizard, limits |
| `hardware/` | breadboard wiring diagram and its generator |
| `hardware/v2/` | USB-powered PCB: schematic, routed layout, BOM, fabrication files |
| `firmware/monitor/` | ESP32-S3 firmware; `monitor_core.h` is hardware-independent |
| `firmware/test/` | PC tests for the core logic |
| `server/` | dashboard, database, alerts (Python standard library only) |
| `tools/` | `gen_machine_profiles.py`: firmware profile header from the shared JSON |
| `sim/` | virtual factory that posts to the real server |

## Tests

```bash
g++ -std=c++17 -I firmware/monitor firmware/test/test_core.cpp -o core_test && ./core_test
cd server && python3 -m unittest -v && cd ..
python3 -m unittest -v sim/test_sim.py     # about 25 s: it runs the real FFT and engine in Python
python3 -m unittest -v sim/test_profiles_sim.py sim/test_profile_machines.py   # the 12 profiles, about 40 s
python3 tools/gen_machine_profiles.py --check
```

Smoke test with the server on port 8765 and the simulator signing its uploads:

```bash
cd server && API_KEY=smokekey-0123456789abcdef DASHBOARD_PASSWORD=smokepass123 \
  DB_PATH=/tmp/smoke.db PORT=8765 python3 app.py &
python3 sim/virtual_factory.py --server http://127.0.0.1:8765 --api-key smokekey-0123456789abcdef \
  --report 2 --duration 10 --no-cli
```

Read the safety section of `docs/BUILD.md` before fitting anything to a machine.
