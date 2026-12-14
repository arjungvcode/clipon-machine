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

## Folders

| Folder | Contents |
|---|---|
| `docs/BUILD.md` | blueprint: safety, pins, CT scaling, parts, wiring, pre-power checks |
| `docs/DAY1_BRINGUP.md` | flashing, setup portal, wiring doctor, calibration |
| `docs/AUDIT.md` | what changed in 2.1 and why; core 2.x vs 3.x notes |
| `hardware/` | breadboard wiring diagram and its generator |
| `hardware/v2/` | USB-powered PCB: schematic, routed layout, BOM, fabrication files |
| `firmware/monitor/` | ESP32-S3 firmware; `monitor_core.h` is hardware-independent |
| `firmware/test/` | PC tests for the core logic |
| `server/` | dashboard, database, alerts (Python standard library only) |
| `sim/` | virtual factory that posts to the real server |

## Tests

```bash
g++ -std=c++17 -I firmware/monitor firmware/test/test_core.cpp -o core_test && ./core_test
cd server && python3 -m unittest -v && cd ..
python3 -m unittest -v sim/test_sim.py
```

Read the safety section of `docs/BUILD.md` before fitting anything to a machine.
