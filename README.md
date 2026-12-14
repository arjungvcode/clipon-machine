# Clip-on machine monitor

Retrofit monitor for older factory machines: tells OFF, IDLE (powered but not
producing) and ACTIVE apart using a split-core current sensor and a magnetic
accelerometer on an ESP32-S3, then alerts when a machine sits idle during a
paid shift.

**Status: prototype. Not yet built on hardware.** The signal processing, state
logic and server have automated tests. The firmware compiles for ESP32-S3 with
Arduino core 2.0.9. It has not run on a board, and core 3.x is untested.

| Folder | Contents |
|---|---|
| `docs/BUILD.md` | blueprint: parts, wiring, safety, flashing, calibration |
| `hardware/` | breadboard wiring diagram (`wiring.svg`) and its generator |
| `hardware/v2/` | USB-powered board: schematic, BOM and notes (no PCB layout yet) |
| `firmware/monitor/` | Arduino sketch for ESP32-S3 |
| `firmware/test/` | PC tests for the core logic |
| `server/` | dashboard, database and Telegram/WhatsApp alerts (Python, no dependencies) |

## Tests

```bash
g++ -std=c++17 -I firmware/monitor firmware/test/test_core.cpp -o core_test && ./core_test
cd server && python3 -m unittest -v
```

Read the safety section of `docs/BUILD.md` before fitting anything to a machine.
