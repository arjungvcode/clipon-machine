# CLAUDE.md — clipon-machine

## Architecture Rules (Non-Negotiable)
1. **Hardware-Agnostic Core:** All signal processing, RMS math, calibration, detach detection, ring buffer and state-machine logic lives in `firmware/monitor/monitor_core.h` and MUST compile on desktop Linux/macOS with plain `g++ -std=c++17` (no Arduino/ESP32 headers there). Peripheral code goes in `hal.h` / `hal_esp32.cpp`.
2. **ESP32 Core Portability:** Hardware drivers must compile on Arduino-ESP32 core 2.0.9 and 3.x, with differences behind `#if ESP_ARDUINO_VERSION_MAJOR >= 3`. Only 2.0.9 has been compile-checked so far.
3. **Zero-Dependency Server:** `server/` and `sim/` use the Python standard library only (no `pip install`, no Flask/FastAPI/pandas). Frontend is vanilla HTML/CSS/JS served by Python.
4. **Single Source of Truth for Pins & Constants:** `firmware/monitor/hw_config.h` holds pins and CT defaults. Cross-check against `docs/BUILD.md` (pin table), `hardware/draw_wiring.py` and `hardware/v2/gen_schematic.py` before changing any of them. CT model, burden and supply values are runtime settings (NVS); never require a code edit to change them.
5. **Simulator Parity:** Any change to the firmware-to-server JSON payload or the state set (`OFF`, `IDLE`, `ACTIVE`, `FAULT`, `DETACHED`; `OFFLINE` is server-side only) MUST be made in `firmware/monitor/`, `server/app.py` and `sim/virtual_factory.py` together. The simulator ports `monitor_core.h` logic; keep the ports in step with their tests.
6. **Hardware files are generated:** edit `hardware/v2/gen_schematic.py` / `gen_pcb.py` and regenerate; do not hand-edit `.kicad_sch` / `.kicad_pcb`.

## Verification Commands (Run Before Finishing Any Task)
- Firmware core tests:
  `g++ -std=c++17 -I firmware/monitor firmware/test/test_core.cpp -o core_test && ./core_test`
- Server tests:
  `cd server && python3 -m unittest -v`
- Simulator tests:
  `python3 -m unittest -v sim/test_sim.py`
- Smoke test (10 s): start `server/app.py` with `API_KEY`, `DASHBOARD_PASSWORD`, `DB_PATH=/tmp/smoke.db`, then
  `python3 sim/virtual_factory.py --report 2 --duration 10 --no-cli` must exit 0.
- Firmware build (when arduino-cli is available): board `esp32:esp32:esp32s3`, core 2.0.9.
- Never claim hardware verification succeeded. Mark on-board behaviour as `[SIMULATED]` until tested on a physical ESP32-S3.
