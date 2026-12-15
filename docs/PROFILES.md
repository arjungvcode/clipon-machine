# Machine profiles (2.3)

One monitor, twelve kinds of machine. A profile changes how the monitor reads the machine: which
sensor decides "working", what counts as a part, which faults to look for and what the dashboard
shows. Pick it once in the setup wizard; the firmware, server and simulator all read the same file.

Everything here is tested on a PC against synthetic signals. Nothing has run on a physical
ESP32-S3, so on-board behaviour is **[SIMULATED]** until it has, and every number in
`machine_profiles.json` is a starting value that nobody has tuned on a real machine.

## One source of truth

`server/machine_profiles.json` holds the 12 profiles (plus `GENERIC`, the 2.2 behaviour, which is
what a monitor uses until a profile is chosen). The firmware header is generated from it:

```bash
python3 tools/gen_machine_profiles.py          # rewrite firmware/monitor/machine_profiles.h
python3 tools/gen_machine_profiles.py --check  # fail if the header is out of date (a server test runs this)
```

Do not edit `machine_profiles.h` by hand. The generator rejects a file that has other than 12
profiles, a duplicate id, an accelerometer range other than 4/8/16 g, an unknown cycle mode,
ISO group or rule, or a negative weight.

## The twelve

| # | ID | Range | Burden | Counts | ISO group | Idle / active label | Rules |
|---|---|---|---|---|---|---|---|
| 1 | `CNC_LATHE` | ±8 g | 33 Ω | current pulses | rigid | IDLE / CUTTING | air_cut_detector |
| 2 | `CNC_VMC` | ±8 g | 33 Ω | current pulses | rigid | IDLE / CUTTING | air_cut_detector |
| 3 | `MANUAL_LATHE_MILL` | ±4 g | 47 Ω | nothing | rigid | IDLE / CUTTING | – |
| 4 | `MECHANICAL_PUNCH_PRESS` | ±16 g | 33 Ω | impacts (strokes) | – | IDLE / STROKING | flywheel_impact_primary, double_hit_watch |
| 5 | `HYDRAULIC_PRESS` | ±8 g | 33 Ω | current pulses | rigid | IDLE / PRESSING | – |
| 6 | `INJECTION_MOLDER` | ±8 g | 22 Ω | vibration pulses (platen) | – | IDLE / MOULDING | heater_trap_filter |
| 7 | `WELDER_ARC_MIG_TIG` | ±4 g | 22 Ω | arc bursts (beads) | – | ARC_OFF / ARC_ON | – |
| 8 | `AIR_COMPRESSOR` | ±8 g | 22 Ω | current pulses | rigid | UNLOADED / LOADED | night_leak_audit |
| 9 | `BANDSAW_GRINDER` | ±8 g | 47 Ω | current pulses | rigid | IDLE / CUTTING | air_cut_detector |
| 10 | `POWER_LOOM` | ±4 g | 100 Ω | stops (state rhythm) | – | STOPPED / WEAVING | – |
| 11 | `PUMP_BLOWER` | ±4 g | 47 Ω | nothing | rigid | IDLE / RUNNING | dry_run_cavitation |
| 12 | `PACKAGING_CONVEYOR` | ±4 g | 100 Ω | current pulses | flexible | IDLE / RUNNING | – |

Each profile also carries the six feature weights of the classifier (`w_i_rms`, `w_i_std`,
`w_i_crest`, `w_vib_low`, `w_vib_mid`, `w_vib_high`; a weight of 0 switches that feature off),
its timing (`idle_grace_s`, `inrush_mask_s`, `setup_knock_min_g`, `abandoned_idle_min`,
`cal_step_s`), its cycle settings (`cycle_mode`, `min_cycle_ms`, `cycle_threshold_ratio`,
`impact_min_g`), the text the wizard shows (`ct_guide`, `mounting_guide`, `cal_hint`) and the
dashboard KPI group (`kpi`).

**Burden.** The CT stays linear up to about 1414 ÷ burden amps rms (see `docs/BUILD.md`), so the
burden is a trade between resolution on a small machine (loom, conveyor: 100 Ω, about 14 A) and
headroom on a large one (welder, compressor: 22 Ω, about 64 A). Motor start surges are several
times the running current and can clip a burden chosen for the running current; the surge peak the
monitor reports for such a start is then a lower bound. Check the value against the CT you use.

## What each profile does differently

- **Injection moulder, heater trap.** Barrel heaters cycle by themselves and look like big
  current steps. The profile decides "moulding" from platen movement (a vibration pulse), not
  from current, so heater cycling with the platen still is IDLE. That idle energy is tagged
  `heater_wh` and shown as a cost ("idle barrel-heater waste"). Cycles are counted from the
  platen pulses.
- **Mechanical punch press, flywheel.** The flywheel keeps the motor current almost flat whether
  or not the press strokes, so strokes are counted from impact peaks above 1.5 g and the state is
  "stroking" while strokes keep arriving. The accelerometer is blind while the current window is
  read, so the current window shortens to 20 ms for this profile and strokes that fall into the
  remaining blind gaps are filled in from the press's own period (up to 6 in a row). Two impacts
  inside one stroke raise `DOUBLE_HIT`.
- **Welder, current only.** All vibration weights are 0 and the accelerometer is not read. Arc
  time comes from the mains current: a 200 ms window with a share *q* of arc reads
  `idle² + q·(arc² − idle²)` in RMS², so arc time is added as *q·dt* and bead edges are good to a
  few ms. The arc level is learned from whole-arc windows, so a changed welding current is
  followed. A bead is an arc of at least 1 s; flickers shorter than 300 ms are merged.
  Arc-On % is arc time over powered time.
- **Pump / blower, ISO and cavitation.** The record carries the RMS velocity and its ISO zone.
  `DRY_RUN_CAVITATION` is raised when the current falls more than 25 % below the calibrated
  working mean while the high-band vibration rises more than 40 % above it for 5 s: an impeller
  unloaded by a starved suction while bubbles collapse on it.
- **Air compressor.** States are labelled UNLOADED / LOADED. The server turns the load/unload duty
  into a percentage and puts a price on the energy used outside shift hours ("night leak ₹ per
  month"): a compressor that keeps loading at night is feeding a leak.
- **Power loom.** A stop is a drop from working to anything else; the dashboard shows stops per
  hour and splits idle time into setup and abandoned.

## ISO 20816-3 velocity

`vel_mm_s` is the RMS velocity from the 256-point FFT of the accelerometer: every bin at 10 Hz or
above contributes `V(f) = A_g · 9806.65 / (2π f)` (A in g), summed in quadrature. The zone
boundaries (A/B, B/C, C/D) are 1.4 / 2.8 / 4.5 mm/s for rigid and 2.3 / 4.5 / 7.1 mm/s for flexible
mountings (Group 2 machines). A pure 100 mg RMS sine at 50 Hz gives 3.128 mm/s against 3.122 exact
(zone C, rigid). Limits to keep in mind:

- The accelerometer is sampled at 800 Hz, so the figure covers 10 to 400 Hz. ISO 20816-3 measures
  10 to 1000 Hz, so the real value can be higher.
- ISO measures on the bearing housings. A magnet on a frame or casing reads lower or higher
  depending on the structure between the two. Treat the zone as a trend badge for one mounting
  position, not as a certified measurement.
- The accelerometer is not calibrated against a reference shaker.

Profiles with ISO group `NA` (press, moulder, welder, loom) report no zone.

## Switching the profile

Stored in NVS (`profile`). Three ways to change it, all ending in the same code:

1. The setup portal, "Machine type".
2. The serial console: `profiles` lists them, `set profile PUMP_BLOWER` switches and prints the
   ISO group, CT clamp and mounting guide.
3. The server (the wizard, or `profile` in `factory.json`): the device picks up the `profile:<ID>`
   command, which also sets the accelerometer full-scale register (ADXL345 DATA_FORMAT or
   LIS3DH CTRL_REG4) for the profile's range.

A profile change clears the stored calibration, because the old model was built for another
machine. The device reports "run the 3 calibration steps" until they are done.

## Setup wizard (dashboard)

"Setup wizard" on a machine card: pick the machine type, see where to clamp the CT, where to put
the magnet and which burden to fit, then run the three calibration steps. Each step shows the
profile's own instruction ("heaters on, platen NOT moving", "strike a steady arc") and the device's
progress; a step is ticked only on a message the device wrote after the step started. The server
decides which profile a card shows in this order: `factory.json` > the wizard's choice > what the
device reports > `GENERIC`.

API: `GET /api/profiles`, `POST /api/machines/<id>/profile` with `{"profile": "<ID>"}`.

## Simulator

```bash
python3 sim/virtual_factory.py --profiles all                      # one machine per profile
python3 sim/virtual_factory.py --profiles PUMP_BLOWER,WELDER_ARC_MIG_TIG
```

New commands: `profiles`, `profile <m> <ID>`, `spm <m> [n]` (press strokes per minute),
`leak <m>` / `noleak <m>` (compressor), `cavitate <m> [min]` (pump). `heal` clears them. A machine
told to switch profile loads that profile's factory model at once (the firmware starts
uncalibrated); the three calibration steps refine it.

## Tests

| Where | What it shows |
|---|---|
| `firmware/test/test_core.cpp` | molder ignores idle heater cycles (state error 0.00 %, all idle energy tagged heater, 10 of 10 cycles when producing); punch press at 40 / 60 / 100 SPM with flat current counts 81 of 81, 120 of 120, 200 of 200 strokes (2 to 6 % of the strokes were in blind gaps and came from the fill); welder arc-on 50.34 % against 50.26 % true with 21 of 21 beads and no accelerometer input; ISO velocity of a known sine; pump dry-run cavitation |
| `server/test_profiles.py` | the JSON and header agree, KPI tiles per profile, profile sync order, wizard endpoints, night-leak and heater costs |
| `sim/test_profiles_sim.py` | the synthetic signals carry what each profile detects |
| `sim/test_profile_machines.py` | the same four behaviours through the full simulated machine (CT waveform, FFT, classifier), all 12 profiles calibrate and run, every report passes the server validator |

## Not done or not known

- No profile has been tried on a real machine. Weights, thresholds (impact 1.5 g, cavitation
  25 % / 40 % / 5 s) and timings are starting values.
- The stroke counter assumes a steady rhythm to fill blind gaps. A press stroked by hand at an
  irregular pace will be undercounted.
- Heater-trap detection depends on the platen producing a vibration pulse the accelerometer can
  see from where the magnet sits. A moulder with a very quiet clamp may need a different position.
- On-board range switching, the portal field and the NVS migration are compiled for Arduino-ESP32
  core 2.0.9 only and untested on the board.
