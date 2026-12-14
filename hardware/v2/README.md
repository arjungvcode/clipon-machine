# Version 2 board: USB powered, ADS1115

**Status: schematic only.** There is no PCB layout, Gerber or placement file
yet, and this circuit has never been built. KiCad's netlist was checked against
the intended connections. The firmware for it compiles; it has not run on hardware.

| File | What it is |
|---|---|
| `clipon-v2.pdf` | the schematic, for reading |
| `clipon-v2.kicad_sch` | the schematic, for KiCad 7 or later |
| `bom.csv` | parts with LCSC numbers (check stock when ordering) |
| `gen_schematic.py` | regenerates the two files above |

## What changed from the first BOM

| Before | Now | Why |
|---|---|---|
| HLK-PM01, MOV, screw terminal | USB-C input | no mains voltage on the board |
| 1N4148 pair across A0/A1 | 1k series resistors and BAT54S clamps to 3V3 and GND | the pair would clip real current signals |
| no way to flash | USB data with ESD protection, BOOT and RESET buttons | |
| MPU-6050 on the board | cable to an ADXL345 on the motor | the sensor must sit on the machine |
| ADC inputs unbiased | 1.65 V bias for the CT | the CT signal goes negative |

## Parts not on the BOM

- SCT-013-000 current transformer (100 A : 50 mA, the version **without** a
  built-in burden). The 30 A / 1 V version will read wrong on this board.
- ADXL345 breakout with a magnet mount.
- 6-core shielded cable, under 1 m, with a JST XH 6-pin plug. Connect the shield
  to GND at the board end only.
- Certified 5 V charger (1 A or more), USB-C cable, plastic enclosure.

Cable, J2 pin to breakout pin:

| J2 | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| ADXL345 | VCC (3V3) | GND | CS | SDA | SDO | SCL |

## Before ordering a PCB

1. Lay the board out in KiCad. Keep copper and parts away from the ESP32 antenna,
   or let the antenna overhang the edge.
2. Put each capacitor next to the pin it serves, and D1, D2 and C2 next to U2.
   Route the two USB data lines together.
3. Check the J3 footprint against the datasheet of the jack you buy. PJ-320D
   variants differ.
4. In the assembly preview, check the rotation of every IC and diode.

## Flashing

In `firmware/monitor/config.h` set `#define HW_PCB_V2 1`. In Arduino IDE choose
"ESP32S3 Dev Module" and set **USB CDC On Boot: Enabled**. If the upload does not
start, hold BOOT, tap RESET, release BOOT, and upload again.

## First checks

1. Power off, meter across R3: 33 ohm with the CT unplugged, roughly 25 ohm with
   it plugged in. No change means the jack is not making contact.
2. Plug the CT into the board **before** clamping it around a conductor.
3. Clamp one insulated phase conductor, never the whole cable. Opening a panel is
   work for an electrician (see section 2 of `docs/BUILD.md`).
4. Compare the reading from `status` with a clamp meter.

## Limits

- Reads correctly up to about 70 A rms. `status` prints a warning above that.
- An unplugged CT looks the same as zero current. The firmware raises FAULT only
  if the machine also vibrates at working level for a minute, so a neighbouring
  machine that shakes this one can cause a false FAULT.

The rest of `docs/BUILD.md` (server setup, calibration) applies unchanged.
