# Version 2.1 board: USB powered, ESP32 ADC front-end

**Status: routed, DRC clean, never manufactured or tested.** KiCad's netlist
was checked against the intended connections, and the board passes KiCad's
design-rule check with no errors. Sixteen warnings remain: silkscreen overlaps,
plus footprints not linked to a KiCad library table. It has not been built, so
treat the first order as a prototype run of 5 boards.

| File | What it is |
|---|---|
| `clipon-v2.pdf` | the schematic, for reading |
| `clipon-v2.kicad_sch` | the schematic, for KiCad 7 or later |
| `clipon-v2.kicad_pcb` | 66 × 50 mm, 2 layers, routed (Freerouting), ground pours with stitching vias |
| `bom.csv` | parts with LCSC numbers (check stock when ordering) |
| `drc.txt` | KiCad design-rule report: 0 errors |
| `fab/gerbers-jlcpcb.zip` | Gerbers and drill files to upload |
| `fab/bom-jlcpcb.csv`, `fab/cpl-jlcpcb.csv` | JLCPCB assembly BOM and placement files |
| `gen_schematic.py` | regenerates the schematic and BOM |
| `gen_pcb.py` | regenerates the board; with `--freerouting` routes it, adds ground stitching, runs DRC and writes `fab/` |

## Front-end

| Block | Parts |
|---|---|
| USB power | USB-C, 500 mA polyfuse (F1), SMBJ5.0A TVS (D4), 470 µF bulk (C9), USBLC6 ESD on data |
| 3.3 V | AP2112K-3.3 LDO (250 mV dropout, so the fuse's drop is tolerated) |
| Analogue rail | 600 Ω ferrite bead to 3V3_ANA, 100 nF |
| CT input | 47 Ω burden across the jack (R3), 10k/10k bias from 3V3_ANA with 10 µF ‖ 100 nF, 1 kΩ + 100 nF (1.6 kHz low-pass), BAT54S clamp, to GPIO4 (ADC1) |
| Accelerometer | 4-pin JST-XH: 3V3, GND, SDA, SCL. 2.2 kΩ pull-ups, 100 Ω series, 100 nF |
| Other | RESET and BOOT buttons, LED on GPIO21, four M3 holes |

The ESP32 antenna overhangs the top board edge, as Espressif recommends; keep
the enclosure plastic there.

Note: 470 µF on VBUS is far above the USB limit for inrush capacitance. It is
fine on a USB charger, but a PC port may cut power at plug-in. Flash with a
powered hub if that happens.

## Parts not on the BOM

- SCT-013-000 current transformer (current output, 2000 turns). For a
  voltage-output CT (SCT-013-030 etc.) leave R3 off and choose "voltage output"
  in setup.
- ADXL345 (GY-291) or LIS3DH breakout with a magnet mount. On an ADXL345
  breakout tie CS to VCC and SDO to GND (address 0x53).
- 4-core shielded cable under 1 m with a JST-XH 4-pin plug. Shield to GND at
  the board end only.
- Certified 5 V charger (1 A or more), USB-C cable, plastic enclosure.

| J2 pin | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| Breakout | VCC (3V3) | GND | SDA | SCL |

## Ordering (JLCPCB)

1. Upload `fab/gerbers-jlcpcb.zip`: 2 layers, 1.6 mm, HASL lead-free.
   The ESP32 module footprint has 0.2 mm thermal vias, below the 0.3 mm
   standard hole; accept the small surcharge or delete those vias in KiCad.
2. For assembly, upload `fab/bom-jlcpcb.csv` and `fab/cpl-jlcpcb.csv`.
3. **Check every part's rotation and polarity in JLCPCB's preview.** KiCad and
   JLCPCB footprint origins differ, especially for SOT-23 parts (U3, U4, D1),
   the USB-C jack, the SMB diode D4 and the electrolytic C9 (+ side).
4. J2 (JST, through-hole) and the buttons can be assembled by JLCPCB or hand-soldered.
5. Before ordering, open the board in KiCad 7+ once and look it over. This
   layout came from an autorouter and has had no human review.

To regenerate: download Freerouting 1.9.0 from
https://github.com/freerouting/freerouting/releases and run
`python3 gen_pcb.py --freerouting freerouting-1.9.0.jar` (on a headless Linux
machine it uses `xvfb-run`).

Layout notes: D1, C2 and R4 sit near GPIO4; C6 and C7 at the module's 3V3
pin; power nets are 0.5 mm, signals 0.25 mm; 0.2 mm clearance.

## Flashing

Arduino IDE: "ESP32S3 Dev Module", **USB CDC On Boot: Enabled**. If upload does
not start: hold BOOT, tap RESET, release BOOT, upload again. Then follow
`docs/DAY1_BRINGUP.md`.
