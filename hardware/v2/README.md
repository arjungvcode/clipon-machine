# Version 2.1 board: USB powered, ESP32 ADC front-end

**Status: schematic done, parts placed, PCB NOT routed yet.** No fabrication
files are included, and this circuit has never been built. KiCad's netlist was
checked against the intended connections; placement passes DRC apart from the
unrouted connections and silkscreen warnings.

| File | What it is |
|---|---|
| `clipon-v2.pdf` | the schematic, for reading |
| `clipon-v2.kicad_sch` | the schematic, for KiCad 7 or later |
| `clipon-v2.kicad_pcb` | 66 × 50 mm, 2 layers, parts placed, ground pours, not routed |
| `bom.csv` | parts with LCSC numbers (check stock when ordering) |
| `drc.txt` | KiCad design-rule report for the placed board |
| `gen_schematic.py` | regenerates the schematic and BOM |
| `gen_pcb.py` | regenerates the board; with `--freerouting` also routes it and writes `fab/` |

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

## Routing the board (to do)

The layout script can autoroute with Freerouting, but it was not run here.
Two options:

1. Open `clipon-v2.kicad_pcb` in KiCad 7+, route by hand (about 55 connections;
   power nets 0.5 mm), refill zones (B), run DRC, then File → Fabrication
   Outputs.
2. Or download Freerouting 1.9.0 yourself from
   https://github.com/freerouting/freerouting/releases and run
   `python3 gen_pcb.py --freerouting freerouting-1.9.0.jar`. It routes, fills
   zones, runs DRC and writes `fab/` (Gerbers, drill, `bom-jlcpcb.csv`,
   `cpl-jlcpcb.csv`).

Before ordering:

1. DRC with no errors, and no unconnected items.
2. Keep D1, C2 and R4 close to GPIO4, and C6/C7 at the module's 3V3 pin.
3. Check the J3 footprint against the datasheet of the jack you buy.
4. In JLCPCB's assembly preview, check the rotation of every IC, diode and the
   electrolytic capacitor (polarity).

## Flashing

Arduino IDE: "ESP32S3 Dev Module", **USB CDC On Boot: Enabled**. If upload does
not start: hold BOOT, tap RESET, release BOOT, upload again. Then follow
`docs/DAY1_BRINGUP.md`.
