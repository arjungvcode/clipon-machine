# 2.2 accuracy engine and physical intelligence

Everything below is tested on a PC against synthetic signals. Nothing has run on a physical
ESP32-S3, so every on-board behaviour is **[SIMULATED]** until it has. The error figures are
errors on a model of a factory that this project wrote, not measurements of a real one.

## How a state is decided

Once a second the firmware builds six features from the last two 0.5 s rounds (a 200 ms
current window and a 256-sample accelerometer capture each):

| Feature | Why |
|---|---|
| `i_rms` | true RMS, so VFD harmonics count correctly (peak / sqrt 2 can be 19% off) |
| `i_std` | spread of the last 8 current windows: cutting pulses the load, a free spindle does not |
| `i_crest` | peak / RMS, a cheap harmonic indicator |
| `vib_low` (<20 Hz), `vib_mid` (20-120 Hz), `vib_high` (>120 Hz) | 256-point FFT, Hann window, per-capture DC removal (gravity) |

The three calibration steps (OFF, IDLE, ACTIVE) store the mean and spread of each feature.
Each second the classifier measures the distance to the three centroids, in units of each
feature's own spread (with a floor so a lucky quiet calibration cannot make it brittle), and
reports the winner with a **confidence 0-100**. A window that matches no calibrated condition
(a spindle speed you never calibrated) gets no vote, and `low_conf_s` / the dashboard say so.

State changes need evidence that lasts: into ACTIVE 2 s, into OFF 3 s, ACTIVE to IDLE
`grace` (default 30 s, setting `grace`). While a change is being confirmed its seconds wait in
a pending pot. If the change is confirmed they are credited to what actually happened; if the
old state returns they stay with the old state, so the 30 s grace costs no accuracy. The
first 3 s after OFF to ON are masked (motor start surge). Fast raw transitions are still
tracked for the cycle counter.

Floor shock: a window whose low band is more than 3x the work bands (and above 30 mg) is
flagged as shock; the last shock-free vibration values are held, so a neighbour's press
cannot move the features.

## Measured on the synthetic test factory (`firmware/test/test_core.cpp`)

Error is the share of the scenario's time assigned to the wrong state. "Old" is the single
threshold logic of 2.1, kept in the core as the baseline and as the fallback before calibration.

| Scenario | Engine | Old |
|---|---|---|
| 50 Hz with 30% 3rd and 5th harmonics (VFD) | 0.58% | 4.5% |
| Worn chuck free-spinning vs cutting | 0.22% | 43.9% |
| 12 s part-swap pauses inside production | 0.24% | 3.0% |
| 0.4 g neighbour press while the machine is off | 0.52% | 27.9% |
| 6x motor-start surge at every start | 1.17% | 10.1% |

All five are under the 2% target. The honest limits:

- "Free spin" is tested with a worn chuck (the spindle wanders). A spindle at a speed that was
  never calibrated cannot be classified by any method; the test asserts it is **flagged**
  (56 s of low confidence), not that it is right.
- A floor shock that arrives while the machine is *idling* is rejected by band dominance and by
  the impact detector's width check; a shock that lands exactly on a cutting burst is not
  separable and is not tested.
- The synthetic physics (ring-down shapes, noise levels, spindle tones) was chosen by us. A real
  floor will have resonances this model does not.
- Features arrive once a second (loop cadence about 0.52 s), so the shortest countable cycle is
  about 3 s, and cycle times are quantised to 1 s.

## Physical intelligence

- **Setup vs unattended idle.** Three or more tool or fixture knocks in 2 minutes while IDLE or OFF
  gives `IDLE_SETUP`. The knock detector uses the second difference of the accelerometer (a
  14 Hz floor ring shrinks about 100-fold, a 58 Hz spindle 5-fold) plus a width check. Powered idle
  with no knock and no change for 10 minutes gives `IDLE_ABANDONED`, backdated to the last sign of life.
  The server tags `IDLE_SETUP` stops as "Setup" automatically and sends an unattended alert early.
- **Fault matrix.** `MOTOR_STALL_JAM`: current at 1.5x or more of working current with vibration
  near its quiet level for 2 s. `GHOST_ACTIVE_DRY_RUN`: working-level current with idle-level
  high-band vibration for 10 s. `TOOL_BEARING_WEAR`: current up 15% **and** high-band vibration up
  25% against a slow 6 h baseline, for 10 minutes; either alone is a different job, not wear.
  Wear is judged while the machine is closest to the ACTIVE centroid (posterior at least 90%),
  not on absolute confidence, because a worn tool leaves the calibrated centroid.
- **CT unplugged.** Working vibration with no current for 60 s is a sensor FAULT (the engine
  alone would call it OFF).
- **Start-up forensics.** On every OFF to ON the 200 ms current windows give `inrush_peak_a` (the
  highest RMS window) and `ramp_duration_ms` (time until the current is within 15% of its idle
  level for two windows). A start that never settles closes after 15 s as `ramp_timeout`. The
  figure is an RMS-window peak: a 6x instantaneous surge reads as about 3.7x. Resolution is 0.5 s.
  The server keeps every start in `/api/starts`.

## Server side

OEE = availability x performance. Availability is ACTIVE time over observed paid time (faults
and unseen time are left out, not counted against the machine). Performance is
`target_cycle_s x parts / run time`, capped at 100%, and left out when no `target_cycle_s` is
configured or no part was counted (the dashboard says "availability only"). **Quality is not
measured**: there is no reject count, so it is not in the figure. Stops come from consecutive
readings, so the resolution is one 30 s record: micro under 2 minutes, minor 2-15, major over 15;
dips under 10 s are treated as part swaps.

Energy comes from the watt-hours the monitor computes with its own `volts`, `phases` and
`pf` settings (stored in the device, not on the server), priced at `tariff_per_kwh`. Power factor
is **not measured**; set it once from a clamp-meter reading.

## Security and operations

Uploads carry `X-Signature` = HMAC-SHA256(API key, body). The key is not sent. The C++ and
Python HMAC both reproduce `f2b70053...9327` for the test vector, and the C++ is checked against
RFC 4231. Until every monitor is on 2.2 the server still accepts the plain `X-Api-Key`;
set `REQUIRE_SIGNATURE=1` afterwards. OTA images roll back unless the new firmware reaches the
server within 10 minutes. The server announces `_clipon._tcp` over mDNS (UDP 5353); monitors set
to `server auto` or `http://clipon-server.local:8000` resolve it.

## Not verified

- Anything on a physical ESP32-S3: timing, noise floor, the real FFT cost, Wi-Fi, OTA rollback.
- Arduino-ESP32 core 3.x (never compiled). Core 2.0.9 compiles: 995 KB flash (75%), 214 KB RAM
  (65%). Of that RAM about 170 KB is the 12-hour outbox (1440 records), which grows with every
  field added to a record; shorten `OUTBOX_LEN` before adding many more.
- mDNS discovery, the Telegram poller, WhatsApp webhooks and the outbound webhook have only been
  run against fakes and local sockets, never against the real services or a real network.
- QR codes decode with OpenCV in the test environment; test them with a phone before printing.
