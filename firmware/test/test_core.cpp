// PC tests for the signal processing and state logic:
//   g++ -std=c++17 -I firmware/monitor firmware/test/test_core.cpp -o core_test && ./core_test
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <utility>
#include <vector>
#ifdef NDEBUG
#error "tests use assert(): do not compile with -DNDEBUG"
#endif
#include "monitor_core.h"
#include "physics.h"
using namespace mon;

static void testCtScaling() {
  // SCT-013-000 (2000 turns) with the board's 47 ohm burden
  const float apv = ctAmpsPerVolt(false, 0, 2000, 47);
  assert(fabsf(apv - 42.553f) < 0.01f);
  assert(ctAmpsPerVolt(true, 30, 2000, 47) == 30);  // SCT-013-030 ignores the burden
  assert(ctAmpsPerVolt(false, 0, 2000, 0) == 0);
  // +-1400 mV of ADC swing around the bias fits about 42 A rms
  assert(fabsf(ctMaxAmps(apv, 1400) - 42.1f) < 0.2f);
}

static void testRms() {
  // 50 Hz and 60 Hz, 200 ms windows at 4 kHz, 10 A rms on a 42.55 A/V input
  const float apv = ctAmpsPerVolt(false, 0, 2000, 47);
  static uint16_t mv[800];
  for (float hz : {50.0f, 60.0f}) {
    for (int i = 0; i < 800; i++)
      mv[i] = (uint16_t)lroundf(1650 + 10 / apv * 1000 * sqrtf(2) * sinf(2 * PI_F * hz * i / 4000));
    CurrentReading r = rmsCurrent(mv, 800, apv, 0.15f, 100, 3100);
    assert(fabsf(r.amps - 10) < 0.05f);
    assert(fabsf(r.mean_mv - 1650) < 2);
    assert(fabsf(r.p2p_mv - 2 * 332.3f) < 3);
    assert(!r.overrange);
  }
  // bias drift is removed per window
  for (auto& v : mv) v += 120;
  assert(fabsf(rmsCurrent(mv, 800, apv, 0.15f).amps - 10) < 0.05f);
  // noise floor removed
  for (auto& v : mv) v = 1650;
  assert(rmsCurrent(mv, 800, apv, 0.15f).amps == 0);
  // clipping is flagged
  for (int i = 0; i < 800; i++) mv[i] = i % 2 ? 3150 : 150;
  assert(rmsCurrent(mv, 800, apv, 0.15f, 100, 3100).overrange);
}

static void testInrushRejection() {
  Thresholds t;
  InrushFilter f(3000);
  StateDetector d(20000);
  // Switch-on: 30 A surge for 2 s with low vibration, then 6 A idle.
  // t.work_amps set, so a current-only rule would call the surge "working".
  t.work_amps = 12;
  t.work_mg = 150;
  bool settling = f.update(0, 30, t.off_amps);
  assert(settling);
  assert(d.update(0, 30, 40, true, t, !settling) == State::IDLE);
  settling = f.update(2000, 28, t.off_amps);
  assert(settling);
  assert(d.update(2000, 28, 40, true, t, !settling) == State::IDLE);
  settling = f.update(3500, 6, t.off_amps);
  assert(!settling);
  assert(d.update(3500, 6, 40, true, t, !settling) == State::IDLE);
  // Real work later is still recognised.
  assert(d.update(10000, 14, 300, true, t, !f.update(10000, 14, t.off_amps)) == State::ACTIVE);
  // Switching off and on again restarts the settle window.
  assert(!f.update(20000, 0, t.off_amps));
  assert(f.update(21000, 25, t.off_amps));
}

static void testSpectrum() {
  static float axis[FFT_N], re[FFT_N], im[FFT_N], power[FFT_N / 2];
  memset(power, 0, sizeof(power));
  // 100 mg peak at 200 Hz plus 1 g of gravity, sampled at 800 Hz
  for (int i = 0; i < FFT_N; i++) axis[i] = 1000 + 100 * sinf(2 * PI_F * 200 * i / 800.0f);
  addAxisPower(axis, re, im, power);
  Spectrum s = summarise(power, 800);
  assert(fabsf(s.total_mg - 70.7f) < 1.5f);    // RMS of a 100 mg sine
  assert(fabsf(s.band_mg[2] - 70.7f) < 1.5f);  // 120-300 Hz band
  assert(s.band_mg[0] < 1);
  assert(fabsf(s.peak_hz - 200) < 2);
}

static void testStateAndHysteresis() {
  Thresholds t;  // on 0.8 A / off 0.6 A, work 150 mg / keep 120 mg
  StateDetector d(20000);
  assert(d.update(0, 0.1f, 5, true, t) == State::OFF);
  assert(d.update(1000, 0.7f, 5, true, t) == State::OFF);   // below the on level
  assert(d.update(2000, 6, 40, true, t) == State::IDLE);
  assert(d.update(3000, 0.7f, 40, true, t) == State::IDLE); // above the off level
  assert(d.update(4000, 0.5f, 40, true, t) == State::OFF);
  assert(d.update(5000, 9, 400, true, t) == State::ACTIVE);
  assert(d.update(6000, 9, 130, true, t) == State::ACTIVE); // keep level, not start level
  assert(d.update(15000, 6, 40, true, t) == State::ACTIVE); // between strokes
  assert(d.update(27000, 6, 40, true, t) == State::IDLE);   // hold expired
  assert(d.update(28000, 6, 130, true, t) == State::IDLE);  // 130 does not start work
  assert(d.update(29000, 6, 40, false, t) == State::FAULT); // never "idle"
  // millis() wraps after 49 days
  assert(d.update(0xFFFFFF00u, 9, 400, true, t) == State::ACTIVE);
  assert(d.update(500, 6, 40, true, t) == State::ACTIVE);
}

// Vibration with no current means the CT is unplugged or off the wire.
static void testNoCurrentButVibrating() {
  Thresholds t;
  StateDetector d(20000, 60000);
  assert(d.update(0, 0, 400, true, t) == State::OFF);       // could be a neighbour
  assert(d.update(59000, 0, 5, true, t) == State::OFF);     // gap longer than hold
  for (uint32_t ms = 100000; ms < 160000; ms += 10000)
    assert(d.update(ms, 0, 400, true, t) == State::OFF);
  assert(d.update(160000, 0, 400, true, t) == State::FAULT);
  assert(d.update(170000, 0, 5, true, t) == State::FAULT);  // short gap
  assert(d.update(181000, 0, 5, true, t) == State::OFF);    // vibration really stopped
  StateDetector e(20000, 60000);
  e.update(0, 0, 400, true, t);
  assert(e.update(30000, 6, 400, true, t) == State::ACTIVE);
  assert(e.update(70000, 0, 400, true, t) == State::OFF);
  // current-only calibration (work_mg = 0) must not raise this fault
  Thresholds c = t;
  c.work_mg = 0;
  StateDetector f(20000, 60000);
  for (uint32_t ms = 0; ms < 200000; ms += 10000) assert(f.update(ms, 0, 400, true, c) == State::OFF);
}

static CalStats stats(int n, float amps, float mg, float gz = 1000) {
  CalStats s;
  const float g[3] = {0, 0, gz}, b[BANDS] = {mg / 2, mg / 2, mg / 2, mg / 2};
  for (int i = 0; i < n; i++) s.add(amps, mg, g, b);
  return s;
}

static void testCalibrationMath() {
  // Lathe: off 0.1 A, idle 4 A / 30 mg, cutting 7 A / 270 mg
  CalResult r = computeThresholds(stats(20, 0.1f, 5), stats(20, 4, 30), stats(20, 7, 270));
  assert(r.ok && r.warnings == 0);
  assert(fabsf(r.th.off_amps - 1.66f) < 0.01f);
  assert(fabsf(r.th.off_exit_amps - 1.075f) < 0.01f);
  assert(fabsf(r.th.work_mg - 90) < 0.1f);                // sqrt(30 * 270)
  assert(fabsf(r.th.work_exit_mg - 66) < 0.1f);           // 30 + 0.6 * 60
  assert(r.th.work_exit_mg > 30 && r.th.work_exit_mg < r.th.work_mg);
  assert(r.th.work_amps == 0);

  // Running thresholds on the recorded levels give the right states.
  StateDetector d;
  assert(d.update(0, 0.1f, 5, true, r.th) == State::OFF);
  assert(d.update(1000, 4, 30, true, r.th) == State::IDLE);
  assert(d.update(2000, 7, 270, true, r.th) == State::ACTIVE);

  // Vibration does not separate idle from work, current does: fall back.
  r = computeThresholds(stats(20, 0.1f, 5), stats(20, 4, 60), stats(20, 9, 65));
  assert(r.ok && (r.warnings & CAL_USES_CURRENT));
  assert(r.th.work_mg == 0 && fabsf(r.th.work_amps - 6.5f) < 0.01f);
  StateDetector e;
  assert(e.update(0, 4, 60, true, r.th) == State::IDLE);
  assert(e.update(1000, 9, 65, true, r.th) == State::ACTIVE);

  // Failures
  assert(!computeThresholds(stats(20, 0.1f, 5), stats(20, 0.2f, 30), stats(20, 7, 270)).ok);
  assert(!computeThresholds(stats(20, 0.1f, 5), stats(20, 4, 60), stats(20, 4.1f, 62)).ok);
  assert(!computeThresholds(stats(3, 0.1f, 5), stats(20, 4, 30), stats(20, 7, 270)).ok);

  // A session records only valid readings, for its duration.
  CalSession s;
  const float g[3] = {0, 0, 1000}, b[BANDS] = {1, 1, 1, 1};
  s.start(CalStep::IDLE, 1000, 20000);
  s.add(2000, true, 4, 30, g, b);
  s.add(3000, false, 40, 30, g, b);  // inrush: skipped
  s.add(4000, true, 6, 50, g, b);
  assert(s.stats().n == 2 && fabsf(s.stats().amps - 5) < 1e-4f);
  assert(!s.finished(20999) && s.finished(21000));
  assert(s.remainingMs(11000) == 10000);
}

static void testDetach() {
  const float mounted[3] = {0, 0, 1000};
  DetachDetector d(25, 20, 0.5f, 3);
  const float same[3] = {30, -20, 998};
  for (int i = 0; i < 10; i++) assert(!d.update(same, mounted));
  const float tilted[3] = {0, 707, 707};  // 45 degrees: the magnet slid round
  bool det = false;
  for (int i = 0; i < 6; i++) det = d.update(tilted, mounted);
  assert(det && d.angle() > 40);
  for (int i = 0; i < 4; i++) d.update(same, mounted);
  bool still = d.detached();
  for (int i = 0; i < 10; i++) d.update(same, mounted);
  assert(!d.detached());
  (void)still;
  // falling or hanging on the cable: no longer 1 g
  DetachDetector e(25, 20, 0.5f, 3);
  const float falling[3] = {0, 0, 150};
  for (int i = 0; i < 8; i++) e.update(falling, mounted);
  assert(e.detached());
  // a single knock does not count
  DetachDetector f(25, 20, 0.5f, 3);
  f.update(same, mounted);
  f.update(tilted, mounted);
  for (int i = 0; i < 5; i++) f.update(same, mounted);
  assert(!f.detached());
}

static void testAnomaly() {
  AnomalyDetector a(2.0f, 3);
  float base[BANDS] = {20, 20, 20, 20};
  Spectrum ok = {{22, 21, 25, 19}, 45, 50};
  Spectrum bad = {{22, 21, 90, 19}, 95, 150};
  assert(!a.update(bad, base));
  assert(!a.update(bad, base));
  assert(a.update(bad, base));
  assert(a.update(ok, base));  // stays on until it has clearly recovered
  a.update(ok, base);
  assert(!a.update(ok, base));
  float none[BANDS] = {0, 0, 0, 0};  // no baseline recorded yet
  for (int i = 0; i < 10; i++) assert(!a.update(bad, none));
}

static void testRingBuffer() {
  RingBuffer<int, 4> q;
  int v;
  assert(!q.front(v) && q.size() == 0);
  for (int i = 1; i <= 4; i++) assert(q.push(i));
  assert(!q.push(5) && !q.push(6));  // full: 1 and 2 dropped
  assert(q.size() == 4 && q.dropped() == 2);
  for (int i = 0; i < 4; i++) assert(q.at(i) == i + 3);  // chronological
  for (int want = 3; want <= 6; want++) {
    assert(q.front(v) && v == want);
    q.pop();
  }
  assert(q.size() == 0);
  q.pop();  // popping empty is harmless
  for (int i = 10; i < 30; i++) q.push(i);  // wrap round many times
  assert(q.at(0) == 26 && q.at(3) == 29);
}

static void testDiagnose() {
  DiagInput d = {true, true, false, false, 1650, 0, 400, 1000, 2, false, true, false, true, -60, false};
  uint32_t h = diagnose(d);
  assert(h == HINT_CT_ZERO_WHILE_VIBRATING);
  assert(strstr(hintText(HINT_CT_ZERO_WHILE_VIBRATING), "live and neutral"));
  d.amps = 6;
  assert(diagnose(d) == 0);
  d.accel_found = false;
  d.bias_mv = 900;
  d.rssi_dbm = -85;
  h = diagnose(d);
  assert((h & HINT_ACCEL_MISSING) && (h & HINT_BIAS_LOW) && (h & HINT_WEAK_WIFI));
  d.wifi_connected = false;
  assert(diagnose(d) & HINT_NO_WIFI);
  d = {true, true, false, false, 1650, 6, 40, 1000, 2, false, true, false, true, -60, true};
  assert(diagnose(d) == HINT_LOW_CONFIDENCE);
  for (int i = 0; i < HINT_COUNT; i++) assert(strlen(hintText(1u << i)) > 10);
}

static void testPower() {
  assert(fabsf(estimateWatts(10, 415, 3, 0.75f) - 5391) < 5);
  assert(fabsf(estimateWatts(10, 230, 1, 1.0f) - 2300) < 1);
  float g1[3] = {0, 0, 1000}, g2[3] = {0, 1000, 0};
  assert(angleDeg(g1, g1) < 0.1f);
  assert(fabsf(angleDeg(g1, g2) - 90) < 0.1f);
  assert(strcmp(stateName(State::DETACHED), "DETACHED") == 0);
}


// ---------- OEE upgrade: bands, cycles, HMAC ----------

// Builds 3 axes of n samples: gravity on z plus sines {freq, amplitude mg} on x.
static void makeAxes(float* x, float* y, float* z, int n, float sr,
                     std::initializer_list<std::pair<float, float>> tones) {
  for (int i = 0; i < n; i++) {
    float v = 0;
    for (auto t : tones) v += t.second * sinf(2 * PI_F * t.first * i / sr);
    x[i] = v;
    y[i] = 0;
    z[i] = 1000;
  }
}

static void testBandSeparation() {
  static float x[1024], y[1024], z[1024];
  const float sr = 800;  // bin width at 256 points: 3.125 Hz
  const float* axes[3] = {x, y, z};
  // floor shock: 6.25 Hz, 500 mg peak -> only the low band, gated away
  makeAxes(x, y, z, 1024, sr, {{6.25f, 500}});
  VibBands b = analyzeBands(axes, 1024, sr);
  assert(fabsf(b.low_mg - 353.6f) < 15);
  assert(b.mid_mg < 5 && b.high_mg < 5);
  assert(b.shock && b.gated_mg == 0);
  // spindle: 56.25 Hz, 200 mg -> mid band, not a shock
  makeAxes(x, y, z, 1024, sr, {{56.25f, 200}});
  b = analyzeBands(axes, 1024, sr);
  assert(fabsf(b.mid_mg - 141.4f) < 8);
  assert(b.low_mg < 5 && b.high_mg < 5);
  assert(!b.shock && fabsf(b.gated_mg - b.work_mg) < 0.01f);
  // chatter: 181.25 Hz, 100 mg -> high band
  makeAxes(x, y, z, 1024, sr, {{181.25f, 100}});
  b = analyzeBands(axes, 1024, sr);
  assert(fabsf(b.high_mg - 70.7f) < 5);
  assert(b.low_mg < 3 && b.mid_mg < 3 && !b.shock);
  // machine on a shaking floor: shock energy is only 1.5x the work energy -> still working
  makeAxes(x, y, z, 1024, sr, {{6.25f, 300}, {56.25f, 200}});
  b = analyzeBands(axes, 1024, sr);
  assert(!b.shock && b.gated_mg > 120);
  // band edges (Hann leakage reaches one bin, 3 Hz, to each side, so test two bins clear of the edge)
  makeAxes(x, y, z, 256, sr, {{15.625f, 200}});
  b = analyzeBands(axes, 256, sr);
  assert(b.low_mg > 100 && b.mid_mg < 10);
  makeAxes(x, y, z, 256, sr, {{25.0f, 200}});
  b = analyzeBands(axes, 256, sr);
  assert(b.mid_mg > 100 && b.low_mg < 10);
  makeAxes(x, y, z, 256, sr, {{112.5f, 200}});
  b = analyzeBands(axes, 256, sr);
  assert(b.mid_mg > 100 && b.high_mg < 10);
  makeAxes(x, y, z, 256, sr, {{128.125f, 200}});
  b = analyzeBands(axes, 256, sr);
  assert(b.high_mg > 100 && b.mid_mg < 10);
  // too short a capture, or no sample rate: all zero, no crash
  assert(analyzeBands(axes, 100, sr).work_mg == 0);
  assert(analyzeBands(axes, 256, 0).work_mg == 0);
  // 400 Hz sensor (LIS3DH): nothing above 200 Hz, the high band is just 120-200 Hz
  makeAxes(x, y, z, 256, 400, {{150, 200}});
  b = analyzeBands(axes, 256, 400);
  assert(b.high_mg > 100);
}

// A floor shock must not turn IDLE into ACTIVE; a real cut must.
static void testShockDoesNotMakeActive() {
  static float x[1024], y[1024], z[1024];
  const float* axes[3] = {x, y, z};
  Thresholds t;  // work_mg 150
  StateDetector d(20000);
  makeAxes(x, y, z, 1024, 800, {{6.25f, 1200}});  // violent, but low frequency
  VibBands shock = analyzeBands(axes, 1024, 800);
  assert(shock.low_mg > t.work_mg);                // the old total-energy rule would trigger
  assert(d.update(1000, 6, shock.gated_mg, true, t) == State::IDLE);
  makeAxes(x, y, z, 1024, 800, {{56.25f, 400}});
  VibBands cut = analyzeBands(axes, 1024, 800);
  assert(d.update(2000, 6, cut.gated_mg, true, t) == State::ACTIVE);
}

// Feeds a rectangular pulse train (period, width in ms) to the counter every dt ms.
struct Train { uint32_t count, last; };
static Train runTrain(CycleCounter& c, uint32_t t0, uint32_t t1, uint32_t dt, uint32_t period,
                      uint32_t width, float lo, float hi) {
  for (uint32_t t = t0; t < t1; t += dt) c.update(t, (t % period) < width ? hi : lo);
  return {c.count(), c.lastCycleMs()};
}

static void testCycleCounter() {
  {  // 12 s cycle, 4 s cut, sampled every 1.5 s like the firmware
    CycleCounter c;
    runTrain(c, 0, 300000, 1500, 12000, 4000, 2.0f, 9.0f);
    assert(c.count() >= 24 && c.count() <= 25);        // 25 cycles in 300 s, first may be missed
    assert(c.lastCycleMs() >= 10500 && c.lastCycleMs() <= 13500);
  }
  {  // fast sampling gives the exact period
    CycleCounter c;
    runTrain(c, 0, 100000, 200, 10000, 3000, 1.0f, 8.0f);
    assert(c.count() == 9);  // the pulse already running at t=0 has no known low level
    assert(c.lastCycleMs() >= 9800 && c.lastCycleMs() <= 10200);
  }
  {  // a steady-running machine has no pulses
    CycleCounter c;
    for (uint32_t t = 0; t < 120000; t += 500) c.update(t, 8.0f + 0.05f * ((t / 500) % 3));
    assert(c.count() == 0);
  }
  {  // sensor noise on a flat signal is below min_span
    CycleCounter c;
    for (uint32_t t = 0; t < 120000; t += 200) c.update(t, 5.0f + ((t / 200) % 2 ? 0.2f : -0.2f));
    assert(c.count() == 0);
  }
  {  // debounce: a one-sample glitch is not a cycle, a held pulse is
    CycleConfig cfg;
    cfg.debounce_ms = 600;
    CycleCounter c(cfg);
    for (uint32_t t = 0; t < 20000; t += 200) c.update(t, 2.0f);
    c.update(20000, 9.0f);
    for (uint32_t t = 20200; t < 40000; t += 200) c.update(t, 2.0f);
    assert(c.count() == 0);
    for (uint32_t t = 40000; t < 44000; t += 200) c.update(t, 9.0f);  // 4 s pulse
    assert(c.count() == 1);
  }
  {  // min cycle duration: two hits 1.5 s apart are one cycle
    CycleConfig cfg;
    cfg.min_cycle_ms = 3000;
    cfg.debounce_ms = 0;
    CycleCounter c(cfg);
    for (uint32_t t = 0; t < 20000; t += 100) c.update(t, 1.0f);
    uint32_t t = 20000;
    for (int hit = 0; hit < 2; hit++) {
      for (int i = 0; i < 5; i++, t += 100) c.update(t, 9.0f);   // 0.5 s hit
      for (int i = 0; i < 10; i++, t += 100) c.update(t, 1.0f);  // 1 s gap
    }
    assert(c.count() == 1);
    for (int i = 0; i < 40; i++, t += 100) c.update(t, 1.0f);
    for (int i = 0; i < 5; i++, t += 100) c.update(t, 9.0f);
    assert(c.count() == 2);
  }
  {  // adaptive: the pulse height halves, counting continues
    CycleCounter c;
    runTrain(c, 0, 200000, 500, 10000, 3000, 1.0f, 10.0f);
    const uint32_t before = c.count();
    runTrain(c, 200000, 600000, 500, 10000, 3000, 1.0f, 5.0f);
    assert(c.count() - before >= 35);  // 40 cycles; a few lost while the high level fades
  }
  {  // slow-cycle degradation shows in last_cycle_ms
    CycleCounter c;
    runTrain(c, 0, 200000, 200, 10000, 3000, 1.0f, 8.0f);
    const uint32_t fast = c.lastCycleMs();
    runTrain(c, 200000, 500000, 200, 14000, 3000, 1.0f, 8.0f);
    assert(c.lastCycleMs() > fast + 2500);
  }
  {  // powered off: pulse state cleared, a break is not a 30-minute cycle
    CycleCounter c;
    runTrain(c, 0, 60000, 200, 10000, 3000, 1.0f, 8.0f);
    for (uint32_t t = 60000; t < 1860000; t += 1000) c.update(t, 0.1f, false);
    const uint32_t n = c.count();
    runTrain(c, 1860000, 1880000, 200, 10000, 3000, 1.0f, 8.0f);
    assert(c.count() > n);
    assert(c.lastCycleMs() == 0 || c.lastCycleMs() < 20000);
  }
  {  // millis() wraps after 49 days
    CycleCounter c;
    uint32_t t = 0xFFFFFFFFu - 40000u;
    for (int i = 0; i < 400; i++, t += 200) c.update(t, ((i * 200) % 10000) < 3000 ? 8.0f : 1.0f);
    assert(c.count() >= 7);
  }
}

static bool hexIs(const uint8_t* mac, const char* want) {
  char got[65];
  static const char hex[] = "0123456789abcdef";
  for (int i = 0; i < 32; i++) { got[2 * i] = hex[mac[i] >> 4]; got[2 * i + 1] = hex[mac[i] & 15]; }
  got[64] = 0;
  return strcmp(got, want) == 0;
}

static void testHmac() {
  uint8_t mac[32];
  {  // SHA-256 known answers (FIPS 180-4)
    Sha256 s;
    s.update((const uint8_t*)"abc", 3);
    s.finish(mac);
    assert(hexIs(mac, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"));
    s.reset();
    s.finish(mac);
    assert(hexIs(mac, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"));
    // 1,000,000 x 'a' in odd-sized pieces exercises the block buffering
    s.reset();
    uint8_t chunk[137];
    memset(chunk, 'a', sizeof(chunk));
    size_t left = 1000000;
    while (left) { const size_t n = left < sizeof(chunk) ? left : sizeof(chunk); s.update(chunk, n); left -= n; }
    s.finish(mac);
    assert(hexIs(mac, "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"));
  }
  {  // RFC 4231 test case 1
    uint8_t key[20];
    memset(key, 0x0b, sizeof(key));
    hmacSha256(key, 20, (const uint8_t*)"Hi There", 8, mac);
    assert(hexIs(mac, "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7"));
  }
  {  // RFC 4231 test case 2
    hmacSha256((const uint8_t*)"Jefe", 4, (const uint8_t*)"what do ya want for nothing?", 28, mac);
    assert(hexIs(mac, "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"));
  }
  {  // RFC 4231 test case 6: key longer than the block size
    uint8_t key[131];
    memset(key, 0xaa, sizeof(key));
    const char* msg = "Test Using Larger Than Block-Size Key - Hash Key First";
    hmacSha256(key, 131, (const uint8_t*)msg, strlen(msg), mac);
    assert(hexIs(mac, "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54"));
  }
  {  // the hex helper the firmware uses, with a telemetry-shaped body
    char hex[65];
    const char* body = "{\"device\":\"press-02\",\"boot\":7,\"seq\":42}";
    hmacSha256Hex("0123456789abcdef", (const uint8_t*)body, strlen(body), hex);
    assert(strlen(hex) == 64);
    char hex2[65];
    hmacSha256Hex("0123456789abcdeg", (const uint8_t*)body, strlen(body), hex2);
    assert(strcmp(hex, hex2) != 0);  // one wrong key character changes everything
    // pinned so server/test_app.py can check the same value
    printf("  telemetry HMAC sample: %s\n", hex);
  }
}

// ======================================================================
// Accuracy engine: adversarial physics tests
// ======================================================================
//
// A synthetic lathe is run through the same measuring cadence as the firmware
// and the engine's accounted seconds per state are compared with the truth.
// The old threshold logic (StateDetector on total vibration and current, with
// thresholds from the same calibration) runs on the very same signals.

namespace {

using phys::Load;
using phys::Segment;
using phys::World;

constexpr double ROUND_S = 0.52;  // 200 ms CT + 320 ms accelerometer

Load offLoad() { Load l; l.noise_mg = 4; return l; }
Load idleLoad(float h = 0) {
  Load l; l.i_fund = 5.6f; l.h3 = l.h5 = h; l.mod_depth = 0.01f; l.mod_hz = 1.3f;
  l.spin_mg = 90; l.spin_hz = 58; l.noise_mg = 12; return l;
}
Load cutLoad(float h = 0) {
  Load l; l.i_fund = 7.9f; l.h3 = l.h5 = h; l.mod_depth = 0.10f; l.mod_hz = 2.1f;
  l.spin_mg = 130; l.spin_hz = 58; l.chatter_mg = 150; l.noise_mg = 25; return l;
}
Segment seg(double s, int truth, const Load& l, bool start = false) { return {s, truth, l, start}; }

// What the engine and the old logic learned from the same calm calibration.
struct Trained {
  FeatModel model;
  Thresholds naive;
  bool ok = false;
};

Trained calibrate(float harmonics) {
  World w;
  w.rng.s ^= 0x9e3779b97f4a7c15ULL;
  w.seg = {seg(26, 0, offLoad()), seg(26, 1, idleLoad(harmonics)), seg(26, 2, cutLoad(harmonics))};
  FeatureAggregator agg;
  FeatureStats st[3];
  CalStats ns[3];
  const float g[3] = {0, 0, 1000}, bands[BANDS] = {0, 0, 0, 0};
  for (double t = 0; t + ROUND_S <= w.duration(); t += ROUND_S) {
    const int truth = w.truth(t);
    uint16_t mv[800];
    float x[256], y[256], z[256];
    w.ct(t, mv);
    w.accel(t + 0.2, x, y, z);
    const CtWindow ct = ctWindow(mv, 800, w.apv, 0.15f, 120, 3050);
    const float* axes[3] = {x, y, z};
    const VibBands vb = analyzeBands(axes, 256, 800);
    const double into = t - w.begin(w.index(t));
    if (into > 5 && into < w.seg[w.index(t)].seconds - 1)
      ns[truth].add(ct.amps, sqrtf(vb.low_mg * vb.low_mg + vb.mid_mg * vb.mid_mg + vb.high_mg * vb.high_mg), g, bands);
    if (agg.add((uint32_t)((t + ROUND_S) * 1000), ct, vb) && into > 5 && into < w.seg[w.index(t)].seconds - 1)
      st[truth].add(agg.get());
  }
  Trained r;
  const ModelResult m = buildModel(st[0], st[1], st[2]);
  const CalResult n = computeThresholds(ns[0], ns[1], ns[2]);
  r.ok = m.ok && n.ok;
  r.model = m.model;
  r.naive = n.th;
  if (!r.ok) printf("  calibration failed: %s / %s\n", m.message, n.message);
  return r;
}

struct Outcome {
  double truth[3] = {0, 0, 0}, meas[3] = {0, 0, 0};
  double ntruth[3] = {0, 0, 0}, naive[3] = {0, 0, 0}, naive_fault = 0;
  double i_err_sum = 0, i_err_n = 0, peak_err_sum = 0;
  int low_conf_ticks = 0, ticks = 0, min_conf_steady = 100;
  double err() const {
    const double T = truth[0] + truth[1] + truth[2];
    return 0.5 * (fabs(meas[0] - truth[0]) + fabs(meas[1] - truth[1]) + fabs(meas[2] - truth[2])) / T;
  }
  double naiveErr() const {
    const double T = ntruth[0] + ntruth[1] + ntruth[2];
    return 0.5 * (fabs(naive[0] - ntruth[0]) + fabs(naive[1] - ntruth[1]) + fabs(naive[2] - ntruth[2]) + naive_fault) / T;
  }
};

// Runs the whole world through the engine and through the old logic.
Outcome run(World& w, const Trained& tr, const EngineConfig& ec = EngineConfig()) {
  Outcome o;
  FeatureAggregator agg;
  StateEngine eng(ec);
  StateDetector old(20000, 60000);
  InrushFilter inrush(3000);
  double tick_truth[3] = {0, 0, 0};
  uint32_t last_tick = 0;
  for (double t = 0; t + ROUND_S <= w.duration(); t += ROUND_S) {
    const int truth = w.truth(t + ROUND_S / 2);
    uint16_t mv[800];
    float x[256], y[256], z[256];
    w.ct(t, mv);
    w.accel(t + 0.2, x, y, z);
    const CtWindow ct = ctWindow(mv, 800, w.apv, 0.15f, 120, 3050);
    const float* axes[3] = {x, y, z};
    const VibBands vb = analyzeBands(axes, 256, 800);
    const uint32_t now = (uint32_t)((t + ROUND_S) * 1000);
    tick_truth[truth] += ROUND_S;
    o.ntruth[truth] += ROUND_S;
    // old logic: total vibration (everything above DC), current trusted after the inrush filter
    const float total = sqrtf(vb.low_mg * vb.low_mg + vb.mid_mg * vb.mid_mg + vb.high_mg * vb.high_mg);
    const bool settling = inrush.update(now, ct.amps, tr.naive.off_amps);
    const State ns = old.update(now, ct.amps, total, true, tr.naive, !settling);
    if (ns == State::FAULT) o.naive_fault += ROUND_S; else o.naive[(int)ns] += ROUND_S;
    if (agg.add(now, ct, vb)) {
      const float dt = (now - last_tick) / 1000.0f;
      last_tick = now;
      const Credit cr = eng.update(now, dt, agg.get(), tr.model, 1000.0f);
      for (int i = 0; i < 3; i++) { o.meas[i] += cr.s[i]; o.truth[i] += tick_truth[i]; tick_truth[i] = 0; }
      o.ticks++;
    }
  }
  const Credit rest = eng.flush();
  for (int i = 0; i < 3; i++) o.meas[i] += rest.s[i];
  return o;
}

void report(const char* name, const Outcome& o) {
  printf("  %-34s engine %.2f%%   old threshold logic %.1f%%\n", name, 100 * o.err(), 100 * o.naiveErr());
}

}  // namespace

// (a) 50 Hz mains with 30% 3rd and 5th harmonics from a VFD
static void testVfdHarmonics() {
  const Trained tr = calibrate(0.3f);
  assert(tr.ok);
  // the current itself: true RMS includes the harmonics (x1.086); a peak/sqrt(2) reading does not
  World w;
  w.seg = {seg(30, 0, offLoad()), seg(30, 1, [] { Load l = idleLoad(0.3f); l.mod_depth = 0; return l; }()),
           seg(30, 2, [] { Load l = cutLoad(0.3f); l.mod_depth = 0; return l; }())};
  double worst = 0, worst_peak = 1e9;
  for (double t = 31; t + ROUND_S < 90; t += ROUND_S) {
    if (fabs(t - 60) < 2) continue;
    uint16_t mv[800];
    w.ct(t, mv);
    const CtWindow c = ctWindow(mv, 800, w.apv, 0.15f, 120, 3050);
    const Load& l = w.seg[w.index(t)].load;
    const double truth = l.i_fund * sqrt(1 + l.h3 * l.h3 + l.h5 * l.h5);
    worst = fmax(worst, fabs(c.amps - truth) / truth);
    worst_peak = fmin(worst_peak, 0);  // keep the variable used below
    const double naive_peak = c.peak_amps / 1.41421356;
    worst_peak = fmax(worst_peak, fabs(naive_peak - truth) / truth);
  }
  printf("  VFD current: true RMS worst error %.2f%%, peak/sqrt2 estimate off by up to %.0f%%\n",
         100 * worst, 100 * worst_peak);
  assert(worst < 0.02);
  assert(worst_peak > 0.10);  // the naive estimate would have been wrong by more than 10%

  World w2;
  w2.rng.s ^= 12345;
  w2.seg = {seg(60, 0, offLoad()), seg(60, 1, idleLoad(0.3f)), seg(120, 2, cutLoad(0.3f)),
            seg(60, 1, idleLoad(0.3f)), seg(90, 2, cutLoad(0.3f)), seg(60, 0, offLoad())};
  const Outcome o = run(w2, tr);
  report("VFD harmonics, state time", o);
  assert(o.err() < 0.02);
}

// (b) a free-spinning lathe is not cutting, even when it shakes as hard as a light cut
static void testFreeSpinVsCutting() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  Load rough = idleLoad();  // worn chuck: the spindle tone wanders +-35% and noise is high
  rough.spin_mg = 130; rough.wander = 0.35f; rough.noise_mg = 30;
  World w;
  w.rng.s ^= 777;
  w.seg = {seg(40, 0, offLoad()), seg(70, 1, rough), seg(90, 2, cutLoad()), seg(70, 1, rough),
           seg(90, 2, cutLoad()), seg(70, 1, rough), seg(40, 0, offLoad())};
  const Outcome o = run(w, tr);
  report("free spin (worn chuck) vs cutting", o);
  assert(o.err() < 0.02);
  assert(o.naiveErr() > o.err());
}

// Honest limit: a spindle speed the calibration never saw. The engine must say
// it is unsure and say so (a long run of no-vote windows) instead of being sure.
static void testUnseenSpeedIsFlagged() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  Load fast = idleLoad();
  fast.i_fund = 6.3f; fast.spin_mg = 150; fast.spin_hz = 97; fast.noise_mg = 20;
  World w;
  w.seg = {seg(40, 1, idleLoad()), seg(60, 1, fast)};
  FeatureAggregator agg;
  StateEngine eng;
  uint32_t last = 0;
  for (double t = 0; t + ROUND_S <= w.duration(); t += ROUND_S) {
    uint16_t mv[800];
    float x[256], y[256], z[256];
    w.ct(t, mv);
    w.accel(t + 0.2, x, y, z);
    const float* axes[3] = {x, y, z};
    const CtWindow ct = ctWindow(mv, 800, w.apv, 0.15f, 120, 3050);
    const VibBands vb = analyzeBands(axes, 256, 800);
    const uint32_t now = (uint32_t)((t + ROUND_S) * 1000);
    if (agg.add(now, ct, vb)) {
      eng.update(now, (now - last) / 1000.0f, agg.get(), tr.model, 1000);
      last = now;
    }
  }
  printf("  unseen spindle speed: state %s, %.0f s flagged as matching no calibrated condition\n",
         stateName(eng.state()), eng.lowConfidenceS());
  assert(eng.lowConfidenceS() > 40);  // reported, so the dashboard can ask for a recalibration
}

// (c) 12 s part-swap pauses inside production are production
static void testPartSwapPauses() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  World w;
  w.rng.s ^= 4242;
  w.seg.push_back(seg(60, 0, offLoad()));
  for (int i = 0; i < 7; i++) {
    w.seg.push_back(seg(40, 2, cutLoad()));
    w.seg.push_back(seg(12, 2, idleLoad()));  // load/unload: spindle turning, not cutting
  }
  w.seg.push_back(seg(40, 2, cutLoad()));
  w.seg.push_back(seg(120, 1, idleLoad()));
  w.seg.push_back(seg(60, 0, offLoad()));
  const Outcome o = run(w, tr);
  report("12 s part swaps", o);
  assert(o.err() < 0.02);
  assert(o.naiveErr() > o.err());
  // the pauses really stay inside ACTIVE: ACTIVE seconds match production seconds
  assert(fabs(o.meas[2] - 8 * 40 - 7 * 12) < 0.02 * 600);
}

// (d) a neighbour's press hitting the floor at 0.4 g every 3.7 s
static void testFloorShock() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  World w;
  w.rng.s ^= 99;
  w.seg = {seg(150, 0, offLoad()), seg(150, 1, idleLoad()), seg(100, 2, cutLoad()), seg(100, 0, offLoad())};
  for (double t = 2.0; t < w.duration() - 1; t += 3.7) w.shocks.push_back({t});
  const Outcome o = run(w, tr);
  report("0.4 g floor shock, any state", o);
  assert(o.err() < 0.02);
  assert(o.naiveErr() > 0.05);  // the old logic is fooled (or raises a false FAULT)
  assert(o.naiveErr() > o.err());
}

// (e) 6x motor start-up inrush with a start-up jerk
static void testInrush() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  World w;
  w.rng.s ^= 31337;
  w.seg = {seg(40, 0, offLoad()), seg(60, 1, idleLoad(), true), seg(40, 0, offLoad()),
           seg(40, 1, idleLoad(), true), seg(80, 2, cutLoad()), seg(40, 0, offLoad()),
           seg(60, 1, idleLoad(), true), seg(40, 0, offLoad())};
  const Outcome o = run(w, tr);
  report("6x inrush at every start", o);
  assert(o.err() < 0.02);
  assert(o.naiveErr() > o.err());
}

// ======================================================================
// Physical intelligence: setup vs abandoned, fault matrix, wear
// ======================================================================

static int impactsIn(World& w, double t, bool* shock_out = nullptr, bool force_not_shock = false) {
  float x[256], y[256], z[256];
  w.accel(t, x, y, z);
  const float* axes[3] = {x, y, z};
  const VibBands vb = analyzeBands(axes, 256, 800);
  if (shock_out) *shock_out = vb.shock;
  return detectImpacts(axes, 256, 800, force_not_shock ? false : vb.shock).count;
}

static void testImpactDetector() {
  // a tool knock inside an idling machine's vibration is one impact
  World w;
  w.seg = {seg(60, 1, idleLoad())};
  w.knocks = {{10.1}};
  assert(impactsIn(w, 10.0) == 1);
  assert(impactsIn(w, 20.0) == 0);  // nothing there
  // a 0.4 g floor shock is not a knock. On a quiet machine the low band dominates...
  World f;
  f.seg = {seg(60, 0, offLoad())};
  f.shocks = {{10.1}};
  bool sh = false;
  assert(impactsIn(f, 10.0, &sh) == 0);
  assert(sh);
  // ...and even on an idling machine, where the band check cannot flag it, the long
  // low-frequency ring is invisible to the second-difference detector
  World fi;
  fi.seg = {seg(60, 1, idleLoad())};
  fi.shocks = {{10.1}};
  assert(impactsIn(fi, 10.0, nullptr, true) == 0);
  // two knocks in one window are two impacts; the same knock on an OFF machine counts too
  World two;
  two.seg = {seg(60, 0, offLoad())};
  two.knocks = {{5.05}, {5.2}};
  assert(impactsIn(two, 5.0) == 2);
  // sensor noise alone never produces impacts
  World quiet;
  quiet.seg = {seg(60, 0, offLoad())};
  int false_hits = 0;
  for (double t = 0; t < 50; t += 0.32) false_hits += impactsIn(quiet, t);
  assert(false_hits == 0);
}

static void testAttendance() {
  AttendanceTracker a;
  // idle machine, operator knocks 3 times in 40 s: changeover
  AttendResult r = a.update(1000, State::IDLE, true);
  assert(r.kind == Attend::NONE);
  a.addImpacts(10000, 1);
  a.addImpacts(25000, 1);
  assert(a.update(26000, State::IDLE, true).kind == Attend::NONE);  // two are not enough
  a.addImpacts(40000, 1);
  assert(a.update(41000, State::IDLE, true).kind == Attend::SETUP);
  assert(a.update(60000, State::OFF, true).kind == Attend::SETUP);   // machine off, still being set up
  // the knocks stop; 10 min of flatline later it is abandoned, backdated once
  assert(a.update(41000 + 130000, State::IDLE, true).kind == Attend::NONE);
  assert(a.update(60000 + 599000, State::IDLE, true).kind == Attend::NONE);  // last sign of life: 60 s
  r = a.update(60000 + 601000, State::IDLE, true);
  assert(r.kind == Attend::ABANDONED && fabsf(r.backfill_s - 600) < 1);
  r = a.update(60000 + 602000, State::IDLE, true);
  assert(r.kind == Attend::ABANDONED && r.backfill_s == 0);  // credited only once
  // a knock ends it at once
  a.addImpacts(60000 + 700000, 1);
  assert(a.update(60000 + 701000, State::IDLE, true).kind == Attend::NONE);
  // an OFF machine nobody touches is simply OFF, not abandoned
  AttendanceTracker b;
  assert(b.update(0, State::OFF, true).kind == Attend::NONE);
  assert(b.update(3600000, State::OFF, true).kind == Attend::NONE);
  // working resets the clock
  AttendanceTracker c;
  c.update(0, State::IDLE, true);
  c.update(500000, State::ACTIVE, true);
  assert(c.update(1000000, State::IDLE, true).kind == Attend::NONE);
  assert(c.update(1000000 + 601000, State::IDLE, true).kind == Attend::ABANDONED);
}

static Features feat(float amps, float istd, float lo, float mid, float high) {
  Features f = {};
  f.v[F_IRMS] = amps; f.v[F_ISTD] = istd; f.v[F_ICREST] = 1.45f;
  f.v[F_VLOW] = lo; f.v[F_VMID] = mid; f.v[F_VHIGH] = high;
  return f;
}

static void testFaultMatrix() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  const FeatModel& m = tr.model;
  {  // locked rotor: three times the working current, nothing shaking
    FaultMatrix fm;
    uint8_t fl = 0;
    for (int i = 0; i < 6; i++) fl = fm.update(1000, State::ACTIVE, false, 90, feat(24, 0.2f, 2, 6, 8), m);
    assert(fl & FLT_MOTOR_STALL_JAM);
    assert(!(fl & FLT_GHOST_ACTIVE_DRY_RUN));
    for (int i = 0; i < 4; i++) fl = fm.update(1000, State::IDLE, false, 90, feat(5.6f, 0.03f, 4, 91, 17), m);
    assert(!(fl & FLT_MOTOR_STALL_JAM));  // clears when it frees up
  }
  {  // the start-up surge is not a stall
    FaultMatrix fm;
    uint8_t fl = 0;
    for (int i = 0; i < 6; i++) fl = fm.update(1000, State::IDLE, true, 90, feat(24, 0.2f, 2, 6, 8), m);
    assert(fl == 0);
  }
  {  // a hard cut: high current WITH high vibration is not a stall
    FaultMatrix fm;
    uint8_t fl = 0;
    for (int i = 0; i < 10; i++) fl = fm.update(1000, State::ACTIVE, false, 95, feat(14, 0.6f, 9, 150, 190), m);
    assert(fl == 0);
  }
  {  // air cutting: working current, no cutting vibration, for 10 s
    FaultMatrix fm;
    uint8_t fl = 0;
    for (int i = 0; i < 9; i++) fl = fm.update(1000, State::ACTIVE, false, 60, feat(7.7f, 0.3f, 5, 100, 22), m);
    assert(!(fl & FLT_GHOST_ACTIVE_DRY_RUN));  // not yet
    for (int i = 0; i < 3; i++) fl = fm.update(1000, State::ACTIVE, false, 60, feat(7.7f, 0.3f, 5, 100, 22), m);
    assert(fl & FLT_GHOST_ACTIVE_DRY_RUN);
    for (int i = 0; i < 4; i++) fl = fm.update(1000, State::ACTIVE, false, 95, feat(7.9f, 0.4f, 9, 132, 152), m);
    assert(!(fl & FLT_GHOST_ACTIVE_DRY_RUN));  // real cutting clears it
  }
  {  // normal cutting for a long time raises nothing
    FaultMatrix fm;
    for (int i = 0; i < 600; i++)
      assert(fm.update(1000, State::ACTIVE, false, 95, feat(7.9f, 0.4f, 9, 132, 152), m) == 0);
  }
}

static void testWearDrift() {
  {  // a healthy day, then both current and vib_high creep up
    WearTracker wt;
    for (int i = 0; i < 3600; i++) assert(!wt.update(1.0f, true, 7.9f, 150));       // learn + steady hour
    bool seen = false;
    for (int i = 0; i < 3600; i++) {  // over one hour: +25% current, +45% high band
      const float k = (float)i / 3600;
      seen |= wt.update(1.0f, true, 7.9f * (1 + 0.25f * k), 150 * (1 + 0.45f * k));
    }
    assert(seen);
  }
  {  // only current drifts (a different job): no wear flag
    WearTracker wt;
    for (int i = 0; i < 3600; i++) wt.update(1.0f, true, 7.9f, 150);
    bool seen = false;
    for (int i = 0; i < 7200; i++) seen |= wt.update(1.0f, true, 7.9f * 1.3f, 150);
    assert(!seen);
  }
  {  // slow normal wander (+-5%) for 8 hours: no flag
    WearTracker wt;
    bool seen = false;
    for (int i = 0; i < 8 * 3600; i++)
      seen |= wt.update(1.0f, true, 7.9f * (1 + 0.05f * sinf(i / 900.0f)), 150 * (1 + 0.05f * sinf(i / 700.0f)));
    assert(!seen);
  }
  {  // time that is not confirmed working teaches nothing
    WearTracker wt;
    for (int i = 0; i < 5000; i++) wt.update(1.0f, false, 20, 400);
    assert(!wt.flag());
  }
}

// An unplugged CT must not hide a machine that is clearly running; floor shock must not fake one.
static void testCtMismatch() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  {  // CT unplugged: current reads zero while the spindle turns
    World w;
    w.seg = {seg(120, 1, [] { Load l = idleLoad(); l.i_fund = 0; return l; }())};
    FeatureAggregator agg;
    CtMismatch mm;
    bool fired = false;
    double first = -1;
    for (double t = 0; t + ROUND_S <= w.duration(); t += ROUND_S) {
      uint16_t mv[800];
      float x[256], y[256], z[256];
      w.ct(t, mv); w.accel(t + 0.2, x, y, z);
      const float* axes[3] = {x, y, z};
      const CtWindow ct = ctWindow(mv, 800, w.apv, 0.15f, 120, 3050);
      const VibBands vb = analyzeBands(axes, 256, 800);
      const uint32_t now = (uint32_t)((t + ROUND_S) * 1000);
      if (agg.add(now, ct, vb)) {
        const Features& f = agg.get();
        const float work = sqrtf(f.v[F_VMID] * f.v[F_VMID] + f.v[F_VHIGH] * f.v[F_VHIGH]);
        if (mm.update(now, f.v[F_IRMS] >= tr.model.on_amps, work, tr.model) && !fired) { fired = true; first = t; }
      }
    }
    assert(fired && first > 55 && first < 70);
  }
  {  // a neighbour's press for 8 minutes, machine genuinely off: never a mismatch
    World w;
    w.rng.s ^= 5;
    w.seg = {seg(480, 0, offLoad())};
    for (double t = 2.0; t < 478; t += 3.7) w.shocks.push_back({t});
    FeatureAggregator agg;
    CtMismatch mm;
    for (double t = 0; t + ROUND_S <= w.duration(); t += ROUND_S) {
      uint16_t mv[800];
      float x[256], y[256], z[256];
      w.ct(t, mv); w.accel(t + 0.2, x, y, z);
      const float* axes[3] = {x, y, z};
      const CtWindow ct = ctWindow(mv, 800, w.apv, 0.15f, 120, 3050);
      const VibBands vb = analyzeBands(axes, 256, 800);
      const uint32_t now = (uint32_t)((t + ROUND_S) * 1000);
      if (agg.add(now, ct, vb)) {
        const Features& f = agg.get();
        const float work = sqrtf(f.v[F_VMID] * f.v[F_VMID] + f.v[F_VHIGH] * f.v[F_VHIGH]);
        assert(!mm.update(now, f.v[F_IRMS] >= tr.model.on_amps, work, tr.model));
      }
    }
  }
}

// A motor-start surge (masked, so disabled) must not hide the pulses that follow it.
static void testCycleAfterInrush() {
  CycleCounter c;
  uint32_t now = 0;
  for (int i = 0; i < 3; i++) { now += 1000; c.update(now, 30.0f, false); }   // 6x surge, masked
  int counted = 0;
  for (int cyc = 0; cyc < 12; cyc++) {  // 5 s press: 2 s at 9.5 A, 3 s at 5 A
    for (int s = 0; s < 5; s++) { now += 1000; counted += c.update(now, s < 2 ? 9.5f : 5.0f, true); }
  }
  assert(counted >= 10 && counted <= 12);
  assert(c.lastCycleMs() >= 4900 && c.lastCycleMs() <= 5100);
}

// Wear must be judged on "closest to working", not on absolute confidence: a worn tool
// leaves the calibrated working centroid (confidence collapses) but is still plainly working.
static void testWearThroughTheMatrix() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  FaultMatrix fm;
  for (int i = 0; i < 1800; i++) fm.update(1000, State::ACTIVE, false, 99, feat(7.9f, 0.4f, 9, 132, 152), tr.model);
  assert(fm.flags() == 0);
  uint8_t fl = 0;
  for (int i = 0; i < 1800; i++) fl = fm.update(1000, State::ACTIVE, false, 99, feat(7.9f * 1.4f, 0.5f, 12, 150, 152 * 1.4f), tr.model);
  assert(fl & FLT_TOOL_BEARING_WEAR);
  FaultMatrix unsure;  // the engine is not sure it is working at all: no wear verdict
  for (int i = 0; i < 1800; i++) unsure.update(1000, State::ACTIVE, false, 99, feat(7.9f, 0.4f, 9, 132, 152), tr.model);
  for (int i = 0; i < 3600; i++) assert(!(unsure.update(1000, State::ACTIVE, false, 40, feat(7.9f * 1.4f, 0.5f, 12, 150, 152 * 1.4f), tr.model) & FLT_TOOL_BEARING_WEAR));
}

// Every OFF -> ON is measured: surge height and how long the current takes to settle.
static void testStartupForensics() {
  const Trained tr = calibrate(0);
  assert(tr.ok);
  auto run = [&](double inrush_k, double tau, double* peak_ratio, double* ramp_s, bool* timed_out) {
    World w;
    w.inrush_k = (float)inrush_k;
    w.inrush_tau = (float)tau;
    w.seg = {seg(20, 0, offLoad()), seg(40, 1, idleLoad(), true), seg(20, 0, offLoad())};
    StartupForensics sf;
    const float run_a = tr.model.idle_amps;
    int closed = 0;
    for (double t = 0; t + ROUND_S <= w.duration(); t += ROUND_S) {
      uint16_t mv[800];
      w.ct(t, mv);
      const CtWindow ct = ctWindow(mv, 800, w.apv, 0.15f, 120, 3050);
      closed += sf.update((uint32_t)((t + ROUND_S) * 1000), ct.amps, run_a, tr.model.on_amps, tr.model.off_amps);
    }
    assert(closed == 1 && sf.starts() == 1);
    *peak_ratio = sf.lastPeakA() / run_a;
    *ramp_s = sf.lastRampMs() / 1000.0;
    *timed_out = sf.lastTimedOut();
  };
  double pr, rs;
  bool to;
  run(6.0, 0.6, &pr, &rs, &to);   // a normal direct-on-line start
  assert(!to && pr > 3.5 && pr < 7.0 && rs > 1.0 && rs < 3.6);
  const double normal_ramp = rs, normal_peak = pr;
  printf("  start-up forensics: direct start peak %.1fx running current, ramp %.1f s\n", pr, rs);
  run(6.0, 1.8, &pr, &rs, &to);   // heavy flywheel: same surge, three times slower to run up
  assert(!to && rs > 2.0 * normal_ramp);
  printf("  start-up forensics: heavy flywheel ramp %.1f s\n", rs);
  run(3.0, 0.6, &pr, &rs, &to);   // a soft start: lower surge
  assert(!to && pr < 0.75 * normal_peak);
  {  // a start that never settles (stuck at 3x running current) times out
    StartupForensics sf;
    bool closed = false;
    for (int i = 0; i < 8; i++) sf.update(i * 520, 0.0f, 3.5f, 1.4f, 0.9f);
    for (int i = 8; i < 60 && !closed; i++) closed = sf.update(i * 520, 10.5f, 3.5f, 1.4f, 0.9f);
    assert(closed && sf.lastTimedOut() && sf.lastRampMs() == 15000 && sf.lastPeakA() > 10);
  }
  {  // a boot with the machine already running is not a start
    StartupForensics sf;
    for (int i = 0; i < 40; i++) assert(!sf.update(i * 520, 3.5f, 3.5f, 1.4f, 0.9f));
    assert(sf.starts() == 0);
  }
}

// ======================= 12 machine profiles =======================

// Replays the firmware's round: a 200 ms current window (800 samples at 4 kHz) then,
// unless the profile is CT-only, a 256-sample accelerometer capture at 800 Hz.
struct Lcg {
  uint32_t s = 12345;
  float u() { s = s * 1664525u + 1013904223u; return (s >> 8) / 16777216.0f; }
  float n() { float a = 0; for (int i = 0; i < 6; i++) a += u(); return (a - 3.0f) * 1.41f; }
};

struct Scenario {  // what the machine does; each test fills these in
  virtual float amps(double t) = 0;                         // instantaneous RMS level at t
  virtual void accel(double t0, float* x, float* y, float* z) = 0;  // 256 samples from t0
  virtual int truth(double t) { (void)t; return -1; }        // State as int, -1 = not scored
  virtual ~Scenario() {}
};

struct ProfileRig {
  int prof;
  float apv;
  Lcg rng;
  bool ct_only;
  double round_s, ct_s;
  int ct_n;
  explicit ProfileRig(const char* id) : prof(findProfile(id)) {
    assert(prof > 0);
    apv = 2000.0f / profileAt(prof).recommended_rb_ohms;
    ProfileRuntime pr;
    pr.begin(prof);
    ct_only = pr.ctOnly();
    ct_s = pr.ctWindowMs() / 1000.0;
    ct_n = (int)(ct_s * 4000);
    round_s = ct_only ? ct_s : ct_s + 0.32;
  }
  CtWindow ct(Scenario& s, double t) {
    uint16_t mv[800];
    for (int k = 0; k < ct_n; k++) {
      const double tt = t + k / 4000.0;
      const double v = 1650 + s.amps(tt) * 1.41421 / apv * 1000 * sin(2 * M_PI * 50 * tt) + 3.0 * rng.n();
      mv[k] = (uint16_t)(v < 0 ? 0 : v);
    }
    return ctWindow(mv, (size_t)ct_n, apv, 0.15f, 120, 3050);
  }
  VibBands vib(Scenario& s, double t0, float* x, float* y, float* z) {
    s.accel(t0, x, y, z);
    const float* axes[3] = {x, y, z};
    return analyzeBands(axes, 256, 800.0f, ProfileRuntime().shockRatio());
  }
  // The three calibration steps, cal_step_s each (20-60 s), the first 5 s of each dropped.
  FeatModel calibrate(Scenario* off, Scenario* idle, Scenario* active) {
    FeatureStats st[3];
    Scenario* sc[3] = {off, idle, active};
    ProfileRuntime pr;
    pr.begin(prof);
    for (int k = 0; k < 3; k++) {
      FeatureAggregator agg;
      for (double t = 0; t < profileAt(prof).cal_step_s; t += round_s) {
        const CtWindow c = ct(*sc[k], t);
        VibBands vb = {};
        float x[256], y[256], z[256];
        if (!ct_only) vb = vib(*sc[k], t + ct_s, x, y, z);
        if (agg.add((uint32_t)((t + round_s) * 1000), c, vb) && t > 5.0) st[k].add(agg.get());
      }
    }
    ModelResult r = buildModel(st[0], st[1], st[2], profileAt(prof).w, pr.relaxedModel());
    if (!r.ok) {
      printf("calibration failed (%s): %s\n", profileAt(prof).id, r.message);
      for (int k = 0; k < 3; k++) {
        printf("   step %d n=%d:", k, st[k].n);
        for (int j = 0; j < NFEAT; j++) printf(" %.2f", st[k].mean[j]);
        printf("\n");
      }
    }
    assert(r.ok);
    return r.model;
  }
  struct Out {
    double err_s = 0, scored_s = 0;
    uint32_t count = 0;
    float arc_s = 0, powered_s = 0, heater_ws = 0, idle_ws = 0;
    uint8_t flags = 0;
    State last = State::OFF;
    bool ever_active = false;
    double vel = 0;
  };
  Out run(Scenario& s, const FeatModel& m, double t0, double secs, ProfileRuntime& pr, StateEngine& eng,
          FaultMatrix& fm, FeatureAggregator& agg) {
    Out o;
    float x[256], y[256], z[256];
    uint32_t last_tick = 0;
    for (double t = t0; t + round_s <= t0 + secs + 1e-9; t += round_s) {
      const CtWindow c = ct(s, t);
      const uint32_t ct_end = (uint32_t)((t + ct_s) * 1000);
      const bool enabled = eng.powered() && !eng.masked();
      pr.onCt(ct_end, c.amps, (float)round_s, c.amps >= m.on_amps, enabled);
      VibBands vb = {};
      if (!ct_only) {
        vb = vib(s, t + ct_s, x, y, z);
        const float* axes[3] = {x, y, z};
        pr.onCapture(ct_end, (uint32_t)((t + round_s) * 1000), axes, 256, 800.0f, vb, enabled);
        o.vel = vb.vel_mm_s;
      }
      const uint32_t now = (uint32_t)((t + round_s) * 1000);
      if (!agg.add(now, c, vb)) continue;
      const float dt = last_tick ? (now - last_tick) / 1000.0f : 1.0f;
      last_tick = now;
      const Features f = agg.get();
      const Classification cl = classify(f, m);
      const float watts = 415 * 1.732f * f.v[F_IRMS] * 0.8f;
      const Credit cr = eng.update(now, dt, f, m, watts, pr.gate(now, cl, eng.powered() || f.v[F_IRMS] >= m.on_amps));
      o.idle_ws += cr.ws[1];
      fm.update((uint32_t)(dt * 1000), eng.state(), eng.masked(), 100 * eng.activeScore(), f, m);
      pr.onTick(now, dt, eng.state(), eng.masked(), eng.activeScore(), watts);
      const int tr = s.truth(t);
      if (tr >= 0) { o.scored_s += dt; if ((int)eng.state() != tr) o.err_s += dt; }
      if (eng.state() == State::ACTIVE) o.ever_active = true;
    }
    o.count = pr.count();
    o.arc_s = pr.arcS();
    o.powered_s = pr.arcs().poweredS();
    o.heater_ws = pr.heaterWs();
    o.flags = fm.flags() | pr.flags();
    o.last = eng.state();
    return o;
  }
};

struct Tools {  // engine, faults, aggregator and runtime configured from a profile
  ProfileRuntime pr;
  StateEngine eng;
  FaultMatrix fm;
  FeatureAggregator agg;
  Tools(int prof, const FeatModel& m) {
    pr.begin(prof);
    pr.setModel(m);
    eng.configure(pr.engineConfig(EngineConfig()));
    fm.configure(pr.faultConfig(FaultConfig()), WearConfig());
  }
};

static void fillTone(float* v, double t0, float rms_mg, float hz, float phase = 0) {
  for (int i = 0; i < 256; i++) v[i] += rms_mg * 1.41421f * sinf((float)(2 * M_PI * hz * (t0 + i / 800.0)) + phase);
}
static void base(float* x, float* y, float* z, Lcg& r, float noise) {
  for (int i = 0; i < 256; i++) { x[i] = 20 + noise * r.n(); y[i] = -15 + noise * r.n(); z[i] = 1000 + noise * r.n(); }
}

static void testProfileTable() {
  assert(PROFILE_COUNT == 13);
  const char* ids[12] = {"CNC_LATHE", "CNC_VMC", "MANUAL_LATHE_MILL", "MECHANICAL_PUNCH_PRESS", "HYDRAULIC_PRESS",
                         "INJECTION_MOLDER", "WELDER_ARC_MIG_TIG", "AIR_COMPRESSOR", "BANDSAW_GRINDER",
                         "POWER_LOOM", "PUMP_BLOWER", "PACKAGING_CONVEYOR"};
  for (int i = 0; i < 12; i++) {
    assert(findProfile(ids[i]) == i + 1);
    const MachineProfile& p = profileAt(i + 1);
    assert(p.accel_range_g == 4 || p.accel_range_g == 8 || p.accel_range_g == 16);
    assert(p.recommended_rb_ohms > 0 && strlen(p.mounting_guide) > 20 && p.w[0] > 0);
  }
  assert(findProfile("NOPE") == -1 && profileAt(99).id == MACHINE_PROFILES[0].id);
  assert(!strcmp(profileAt(findProfile("AIR_COMPRESSOR")).label_active, "LOADED"));
  assert(!strcmp(profileAt(findProfile("WELDER_ARC_MIG_TIG")).label_idle, "ARC_OFF"));
  assert(isoZone(1.0f, IsoGroup::RIGID) == 'A' && isoZone(2.0f, IsoGroup::RIGID) == 'B');
  assert(isoZone(4.0f, IsoGroup::RIGID) == 'C' && isoZone(5.0f, IsoGroup::RIGID) == 'D');
  assert(isoZone(4.0f, IsoGroup::FLEXIBLE) == 'B' && isoZone(9.0f, IsoGroup::NA) == '-');
}

// ---- 1. injection molder: barrel heaters switching are not production ----
struct Molder : Scenario {
  Lcg r;
  int mode = 0;          // 0 off, 1 idle with heaters cycling, 2 producing, 3 calibration-producing
  double t_prod = 0;     // when production started
  bool heater(double t) const { return fmod(t, 50.0) < 20.0; }   // 18 A bank, 20 s on / 30 s off
  bool burst(double t) const { return mode >= 2 && fmod(t - t_prod, 30.0) < 3.0; }  // open, eject, close
  bool inject(double t) const { return mode >= 2 && fmod(t - t_prod, 30.0) >= 3.0 && fmod(t - t_prod, 30.0) < 9.0; }
  float amps(double t) override {
    if (mode == 0) return 0;
    return 6.0f + (heater(t) ? 18.0f : 0) + (inject(t) ? 8.0f : 0) + (burst(t) ? 3.0f : 0);
  }
  void accel(double t0, float* x, float* y, float* z) override {
    base(x, y, z, r, 3);
    if (mode == 0) return;
    fillTone(x, t0, 15, 58.6f);   // hydraulic pump hum, always there when powered
    if (burst(t0)) { fillTone(y, t0, 300, 71.9f); fillTone(z, t0, 150, 181.3f); }
    else if (inject(t0)) fillTone(y, t0, 40, 71.9f);
  }
  int truth(double t) override { return mode == 1 ? 1 : mode == 2 ? (t - t_prod > 3 ? 2 : -1) : -1; }
};

static void testMolderHeaterTrap() {
  ProfileRig rig("INJECTION_MOLDER");
  Molder off, idle, act;
  idle.mode = 1;
  act.mode = 3;
  const FeatModel m = rig.calibrate(&off, &idle, &act);
  Molder mc;
  mc.mode = 1;
  Tools tl(rig.prof, m);
  // 10 minutes powered with the heater bank switching: current steps of 18 A, no platen movement
  ProfileRig::Out o = rig.run(mc, m, 0, 600, tl.pr, tl.eng, tl.fm, tl.agg);
  printf("  injection molder, 10 min heater cycling: state error %.2f%%, heater energy %.2f kWh of %.2f kWh idle\n",
         100 * o.err_s / o.scored_s, o.heater_ws / 3.6e6, o.idle_ws / 3.6e6);
  assert(!o.ever_active && o.count == 0);
  assert(o.err_s / o.scored_s < 0.02);
  assert(o.heater_ws > 0.9f * o.idle_ws && o.heater_ws > 0);
  // The naive rule "current above the midpoint means producing" is fooled 40% of the time.
  int naive = 0, n = 0;
  for (double t = 0; t < 600; t += 1) { n++; naive += mc.amps(t) > 0.5f * (m.idle_amps + m.active_amps); }
  assert(naive > n / 4);
  // Then real production: 30 s cycles with a platen burst each
  mc.mode = 2;
  mc.t_prod = 600;
  const float heat_before = tl.pr.heaterWs();
  o = rig.run(mc, m, 600, 300, tl.pr, tl.eng, tl.fm, tl.agg);
  printf("  injection molder, 5 min producing: state error %.2f%%, %u cycles counted (10 run)\n",
         100 * o.err_s / o.scored_s, (unsigned)o.count);
  assert(o.last == State::ACTIVE && o.err_s / o.scored_s < 0.02);
  assert(o.count >= 9 && o.count <= 10);
  assert(tl.pr.heaterWs() - heat_before < 1.0f);  // producing time is not heater waste
}

// ---- 2. mechanical punch press: strokes from impacts, current flat ----
struct Press : Scenario {
  Lcg r;
  int mode = 0;            // 0 off, 1 flywheel spinning, 2 stroking
  double start = 0, period = 1.0, stop = 1e9;
  float neighbour_mg = 0;  // floor shock from a neighbour, every 2.3 s
  std::vector<double> hits;  // stroke times
  std::vector<double> doubles;
  float amps(double t) override { (void)t; return mode ? 8.0f : 0.0f; }   // the flywheel hides the strokes
  void accel(double t0, float* x, float* y, float* z) override {
    base(x, y, z, r, 4);
    if (mode) fillTone(x, t0, 30, 25.0f);
    for (int i = 0; i < 256; i++) {
      const double t = t0 + i / 800.0;
      for (double h : hits) {
        const double d = t - h;
        if (d >= 0 && d < 0.1) {
          const float e = 2500.0f * expf((float)(-d / 0.012));
          y[i] += e * sinf((float)(2 * M_PI * 120 * d)) ;
          z[i] += 0.6f * e * sinf((float)(2 * M_PI * 310 * d));
        }
      }
      if (neighbour_mg > 0) {
        const double d = fmod(t, 2.3);
        if (d < 0.4) x[i] += neighbour_mg * expf((float)(-d / 0.08)) * sinf((float)(2 * M_PI * 13.5 * d));
      }
    }
  }
  void schedule(double from, double to, double p, Lcg& jr, double jitter, bool dbl = false) {
    for (double t = from; t < to; t += p * (1 + jitter * (jr.u() * 2 - 1))) {
      hits.push_back(t);
      if (dbl) hits.push_back(t + 0.09);  // a second hit inside the stroke
    }
  }
};

static void testPressStrokesFromImpacts() {
  ProfileRig rig("MECHANICAL_PUNCH_PRESS");
  Lcg jr;
  Press off, idle, act;
  idle.mode = act.mode = 1;
  act.mode = 2;
  act.schedule(0, 20, 1.0, jr, 0.01);
  const FeatModel m = rig.calibrate(&off, &idle, &act);
  assert(fabsf(m.active_amps - m.idle_amps) < 0.3f);  // the current really is flat
  for (double spm : {60.0, 40.0, 100.0}) {
    Press p;
    p.mode = 1;
    p.neighbour_mg = 400;                    // a 0.4 g press next door the whole time
    const double per = 60.0 / spm;
    p.schedule(15, 135, per, jr, 0.01);
    const size_t truth = p.hits.size();
    Tools tl(rig.prof, m);
    ProfileRig::Out o = rig.run(p, m, 0, 155, tl.pr, tl.eng, tl.fm, tl.agg);
    printf("  punch press %.0f SPM, flat %.1f A: %u strokes counted of %u (%u seen, %u in blind gaps)\n", spm,
           m.active_amps, (unsigned)o.count, (unsigned)truth, (unsigned)tl.pr.strokes().seen(),
           (unsigned)tl.pr.strokes().filled());
    assert(o.count == truth);
    assert(o.ever_active && o.last == State::IDLE);  // strokes stopped at 135 s: back to idle
    assert(!(o.flags & FLT_DOUBLE_HIT));
  }
  {  // every stroke continuous (no blind gap), proves the detector itself
    StrokeCounter sc(1500, 250);
    Press p;
    p.mode = 1;
    p.schedule(1, 61, 0.75, jr, 0.02);
    float x[256], y[256], z[256];
    for (double t = 0; t < 62; t += 0.32) {
      p.accel(t, x, y, z);
      const float* axes[3] = {x, y, z};
      sc.feed(axes, 256, 800, (uint32_t)(t * 1000));
    }
    assert(sc.count() == p.hits.size() && sc.filled() == 0);
  }
  {  // a second impact inside each stroke: clutch or brake fault
    Press p;
    p.mode = 1;
    p.schedule(15, 75, 1.0, jr, 0.01, true);
    Tools tl(rig.prof, m);
    ProfileRig::Out o = rig.run(p, m, 0, 80, tl.pr, tl.eng, tl.fm, tl.agg);
    assert(o.flags & FLT_DOUBLE_HIT);
  }
}

// ---- 3. welder: arc-on time from the mains current alone ----
struct Welder : Scenario {
  int mode = 0;   // 0 off, 1 powered no arc, 2 arcing (calibration), 3 scripted beads
  float arc_amps = 42.0f;
  double on_at = 0;
  std::vector<std::pair<double, double>> beads;   // [start, end)
  bool arc(double t) const {
    if (mode == 2) return true;
    for (auto& b : beads) if (t >= b.first && t < b.second) return true;
    return false;
  }
  float amps(double t) override {
    if (mode == 0 || (mode == 3 && t < on_at)) return 0;
    return arc(t) ? arc_amps : 2.5f;
  }
  void accel(double, float*, float*, float*) override { assert(!"CT-only: no accelerometer"); }
};

static void testWelderArcOnPct() {
  ProfileRig rig("WELDER_ARC_MIG_TIG");
  assert(rig.ct_only && rig.round_s < 0.25);
  Welder off, idle, arc;
  idle.mode = 1;
  arc.mode = 2;
  const FeatModel m = rig.calibrate(&off, &idle, &arc);
  Welder w;
  w.mode = 3;
  w.on_at = 10;
  Lcg r;
  double t = 15, arc_truth = 0;
  while (t < 200) {
    const double len = 1.5 + 7.0 * r.u(), gap = 1.0 + 6.0 * r.u();
    w.beads.push_back({t, t + len});
    arc_truth += len;
    t += len + gap;
  }
  w.beads.push_back({205, 205.4});   // a 0.4 s tack: arc time, but not a bead
  arc_truth += 0.4;
  Tools tl(rig.prof, m);
  ProfileRig::Out o = rig.run(w, m, 0, 215, tl.pr, tl.eng, tl.fm, tl.agg);
  const double powered_truth = 215 - 10;
  const double pct = 100 * o.arc_s / o.powered_s, pct_truth = 100 * arc_truth / powered_truth;
  printf("  welder: arc-on %.2f%% measured vs %.2f%% true, %u beads of %u, powered %.1f s of %.1f s\n", pct,
         pct_truth, (unsigned)o.count, (unsigned)(w.beads.size() - 1), o.powered_s, powered_truth);
  assert(fabs(pct - pct_truth) < 0.5);
  assert(o.count == w.beads.size() - 1);
  assert(fabs(o.powered_s - powered_truth) < 0.5);
  // Turned down to 30 A (thinner plate): the arc level is relearned, the percentage holds.
  w.arc_amps = 30.0f;
  Tools t2(rig.prof, m);
  o = rig.run(w, m, 0, 215, t2.pr, t2.eng, t2.fm, t2.agg);
  assert(fabs(100 * o.arc_s / o.powered_s - pct_truth) < 0.8 && o.count == w.beads.size() - 1);
}

// ---- 4. pump: ISO 20816-3 velocity and dry-run cavitation ----
struct Pump : Scenario {
  Lcg r;
  int mode = 0;   // 0 off, 1 idle (recirculating), 2 running, 3 cavitating
  float amps(double) override { return mode == 0 ? 0 : mode == 1 ? 4.0f : mode == 2 ? 10.0f : 6.5f; }
  void accel(double t0, float* x, float* y, float* z) override {
    base(x, y, z, r, 3);
    if (mode == 0) return;
    fillTone(x, t0, mode == 1 ? 20 : 60, 49.2f);
    const float hi = mode == 1 ? 6 : mode == 2 ? 25 : 60;   // flow noise; bubbles collapsing when cavitating
    fillTone(y, t0, hi * 0.6f, 151.6f, r.u() * 6.28f);
    fillTone(z, t0, hi * 0.6f, 233.0f, r.u() * 6.28f);
    fillTone(y, t0, hi * 0.5f, 311.0f, r.u() * 6.28f);
  }
};

static void testPumpIsoAndCavitation() {
  {  // known sine: 100 mg RMS at 50 Hz -> 3.1217 mm/s RMS, ISO zone C on a rigid mount
    float x[256] = {}, y[256] = {}, z[256] = {};
    fillTone(x, 0, 100, 50.0f);
    const float* axes[3] = {x, y, z};
    const VibBands vb = analyzeBands(axes, 256, 800);
    const float expect = 100 * 9806.65f / 1000 / (2 * (float)M_PI * 50);
    printf("  ISO 20816-3: 100 mg RMS at 50 Hz -> %.3f mm/s (exact %.3f), zone %c\n", vb.vel_mm_s, expect,
           isoZone(vb.vel_mm_s, IsoGroup::RIGID));
    assert(fabsf(vb.vel_mm_s - expect) / expect < 0.02f);
    assert(fabsf(velocityMmS(100, 50) - expect) < 1e-3f);
    assert(isoZone(vb.vel_mm_s, IsoGroup::RIGID) == 'C' && isoZone(vb.vel_mm_s, IsoGroup::FLEXIBLE) == 'B');
    // two tones add in quadrature; a 5 Hz sway is outside the 10 Hz ISO band
    float a[256] = {}, b[256] = {}, c[256] = {};
    fillTone(a, 0, 100, 25.0f);
    fillTone(b, 0, 100, 100.0f);
    fillTone(c, 0, 300, 4.6875f);
    const float* ab[3] = {a, b, x};
    const float two = analyzeBands(ab, 256, 800).vel_mm_s;
    const float ex2 = sqrtf(powf(velocityMmS(100, 25), 2) + powf(velocityMmS(100, 100), 2) + expect * expect);
    assert(fabsf(two - ex2) / ex2 < 0.03f);
    float zero[256] = {};
    const float* slow[3] = {c, zero, zero};
    assert(analyzeBands(slow, 256, 800).vel_mm_s < 0.1f * velocityMmS(300, 4.6875f));
  }
  ProfileRig rig("PUMP_BLOWER");
  Pump off, idle, run;
  idle.mode = 1;
  run.mode = 2;
  const FeatModel m = rig.calibrate(&off, &idle, &run);
  Pump p;
  Tools tl(rig.prof, m);
  p.mode = 2;
  ProfileRig::Out o = rig.run(p, m, 0, 60, tl.pr, tl.eng, tl.fm, tl.agg);
  assert(!(o.flags & FLT_DRY_RUN_CAVITATION) && o.last == State::ACTIVE);
  printf("  pump running: %.2f mm/s RMS, ISO zone %c\n", o.vel, isoZone((float)o.vel, IsoGroup::RIGID));
  p.mode = 1;
  o = rig.run(p, m, 60, 60, tl.pr, tl.eng, tl.fm, tl.agg);
  assert(!(o.flags & FLT_DRY_RUN_CAVITATION));          // low current at idle is not cavitation
  p.mode = 2;
  o = rig.run(p, m, 120, 30, tl.pr, tl.eng, tl.fm, tl.agg);
  p.mode = 3;
  o = rig.run(p, m, 150, 4, tl.pr, tl.eng, tl.fm, tl.agg);
  assert(!(o.flags & FLT_DRY_RUN_CAVITATION));          // needs 5 s
  o = rig.run(p, m, 154, 26, tl.pr, tl.eng, tl.fm, tl.agg);
  assert(o.flags & FLT_DRY_RUN_CAVITATION);
  p.mode = 2;
  o = rig.run(p, m, 180, 10, tl.pr, tl.eng, tl.fm, tl.agg);
  assert(!(o.flags & FLT_DRY_RUN_CAVITATION));          // clears when the pump primes again
  // FaultMatrix with the rule off (any other profile) never raises it
  FaultMatrix plain;
  Features f;
  for (int k = 0; k < NFEAT; k++) f.v[k] = m.c[2].mean[k];
  f.v[F_IRMS] *= 0.6f;
  f.v[F_VHIGH] *= 2.0f;
  for (int i = 0; i < 30; i++) assert(!(plain.update(1000, State::ACTIVE, false, 99, f, m) & FLT_DRY_RUN_CAVITATION));
}

#define RUN(f) do { f(); groups++; } while (0)

int main() {
  int groups = 0;
  RUN(testCtScaling);
  RUN(testRms);
  RUN(testInrushRejection);
  RUN(testSpectrum);
  RUN(testStateAndHysteresis);
  RUN(testNoCurrentButVibrating);
  RUN(testCalibrationMath);
  RUN(testDetach);
  RUN(testAnomaly);
  RUN(testRingBuffer);
  RUN(testDiagnose);
  RUN(testPower);
  RUN(testBandSeparation);
  RUN(testShockDoesNotMakeActive);
  RUN(testCycleCounter);
  RUN(testHmac);
  RUN(testVfdHarmonics);
  RUN(testFreeSpinVsCutting);
  RUN(testUnseenSpeedIsFlagged);
  RUN(testPartSwapPauses);
  RUN(testFloorShock);
  RUN(testInrush);
  RUN(testImpactDetector);
  RUN(testAttendance);
  RUN(testFaultMatrix);
  RUN(testWearDrift);
  RUN(testCtMismatch);
  RUN(testCycleAfterInrush);
  RUN(testWearThroughTheMatrix);
  RUN(testStartupForensics);
  RUN(testProfileTable);
  RUN(testMolderHeaterTrap);
  RUN(testPressStrokesFromImpacts);
  RUN(testWelderArcOnPct);
  RUN(testPumpIsoAndCavitation);
  printf("all core tests passed (%d groups)\n", groups);
}
