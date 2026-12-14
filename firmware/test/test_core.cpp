// PC tests for the signal processing and state logic:
//   g++ -std=c++17 -I firmware/monitor firmware/test/test_core.cpp -o core_test && ./core_test
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "monitor_core.h"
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
  DiagInput d = {true, true, false, false, 1650, 0, 400, 1000, 2, false, true, false, true, -60};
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

int main() {
  testCtScaling();
  testRms();
  testInrushRejection();
  testSpectrum();
  testStateAndHysteresis();
  testNoCurrentButVibrating();
  testCalibrationMath();
  testDetach();
  testAnomaly();
  testRingBuffer();
  testDiagnose();
  testPower();
  puts("all core tests passed");
}
