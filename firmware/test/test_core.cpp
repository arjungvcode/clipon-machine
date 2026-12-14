// PC test for the signal processing and state logic:
//   g++ -std=c++17 -I firmware/monitor firmware/test/test_core.cpp -o /tmp/t && /tmp/t
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "monitor_core.h"
using namespace mon;

static void testRms() {
  uint16_t mv[800];
  // 10 A RMS on a 30 A/V sensor = 0.3333 V RMS, riding on a 1650 mV bias
  for (int i = 0; i < 800; i++)
    mv[i] = (uint16_t)lroundf(1650 + 333.33f * sqrtf(2) * sinf(2 * PI_F * 50 * i / 4000));
  CurrentReading r = rmsCurrent(mv, 800, 30, 0.15f);
  assert(fabsf(r.amps - 10) < 0.05f);
  assert(fabsf(r.mean_mv - 1650) < 2);
  for (auto& v : mv) v = 1650;
  assert(rmsCurrent(mv, 800, 30, 0.15f).amps == 0);
}

// v2 board: signed differential millivolts from the ADS1115, 172 samples in 10 cycles
static void testRmsDifferential() {
  float mv[172];
  const float a_per_v = 2000.0f / 33.0f;
  for (float amps : {1.0f, 10.0f, 70.0f}) {
    const float peak = amps / a_per_v * 1000 * sqrtf(2);
    for (int i = 0; i < 172; i++) mv[i] = peak * sinf(2 * PI_F * 10 * i / 172 + 0.3f);
    CurrentReading r = rmsCurrent(mv, 172, a_per_v, 0.15f);
    assert(fabsf(r.amps - amps) < amps * 0.02f);
    assert(fabsf(r.mean_mv) < 1);
  }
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
  // Current coming back clears the history.
  StateDetector e(20000, 60000);
  e.update(0, 0, 400, true, t);
  assert(e.update(30000, 6, 400, true, t) == State::ACTIVE);
  assert(e.update(70000, 0, 400, true, t) == State::OFF);
}

static void testSpectrum() {
  static float axis[FFT_N], re[FFT_N], im[FFT_N], power[FFT_N / 2];
  memset(power, 0, sizeof(power));
  // 100 mg peak at 200 Hz plus 1 g of gravity
  for (int i = 0; i < FFT_N; i++) axis[i] = 1000 + 100 * sinf(2 * PI_F * 200 * i / 1600.0f);
  addAxisPower(axis, re, im, power);
  Spectrum s = summarise(power, 1600);
  assert(fabsf(s.total_mg - 70.7f) < 1.5f);    // RMS of a 100 mg sine
  assert(fabsf(s.band_mg[2] - 70.7f) < 1.5f);  // 120-300 Hz band
  assert(s.band_mg[0] < 1);
  assert(fabsf(s.peak_hz - 200) < 2);
}

static void testState() {
  Thresholds t;
  StateDetector d(20000);
  assert(d.update(0, 0.1f, 5, true, t) == State::OFF);
  assert(d.update(1000, 6, 40, true, t) == State::IDLE);
  assert(d.update(2000, 9, 400, true, t) == State::ACTIVE);
  assert(d.update(15000, 6, 40, true, t) == State::ACTIVE);  // between strokes
  assert(d.update(23000, 6, 40, true, t) == State::IDLE);    // hold expired
  assert(d.update(24000, 6, 40, false, t) == State::FAULT);  // never "idle"
  // millis() wraps after 49 days
  assert(d.update(0xFFFFFF00u, 9, 400, true, t) == State::ACTIVE);
  assert(d.update(500, 6, 40, true, t) == State::ACTIVE);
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

static void testPower() {
  assert(fabsf(estimateWatts(10, 415, 3, 0.75f) - 5391) < 5);
  assert(fabsf(estimateWatts(10, 230, 1, 1.0f) - 2300) < 1);
  float g1[3] = {0, 0, 1000}, g2[3] = {0, 1000, 0};
  assert(angleDeg(g1, g1) < 0.1f);
  assert(fabsf(angleDeg(g1, g2) - 90) < 0.1f);
}

int main() {
  testRms();
  testRmsDifferential();
  testNoCurrentButVibrating();
  testSpectrum();
  testState();
  testAnomaly();
  testPower();
  puts("all core tests passed");
}
