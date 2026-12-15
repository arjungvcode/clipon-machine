// Synthetic physics for the adversarial accuracy tests: a lathe-like machine seen
// through the same sensors and the same measuring cadence as the firmware
// (200 ms of CT at 4 kHz, then 256 accelerometer samples at 800 Hz, 0.52 s per
// round). Pure C++17, no hardware. Used only by test_core.cpp.
#pragma once
#include <math.h>
#include <stdint.h>

#include <vector>

#include "monitor_core.h"

namespace phys {

struct Rng {
  uint64_t s = 88172645463325252ULL;
  double u() {
    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
    return (double)(s >> 11) * (1.0 / 9007199254740992.0);
  }
  double n() {  // standard normal
    const double a = u() + 1e-12, b = u();
    return sqrt(-2 * log(a)) * cos(2 * 3.14159265358979 * b);
  }
};

// What the machine does in one condition.
struct Load {
  float i_fund = 0;                 // RMS amps of the 50 Hz fundamental (0 = off)
  float h3 = 0, h5 = 0;             // VFD harmonics, fraction of the fundamental
  float mod_depth = 0, mod_hz = 0;  // load fluctuation
  float spin_mg = 0, spin_hz = 58;  // spindle/motor tone (peak mg)
  float wander = 0;                 // slow amplitude wander of the spindle tone (0.3 = +-30%)
  float chatter_mg = 0, chatter_hz = 171;  // cutting chatter tone (peak mg)
  float noise_mg = 4;               // broadband, per axis
};

struct Segment {
  double seconds;
  int truth;     // 0 OFF, 1 IDLE, 2 ACTIVE (a part swap inside production is ACTIVE)
  Load load;
  bool start;    // OFF -> ON at the start of this segment: inrush and a vibration kick
};

struct Event { double t; };  // floor shock or knock at time t

class World {
 public:
  std::vector<Segment> seg;
  std::vector<Event> shocks, knocks;
  float shock_mg = 400;     // peak of a neighbour's press, 0.4 g
  float knock_mg = 250;     // a tool dropped on the bed or a fixture clamped down
  float inrush_k = 6.0f;    // starting current / running current
  float inrush_tau = 0.6f;
  double mains_hz = 49.9;
  float apv = 42.553f;
  Rng rng;

  double duration() const {
    double d = 0;
    for (auto& s : seg) d += s.seconds;
    return d;
  }
  int index(double t) const {
    double a = 0;
    for (size_t i = 0; i < seg.size(); i++) {
      a += seg[i].seconds;
      if (t < a) return (int)i;
    }
    return (int)seg.size() - 1;
  }
  double begin(int i) const {
    double a = 0;
    for (int k = 0; k < i; k++) a += seg[k].seconds;
    return a;
  }
  int truth(double t) const { return seg[index(t)].truth; }

  // 800 CT samples (mV) starting at t0.
  void ct(double t0, uint16_t* mv) {
    const int si = index(t0);
    const Segment& sg = seg[si];
    const double ts = begin(si);
    for (int i = 0; i < 800; i++) {
      const double t = t0 + i / 4000.0;
      double a = sg.load.i_fund * 1.41421356 *
                 (1 + sg.load.mod_depth * sin(2 * 3.14159265 * sg.load.mod_hz * t));
      if (sg.start && sg.load.i_fund > 0)
        a *= 1 + (inrush_k - 1) * exp(-(t - ts) / inrush_tau);
      const double ph = 2 * 3.14159265 * mains_hz * t;
      const double cur = a * (sin(ph) + sg.load.h3 * sin(3 * ph + 0.7) + sg.load.h5 * sin(5 * ph + 1.9));
      double v = 1650 + cur / apv * 1000 + 3.0 * rng.n();
      if (v < 0) v = 0;
      if (v > 3300) v = 3300;
      mv[i] = (uint16_t)lround(v);
    }
  }

  // 256 accelerometer samples (mg) starting at t0, 800 Hz.
  void accel(double t0, float* x, float* y, float* z) {
    const int si = index(t0);
    const Segment& sg = seg[si];
    const double ts = begin(si);
    static const double wx[3] = {1.0, 0.7, 0.5};
    for (int i = 0; i < 256; i++) {
      const double t = t0 + i / 800.0;
      double base = 0, kick = 0, ev[3] = {0, 0, 0};
      if (sg.load.spin_mg > 0) {
        const double wob = 1 + sg.load.wander * sin(2 * 3.14159265 * 0.043 * t + 0.5);
        base += wob * (sg.load.spin_mg * sin(2 * 3.14159265 * sg.load.spin_hz * t) +
                       0.4 * sg.load.spin_mg * sin(2 * 3.14159265 * 2 * sg.load.spin_hz * t + 1.0));
      }
      if (sg.load.chatter_mg > 0) {
        base += sg.load.chatter_mg * (1 + 0.5 * sin(2 * 3.14159265 * 3.1 * t)) *
                sin(2 * 3.14159265 * sg.load.chatter_hz * t);
      }
      if (sg.start) kick = 250 * exp(-(t - ts) / 0.5) * rng.n();  // motor start jerk
      for (auto& e : shocks) {
        const double d = t - e.t;
        if (d >= 0 && d < 0.8) {
          const double s = shock_mg * exp(-d / 0.08) * sin(2 * 3.14159265 * 13.5 * d) +
                           0.06 * shock_mg * exp(-d / 0.02) * sin(2 * 3.14159265 * 70 * d);
          ev[0] += s; ev[1] += 0.7 * s; ev[2] += 0.9 * s;
        }
      }
      for (auto& e : knocks) {
        const double d = t - e.t;
        if (d >= 0 && d < 0.2) {
          // structural modes ring together and die within ~20 ms
          const double s = knock_mg * exp(-d / 0.006) *
                           (sin(2 * 3.14159265 * 90 * d) + 0.8 * sin(2 * 3.14159265 * 170 * d + 1) +
                            0.6 * sin(2 * 3.14159265 * 260 * d + 2));
          ev[0] += s; ev[1] += 0.8 * s; ev[2] += 0.6 * s;
        }
      }
      x[i] = (float)(wx[0] * base + kick + ev[0] + sg.load.noise_mg * rng.n());
      y[i] = (float)(wx[1] * base + 0.8 * kick + ev[1] + sg.load.noise_mg * rng.n());
      z[i] = (float)(1000 + wx[2] * base + 0.6 * kick + ev[2] + sg.load.noise_mg * rng.n());
    }
  }
};

}  // namespace phys
