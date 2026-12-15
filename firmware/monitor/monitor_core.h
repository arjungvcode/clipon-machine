// Hardware-independent logic: CT scaling, RMS current, inrush handling, FFT
// band energies, state detection with hysteresis, auto-calibration maths,
// detach detection, anomaly check, outage ring buffer and wiring hints.
// No Arduino or ESP-IDF includes, so it is unit tested on a PC (CLAUDE.md).
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <algorithm>

#include "machine_profiles.h"

namespace mon {

constexpr int FFT_N = 1024;  // must be a power of two
constexpr int BANDS = 4;
constexpr float BAND_EDGES_HZ[BANDS + 1] = {10, 50, 120, 300, 750};
constexpr float PI_F = 3.14159265358979f;

// Keep in step with server/app.py STATES and sim/virtual_factory.py.
// OFFLINE is decided by the server (no heartbeat), never sent by a device.
enum class State : uint8_t { OFF = 0, IDLE = 1, ACTIVE = 2, FAULT = 3, DETACHED = 4 };

inline const char* stateName(State s) {
  switch (s) {
    case State::OFF: return "OFF";
    case State::IDLE: return "IDLE";
    case State::ACTIVE: return "ACTIVE";
    case State::DETACHED: return "DETACHED";
    default: return "FAULT";
  }
}

// ---------- current ----------

// Amps of primary current per volt at the ADC.
//   current-output CT (SCT-013-000, 2000 turns) with a burden: turns / ohms
//   voltage-output CT (SCT-013-030, burden built in): its rating, e.g. 30
inline float ctAmpsPerVolt(bool voltage_output, float rated_amps_per_volt,
                           float turns, float burden_ohms) {
  if (voltage_output) return rated_amps_per_volt;
  return burden_ohms > 0 ? turns / burden_ohms : 0.0f;
}

// Largest sine RMS current that stays inside +-swing_mv around the bias.
inline float ctMaxAmps(float amps_per_volt, float swing_mv) {
  return swing_mv / 1000.0f / sqrtf(2.0f) * amps_per_volt;
}

struct CurrentReading {
  float mean_mv;   // DC bias, should sit near 1650 mV
  float amps;      // RMS amps after noise removal
  float p2p_mv;    // peak-to-peak of the window
  bool overrange;  // a sample reached the ADC limits: reading is too low
};

// Samples in millivolts covering a whole number of mains cycles (200 ms =
// 10 cycles at 50 Hz or 12 at 60 Hz). The window's own mean is removed, so a
// drifting bias does not matter.
template <typename T>
inline CurrentReading rmsCurrent(const T* mv, size_t n, float amps_per_volt,
                                 float noise_amps, float lo_mv = -1e9f,
                                 float hi_mv = 1e9f) {
  if (n == 0) return {0, 0, 0, false};
  double sum = 0, sq = 0;
  float lo = (float)mv[0], hi = (float)mv[0];
  for (size_t i = 0; i < n; i++) {
    sum += mv[i];
    if (mv[i] < lo) lo = (float)mv[i];
    if (mv[i] > hi) hi = (float)mv[i];
  }
  const double mean = sum / n;
  for (size_t i = 0; i < n; i++) {
    const double d = mv[i] - mean;
    sq += d * d;
  }
  const float raw = (float)(sqrt(sq / n) / 1000.0) * amps_per_volt;
  const float p = raw * raw - noise_amps * noise_amps;
  return {(float)mean, p > 0 ? sqrtf(p) : 0.0f, hi - lo, lo <= lo_mv || hi >= hi_mv};
}

// A motor draws several times its running current for a few seconds after
// switching on. While that settles, current is not used to decide "working",
// for calibration or for baselines. Energy still counts it: it is real.
class InrushFilter {
 public:
  explicit InrushFilter(uint32_t settle_ms = 3000) : settle_ms_(settle_ms) {}

  // Returns true while the start-up surge is settling.
  bool update(uint32_t now_ms, float amps, float on_amps) {
    const bool on = amps >= on_amps;
    if (on && !was_on_) since_ms_ = now_ms;
    was_on_ = on;
    return on && now_ms - since_ms_ < settle_ms_;
  }

 private:
  uint32_t settle_ms_, since_ms_ = 0;
  bool was_on_ = false;
};

// Real power in watts from RMS current. Power factor is NOT measured: it is
// supplied per state from a one-time reading with a power analyser.
inline float estimateWatts(float amps, float volts, int phases, float pf) {
  const float k = (phases == 3) ? 1.7320508f : 1.0f;
  return k * volts * amps * pf;
}

// ---------- vibration ----------

// In-place iterative radix-2 FFT.
inline void fft(float* re, float* im, int n) {
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
  }
  for (int len = 2; len <= n; len <<= 1) {
    const float ang = -2 * PI_F / len;
    const float wr = cosf(ang), wi = sinf(ang);
    for (int i = 0; i < n; i += len) {
      float cr = 1, ci = 0;
      for (int k = 0; k < len / 2; k++) {
        const int a = i + k, b = a + len / 2;
        const float vr = re[b] * cr - im[b] * ci;
        const float vi = re[b] * ci + im[b] * cr;
        re[b] = re[a] - vr; im[b] = im[a] - vi;
        re[a] += vr;        im[a] += vi;
        const float nr = cr * wr - ci * wi;
        ci = cr * wi + ci * wr;
        cr = nr;
      }
    }
  }
}

struct Spectrum {
  float band_mg[BANDS];  // RMS acceleration in each band
  float total_mg;        // RMS across all bands
  float peak_hz;         // strongest frequency in range
};

// Adds the power spectrum of one axis (values in mg) into power[0..FFT_N/2).
// re and im are caller-owned scratch buffers of FFT_N floats.
inline void addAxisPower(const float* axis_mg, float* re, float* im, float* power) {
  double mean = 0;
  for (int i = 0; i < FFT_N; i++) mean += axis_mg[i];
  mean /= FFT_N;  // removes gravity
  for (int i = 0; i < FFT_N; i++) {
    const float w = 0.5f - 0.5f * cosf(2 * PI_F * i / FFT_N);  // Hann
    re[i] = (axis_mg[i] - (float)mean) * w;
    im[i] = 0;
  }
  fft(re, im, FFT_N);
  // One-sided, scaled so that the sum over bins equals the mean square.
  const float scale = 2.0f / ((float)FFT_N * FFT_N * 0.375f);  // 0.375 = mean(w^2)
  for (int i = 1; i < FFT_N / 2; i++) power[i] += (re[i] * re[i] + im[i] * im[i]) * scale;
}

// Bands above the Nyquist frequency (sample_hz / 2) simply stay empty.
inline Spectrum summarise(const float* power, float sample_hz) {
  Spectrum s = {};
  float total = 0, peak = 0;
  const float bin_hz = sample_hz / FFT_N;
  for (int i = 1; i < FFT_N / 2; i++) {
    const float f = i * bin_hz;
    for (int b = 0; b < BANDS; b++) {
      if (f >= BAND_EDGES_HZ[b] && f < BAND_EDGES_HZ[b + 1]) {
        s.band_mg[b] += power[i];
        total += power[i];
        if (power[i] > peak) { peak = power[i]; s.peak_hz = f; }
      }
    }
  }
  for (int b = 0; b < BANDS; b++) s.band_mg[b] = sqrtf(s.band_mg[b]);
  s.total_mg = sqrtf(total);
  return s;
}

inline float norm3(const float a[3]) { return sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

// Angle between two gravity vectors.
inline float angleDeg(const float a[3], const float b[3]) {
  const float na = norm3(a), nb = norm3(b);
  if (na < 1 || nb < 1) return 180;
  float c = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (na * nb);
  if (c > 1) c = 1;
  if (c < -1) c = -1;
  return acosf(c) * 180.0f / PI_F;
}

// Low-pass filters the measured gravity vector and compares it with the
// mounted orientation saved at calibration. A magnet that slid, fell off or
// hangs on its cable tilts the sensor or stops it reading 1 g.
class DetachDetector {
 public:
  DetachDetector(float limit_deg = 25, float release_deg = 20, float alpha = 0.3f,
                 int need = 3)
      : limit_(limit_deg), release_(release_deg), alpha_(alpha), need_(need) {}

  bool update(const float g_mg[3], const float mounted_mg[3]) {
    if (!has_) {
      memcpy(filt_, g_mg, sizeof(filt_));
      has_ = true;
    } else {
      for (int i = 0; i < 3; i++) filt_[i] += alpha_ * (g_mg[i] - filt_[i]);
    }
    const float mag = norm3(filt_);
    angle_ = angleDeg(filt_, mounted_mg);
    const bool one_g = mag > 600 && mag < 1400;
    if (!one_g || angle_ > limit_) {
      if (count_ < need_) count_++;
    } else if (angle_ < release_ && count_ > 0) {
      count_--;
    }
    if (count_ >= need_) detached_ = true;
    if (count_ == 0) detached_ = false;
    return detached_;
  }

  float angle() const { return angle_; }
  bool detached() const { return detached_; }
  void reset() { has_ = detached_ = false; count_ = 0; angle_ = 0; }

 private:
  float limit_, release_, alpha_;
  int need_, count_ = 0;
  float filt_[3] = {0, 0, 0}, angle_ = 0;
  bool has_ = false, detached_ = false;
};

// ---------- state detection ----------

// Two levels per sensor give hysteresis: a machine hovering on one threshold
// does not flicker between states.
struct Thresholds {
  float off_amps = 0.8f;       // switches on at or above this
  float off_exit_amps = 0.6f;  // and back off below this
  float work_mg = 150.0f;      // vibration that starts "working"
  float work_exit_mg = 120.0f; // vibration that keeps it working
  float work_amps = 0.0f;      // > 0: current must also reach this to be work
};

// hold_ms keeps ACTIVE alive between press strokes or short tool changes.
// Working-level vibration with no current for mismatch_ms is a FAULT: the CT
// is probably unplugged, off the wire or around live and neutral together.
class StateDetector {
 public:
  explicit StateDetector(uint32_t hold_ms = 20000, uint32_t mismatch_ms = 60000)
      : hold_ms_(hold_ms), mismatch_ms_(mismatch_ms) {}

  // current_trusted = false during motor inrush: work is judged on vibration.
  State update(uint32_t now_ms, float amps, float vib_mg, bool sensors_ok,
               const Thresholds& t, bool current_trusted = true) {
    if (!sensors_ok) { reset(); return State::FAULT; }
    powered_ = amps >= (powered_ ? t.off_exit_amps : t.off_amps);
    if (!powered_) {
      has_work_ = false;
      if (t.work_mg > 0 && vib_mg >= t.work_mg) {
        if (!shaking_) shake_since_ms_ = now_ms;
        shaking_ = true;
        shake_last_ms_ = now_ms;
      } else if (shaking_ && now_ms - shake_last_ms_ > hold_ms_) {
        shaking_ = false;
      }
      return shaking_ && now_ms - shake_since_ms_ >= mismatch_ms_ ? State::FAULT
                                                                  : State::OFF;
    }
    shaking_ = false;
    const float vib_needed = has_work_ ? t.work_exit_mg : t.work_mg;
    const bool current_ok = t.work_amps <= 0 || !current_trusted || amps >= t.work_amps;
    if (vib_mg >= vib_needed && current_ok) {
      has_work_ = true;
      last_work_ms_ = now_ms;
    }
    if (has_work_ && now_ms - last_work_ms_ <= hold_ms_) return State::ACTIVE;
    has_work_ = false;
    return State::IDLE;
  }

  void reset() { has_work_ = shaking_ = powered_ = false; }

 private:
  uint32_t hold_ms_, mismatch_ms_;
  uint32_t last_work_ms_ = 0, shake_since_ms_ = 0, shake_last_ms_ = 0;
  bool has_work_ = false, shaking_ = false, powered_ = false;
};

// ---------- guided calibration ----------

enum class CalStep : uint8_t { NONE = 0, OFF = 1, IDLE = 2, ACTIVE = 3 };

inline const char* calStepName(CalStep s) {
  switch (s) {
    case CalStep::OFF: return "OFF";
    case CalStep::IDLE: return "IDLE";
    case CalStep::ACTIVE: return "ACTIVE";
    default: return "NONE";
  }
}

// ---------- the six features (used by calibration and the classifier) ----------

constexpr int NFEAT = 6;
enum FeatIndex { F_IRMS = 0, F_ISTD, F_ICREST, F_VLOW, F_VMID, F_VHIGH };
struct Features { float v[NFEAT]; };

// Running mean and variance (Welford) of the features seen during one step.
struct FeatureStatsLite {
  int n = 0;
  float mean[NFEAT] = {}, m2[NFEAT] = {};
  void add(const Features& f) {
    n++;
    for (int k = 0; k < NFEAT; k++) {
      const float d = f.v[k] - mean[k];
      mean[k] += d / n;
      m2[k] += d * (f.v[k] - mean[k]);
    }
  }
};
constexpr uint32_t CAL_SETTLE_MS = 5000;

// Averages of one calibration step.
struct CalStats {
  int n = 0;
  float amps = 0, mg = 0, g[3] = {0, 0, 0}, bands[BANDS] = {0, 0, 0, 0};

  void add(float a, float m, const float grav[3], const float band[BANDS]) {
    n++;  // running means
    amps += (a - amps) / n;
    mg += (m - mg) / n;
    for (int i = 0; i < 3; i++) g[i] += (grav[i] - g[i]) / n;
    for (int b = 0; b < BANDS; b++) bands[b] += (band[b] - bands[b]) / n;
  }
};

// Records one step for duration_ms. Readings flagged invalid (sensor fault,
// inrush) are skipped.
class CalSession {
 public:
  void start(CalStep step, uint32_t now_ms, uint32_t duration_ms) {
    step_ = step;
    stats_ = CalStats();
    feat_ = FeatureStatsLite();
    started_ms_ = now_ms;
    until_ms_ = now_ms + duration_ms;
  }
  // Features from the first CAL_SETTLE_MS are dropped: the 8-window load-variance
  // memory still holds the previous condition.
  void addFeatures(uint32_t now_ms, bool valid, const Features& f) {
    if (step_ != CalStep::NONE && valid && now_ms - started_ms_ >= CAL_SETTLE_MS) feat_.add(f);
  }
  const FeatureStatsLite& features() const { return feat_; }
  void add(uint32_t now_ms, bool valid, float amps, float mg, const float g[3],
           const float bands[BANDS]) {
    (void)now_ms;
    if (step_ != CalStep::NONE && valid) stats_.add(amps, mg, g, bands);
  }
  bool running() const { return step_ != CalStep::NONE; }
  bool finished(uint32_t now_ms) const {
    return running() && (int32_t)(now_ms - until_ms_) >= 0;
  }
  uint32_t remainingMs(uint32_t now_ms) const {
    return running() && (int32_t)(until_ms_ - now_ms) > 0 ? until_ms_ - now_ms : 0;
  }
  CalStep step() const { return step_; }
  const CalStats& stats() const { return stats_; }
  void stop() { step_ = CalStep::NONE; }

 private:
  CalStep step_ = CalStep::NONE;
  CalStats stats_;
  FeatureStatsLite feat_;
  uint32_t until_ms_ = 0, started_ms_ = 0;
};

enum CalWarning : uint8_t { CAL_USES_CURRENT = 1 };

struct CalResult {
  bool ok;
  Thresholds th;
  uint8_t warnings;
  const char* message;
};

constexpr int CAL_MIN_SAMPLES = 8;

// Thresholds from the three recorded conditions. Each threshold sits between
// the two levels it separates; the exit level is closer to the lower one.
inline CalResult computeThresholds(const CalStats& off, const CalStats& idle,
                                   const CalStats& active) {
  CalResult r = {false, Thresholds(), 0, "ok"};
  if (off.n < CAL_MIN_SAMPLES || idle.n < CAL_MIN_SAMPLES || active.n < CAL_MIN_SAMPLES) {
    r.message = "too few good readings in a step: check sensors and repeat it";
    return r;
  }
  const float gap = idle.amps - off.amps;
  if (gap < 0.3f || idle.amps < off.amps * 2) {
    r.message = "idle current is too close to off current: is the CT around one "
                "live conductor, with the jaws closed?";
    return r;
  }
  r.th.off_amps = off.amps + 0.4f * gap;
  r.th.off_exit_amps = off.amps + 0.25f * gap;

  const float idle_mg = idle.mg > 1 ? idle.mg : 1;
  if (active.mg >= idle_mg * 1.3f && active.mg - idle.mg >= 15) {
    r.th.work_mg = sqrtf(idle_mg * active.mg);  // geometric mean
    r.th.work_exit_mg = idle.mg + 0.6f * (r.th.work_mg - idle.mg);
    r.th.work_amps = 0;
  } else if (active.amps >= idle.amps * 1.15f && active.amps - idle.amps >= 0.3f) {
    r.th.work_mg = 0;  // vibration cannot tell them apart: use current
    r.th.work_exit_mg = 0;
    r.th.work_amps = idle.amps + 0.5f * (active.amps - idle.amps);
    r.warnings |= CAL_USES_CURRENT;
    r.message = "vibration barely changes when working; using current instead";
  } else {
    r.message = "idle and working look the same on both sensors: move the "
                "accelerometer closer to the tool or spindle bearing";
    return r;
  }
  r.ok = true;
  return r;
}

// ---------- anomaly ----------

// Compares idle-running vibration with a baseline recorded on a healthy
// machine. Fires after `need` consecutive bad windows.
class AnomalyDetector {
 public:
  AnomalyDetector(float ratio = 2.0f, int need = 30) : ratio_(ratio), need_(need) {}

  bool update(const Spectrum& s, const float baseline_mg[BANDS]) {
    bool bad = false;
    for (int b = 0; b < BANDS; b++) {
      // 10 mg floor: ignore big ratios between two tiny numbers.
      if (baseline_mg[b] > 0 && s.band_mg[b] > baseline_mg[b] * ratio_ &&
          s.band_mg[b] - baseline_mg[b] > 10.0f) {
        bad = true;
      }
    }
    if (bad) { if (count_ < need_) count_++; }
    else if (count_ > 0) count_--;
    if (count_ >= need_) active_ = true;
    if (count_ == 0) active_ = false;
    return active_;
  }

  bool active() const { return active_; }
  void reset() { count_ = 0; active_ = false; }

 private:
  float ratio_;
  int need_;
  int count_ = 0;
  bool active_ = false;
};

// ---------- outage buffer ----------

// Fixed-size FIFO. When full, the oldest entry is dropped so the newest data
// survives a long outage. Not thread safe: the caller holds a lock.
template <typename T, int N>
class RingBuffer {
 public:
  // Returns false if the oldest entry had to be dropped.
  bool push(const T& v) {
    bool kept = true;
    if (count_ == N) {
      head_ = (head_ + 1) % N;
      count_--;
      dropped_++;
      kept = false;
    }
    buf_[(head_ + count_) % N] = v;
    count_++;
    return kept;
  }
  bool front(T& out) const {
    if (count_ == 0) return false;
    out = buf_[head_];
    return true;
  }
  void pop() {
    if (count_ == 0) return;
    head_ = (head_ + 1) % N;
    count_--;
  }
  const T& at(int i) const { return buf_[(head_ + i) % N]; }  // 0 = oldest
  int size() const { return count_; }
  int capacity() const { return N; }
  uint32_t dropped() const { return dropped_; }

 private:
  T buf_[N];
  int head_ = 0, count_ = 0;
  uint32_t dropped_ = 0;
};

// ---------- wiring doctor ----------

enum Hint : uint32_t {
  HINT_ACCEL_MISSING = 1u << 0,
  HINT_ACCEL_WRONG_ID = 1u << 1,
  HINT_BIAS_LOW = 1u << 2,
  HINT_BIAS_HIGH = 1u << 3,
  HINT_CT_ZERO_WHILE_VIBRATING = 1u << 4,
  HINT_CT_OVERRANGE = 1u << 5,
  HINT_DETACHED = 1u << 6,
  HINT_WEAK_WIFI = 1u << 7,
  HINT_NO_WIFI = 1u << 8,
  HINT_ACCEL_STUCK = 1u << 9,
  HINT_ACCEL_OVERRUN = 1u << 10,
  HINT_NOT_CALIBRATED = 1u << 11,
  HINT_NOT_ONE_G = 1u << 12,
  HINT_LOW_CONFIDENCE = 1u << 13,
};
constexpr int HINT_COUNT = 14;

struct DiagInput {
  bool accel_found, accel_id_ok, accel_stuck, accel_overrun;
  float bias_mv, amps, vib_mg, gravity_mg, tilt_deg;
  bool ct_overrange, calibrated, detached, wifi_connected;
  int rssi_dbm;
  bool low_confidence;  // no calibrated condition has matched for a long time
};

inline uint32_t diagnose(const DiagInput& d) {
  uint32_t h = 0;
  if (!d.accel_found) h |= HINT_ACCEL_MISSING;
  else if (!d.accel_id_ok) h |= HINT_ACCEL_WRONG_ID;
  else {
    if (d.accel_stuck) h |= HINT_ACCEL_STUCK;
    if (d.accel_overrun) h |= HINT_ACCEL_OVERRUN;
    if (d.gravity_mg < 700 || d.gravity_mg > 1300) h |= HINT_NOT_ONE_G;
    if (d.amps < 0.3f && d.vib_mg > 100) h |= HINT_CT_ZERO_WHILE_VIBRATING;
  }
  if (d.bias_mv < 1500) h |= HINT_BIAS_LOW;
  if (d.bias_mv > 1800) h |= HINT_BIAS_HIGH;
  if (d.ct_overrange) h |= HINT_CT_OVERRANGE;
  if (d.detached) h |= HINT_DETACHED;
  if (!d.calibrated) h |= HINT_NOT_CALIBRATED;
  else if (d.low_confidence) h |= HINT_LOW_CONFIDENCE;
  if (!d.wifi_connected) h |= HINT_NO_WIFI;
  else if (d.rssi_dbm < -78) h |= HINT_WEAK_WIFI;
  return h;
}

inline const char* hintText(uint32_t bit) {
  switch (bit) {
    case HINT_ACCEL_MISSING: return "No accelerometer on I2C: check the cable, 3V3/GND, SDA/SCL swap; ADXL345 breakouts need CS tied to 3V3";
    case HINT_ACCEL_WRONG_ID: return "A device answered but is not an ADXL345 or LIS3DH";
    case HINT_BIAS_LOW: return "CT bias below 1.5 V: check R1/R2, the ferrite bead and 3V3_ANA";
    case HINT_BIAS_HIGH: return "CT bias above 1.8 V: check R2 and the GND connection";
    case HINT_CT_ZERO_WHILE_VIBRATING: return "Vibration but no current: the CT may be around live and neutral (or a whole cable), unplugged, or its jaws open";
    case HINT_CT_OVERRANGE: return "Current exceeds the CT input range: use a smaller burden resistor or a larger CT";
    case HINT_DETACHED: return "Sensor has tilted from its calibrated mounting: magnet slid or fell off";
    case HINT_WEAK_WIFI: return "Weak Wi-Fi (below -78 dBm): move the unit or add an access point";
    case HINT_NO_WIFI: return "Not connected to Wi-Fi: check SSID and password (2.4 GHz only)";
    case HINT_ACCEL_STUCK: return "Accelerometer returns identical samples: wiring fault or sensor dead";
    case HINT_ACCEL_OVERRUN: return "Accelerometer FIFO overran: I2C too slow for the sample rate";
    case HINT_NOT_CALIBRATED: return "Not calibrated yet: run the 3-step calibration";
    case HINT_NOT_ONE_G: return "Accelerometer does not read 1 g at rest: sensor loose, falling or faulty";
    case HINT_LOW_CONFIDENCE: return "Readings match none of the calibrated conditions: new spindle speed or load? Recalibrate";
    default: return "";
  }
}

// ---------- 256-point vibration bands (floor shock rejection) ----------
//
// Three bands from one capture: low  < 20 Hz   floor shock, forklifts, neighbours
//                               mid  20-120 Hz spindle, motor, gears
//                               high > 120 Hz  chatter, bearing wear
// A capture whose length is a multiple of 256 is cut into non-overlapping
// Hann-windowed segments and their power is averaged (Welch), so a 1024-sample
// capture gives four averages. Values are RMS acceleration in mg.
constexpr int BAND_FFT_N = 256;
constexpr float BAND_LOW_MAX_HZ = 20.0f;
constexpr float BAND_MID_MAX_HZ = 120.0f;
constexpr float SHOCK_RATIO = 3.0f;    // low-band RMS above 3x the work bands: floor shock
constexpr float SHOCK_MIN_MG = 30.0f;  // ...and big enough to matter

struct VibBands {
  float low_mg, mid_mg, high_mg;
  float work_mg;   // sqrt(mid^2 + high^2): what a working machine produces
  float gated_mg;  // work_mg, or 0 while floor shock dominates. Feed this to StateDetector.
  bool shock;
  Spectrum fine;   // the same capture in the four anomaly bands (10-750 Hz) plus peak_hz
  float vel_mm_s;  // ISO 20816-3 RMS velocity from the bins at or above 10 Hz (mm/s)
};

// RMS velocity contributed by an acceleration of a_mg RMS at f_hz:
// V = (A_g * 9806.65 mm/s^2) / (2 pi f). 1 mg = 9.80665 mm/s^2.
inline float velocityMmS(float a_mg, float f_hz) {
  return f_hz > 0 ? a_mg * 9.80665f / (6.2831853f * f_hz) : 0.0f;
}
constexpr float ISO_MIN_HZ = 10.0f;  // ISO 20816-3 band is 10-1000 Hz; we see up to fs/2

// axes[0..2] each hold n samples in mg, n a positive multiple of BAND_FFT_N.
// Frequencies above sample_hz / 2 do not exist, so those bands stay empty.
inline VibBands analyzeBands(const float* const axes[3], int n, float sample_hz,
                             float shock_ratio = SHOCK_RATIO) {
  VibBands out = {};
  if (n < BAND_FFT_N || sample_hz <= 0) return out;
  const int segs = n / BAND_FFT_N;
  float re[BAND_FFT_N], im[BAND_FFT_N];
  float power[BAND_FFT_N / 2] = {};
  const float scale = 2.0f / ((float)BAND_FFT_N * BAND_FFT_N * 0.375f);  // mean(Hann^2) = 0.375
  for (int a = 0; a < 3; a++) {
    for (int s = 0; s < segs; s++) {
      const float* x = axes[a] + s * BAND_FFT_N;
      double mean = 0;
      for (int i = 0; i < BAND_FFT_N; i++) mean += x[i];
      mean /= BAND_FFT_N;  // removes gravity
      for (int i = 0; i < BAND_FFT_N; i++) {
        const float w = 0.5f - 0.5f * cosf(2 * PI_F * i / BAND_FFT_N);
        re[i] = (x[i] - (float)mean) * w;
        im[i] = 0;
      }
      fft(re, im, BAND_FFT_N);
      for (int i = 1; i < BAND_FFT_N / 2; i++)
        power[i] += (re[i] * re[i] + im[i] * im[i]) * scale / segs;
    }
  }
  float low = 0, mid = 0, high = 0;
  const float bin_hz = sample_hz / BAND_FFT_N;
  for (int i = 1; i < BAND_FFT_N / 2; i++) {
    const float f = i * bin_hz;
    if (f < BAND_LOW_MAX_HZ) low += power[i];
    else if (f < BAND_MID_MAX_HZ) mid += power[i];
    else high += power[i];
  }
  // The four wider bands used by the anomaly check, and the strongest frequency.
  float peak = 0;
  for (int i = 1; i < BAND_FFT_N / 2; i++) {
    const float f = i * bin_hz;
    for (int b = 0; b < BANDS; b++) {
      if (f >= BAND_EDGES_HZ[b] && f < BAND_EDGES_HZ[b + 1]) {
        out.fine.band_mg[b] += power[i];
        out.fine.total_mg += power[i];
        if (power[i] > peak) { peak = power[i]; out.fine.peak_hz = f; }
      }
    }
  }
  for (int b = 0; b < BANDS; b++) out.fine.band_mg[b] = sqrtf(out.fine.band_mg[b]);
  out.fine.total_mg = sqrtf(out.fine.total_mg);
  out.low_mg = sqrtf(low);
  out.mid_mg = sqrtf(mid);
  out.high_mg = sqrtf(high);
  out.work_mg = sqrtf(mid + high);
  out.shock = out.low_mg > SHOCK_MIN_MG && out.low_mg > shock_ratio * out.work_mg;
  out.gated_mg = out.shock ? 0.0f : out.work_mg;
  float v2 = 0;
  for (int i = 1; i < BAND_FFT_N / 2; i++) {
    const float f = i * bin_hz;
    if (f < ISO_MIN_HZ) continue;
    const float k = 9.80665f / (6.2831853f * f);  // mg RMS -> mm/s RMS at this bin
    v2 += power[i] * k * k;
  }
  out.vel_mm_s = sqrtf(v2);
  return out;
}

// ---------- cycle / part counter ----------
//
// Counts pulses in an envelope (RMS current, or work vibration) that rises and
// falls once per part: a press stroke, a cut, a tool-change cycle. It needs no
// set-up: the low and high levels are tracked and the trigger sits between
// them, with hysteresis. Call update() once per measurement window; pulses must
// last at least two windows, so with the firmware's ~1.5 s window the shortest
// countable cycle is about 3 s.
struct CycleConfig {
  uint32_t min_cycle_ms = 3000;     // rising edges closer than this are one cycle
  uint32_t debounce_ms = 500;       // a level must hold this long before it counts
  uint32_t max_cycle_ms = 600000;   // longer gaps are breaks, not cycle times
  uint32_t tau_ms = 120000;         // how fast the low/high levels forget extremes
  float min_span = 0.5f;            // pulses smaller than this (envelope units) are noise
  float min_rel_span = 0.3f;        // ...or smaller than this fraction of the high level
};

class CycleCounter {
 public:
  explicit CycleCounter(const CycleConfig& c = CycleConfig()) : c_(c) {}

  void configure(const CycleConfig& c) { c_ = c; }

  // enabled = false while the machine is off or the sensors are faulty:
  // the pulse state is cleared but the learned levels are kept.
  // Returns true when this update counted a new cycle.
  bool update(uint32_t now_ms, float x, bool enabled = true) {
    if (!init_) {
      if (!enabled) { last_ms_ = now_ms; return false; }  // wait for the first real sample
      floor_ = ceil_ = x; last_ms_ = now_ms; init_ = true;
    }
    float alpha = (float)(now_ms - last_ms_) / (float)(c_.tau_ms ? c_.tau_ms : 1);
    if (alpha > 1) alpha = 1;
    last_ms_ = now_ms;
    if (!enabled) {
      // Not learned from either: the surge of a motor start would otherwise sit in
      // the high level for minutes and hide every real pulse behind it.
      high_ = false;
      pending_ = false;
      have_start_ = false;
      return false;
    }
    if (x < floor_) floor_ = x; else floor_ += (x - floor_) * alpha;
    if (x > ceil_) ceil_ = x; else ceil_ -= (ceil_ - x) * alpha;
    const float span = ceil_ - floor_;
    float need = c_.min_rel_span * ceil_;
    if (need < c_.min_span) need = c_.min_span;
    const bool valid = span >= need;
    bool want = high_;
    if (!valid) want = false;
    else if (!high_ && x >= floor_ + 0.6f * span) want = true;
    else if (high_ && x <= floor_ + 0.4f * span) want = false;
    if (want == high_) { pending_ = false; return false; }
    if (!pending_ || pending_to_ != want) {
      pending_ = true;
      pending_to_ = want;
      pending_since_ = now_ms;
    }
    if (now_ms - pending_since_ < c_.debounce_ms) return false;
    high_ = want;
    pending_ = false;
    if (!high_) return false;
    const uint32_t edge = pending_since_;  // when the level really crossed
    if (have_start_ && edge - start_ms_ < c_.min_cycle_ms) return false;  // double hit
    if (have_start_ && edge - start_ms_ <= c_.max_cycle_ms) last_cycle_ms_ = edge - start_ms_;
    else last_cycle_ms_ = 0;  // first pulse after a break: no cycle time yet
    start_ms_ = edge;
    have_start_ = true;
    count_++;
    return true;
  }

  uint32_t count() const { return count_; }           // cycles since boot
  uint32_t lastCycleMs() const { return last_cycle_ms_; }  // start-to-start, 0 = unknown
  bool high() const { return high_; }
  float low() const { return floor_; }
  float highLevel() const { return ceil_; }
  void reset() { *this = CycleCounter(c_); }

 private:
  CycleConfig c_;
  bool init_ = false, high_ = false, pending_ = false, pending_to_ = false, have_start_ = false;
  float floor_ = 0, ceil_ = 0;
  uint32_t last_ms_ = 0, pending_since_ = 0, start_ms_ = 0, last_cycle_ms_ = 0, count_ = 0;
};


// =====================================================================
// Accuracy engine: rich features -> centroid classifier -> state engine
// =====================================================================
//
// Why not a plain threshold: a VFD pushes 30% 3rd/5th harmonics into the current,
// an idling spindle can shake as hard as a light cut, a neighbour's punch press
// shakes the whole floor, and a motor start draws 6x its running current. One
// threshold on one number gets all of those wrong. Instead six features are
// taken once a second, compared with what THIS machine looked like during the
// three calibration steps, and the state only changes after the evidence has
// lasted long enough: quickly into ACTIVE, slowly out of it.

// ---------- current window with crest factor ----------

struct CtWindow {
  float mean_mv, amps, peak_amps, crest, p2p_mv;
  bool overrange;
};

// One 200 ms window (a whole number of mains cycles). The window's own mean is
// removed first, so a drifting bias does not matter. amps is the true RMS, so
// harmonics count as they should; crest = peak / RMS (1.41 for a sine).
template <typename T>
inline CtWindow ctWindow(const T* mv, size_t n, float amps_per_volt, float noise_amps,
                         float lo_mv = -1e9f, float hi_mv = 1e9f) {
  const CurrentReading r = rmsCurrent(mv, n, amps_per_volt, noise_amps, lo_mv, hi_mv);
  float peak = 0;
  for (size_t i = 0; i < n; i++) {
    const float d = fabsf((float)mv[i] - r.mean_mv);
    if (d > peak) peak = d;
  }
  CtWindow w;
  w.mean_mv = r.mean_mv;
  w.amps = r.amps;
  w.p2p_mv = r.p2p_mv;
  w.overrange = r.overrange;
  w.peak_amps = peak / 1000.0f * amps_per_volt;
  // Below about 0.3 A the window is mostly noise: report a sine's crest.
  w.crest = r.amps >= 0.3f ? w.peak_amps / r.amps : 1.4142f;
  return w;
}

// ---------- the six features ----------

inline const char* featName(int k) {
  static const char* const n[NFEAT] = {"i_rms", "i_std", "i_crest", "vib_low", "vib_mid", "vib_high"};
  return k >= 0 && k < NFEAT ? n[k] : "";
}

// Combines the ~0.5 s measurements into one Features per second.
// i_std is the spread of the last 8 current windows (load variance: cutting
// pulses the load, a free-running spindle does not). While floor shock
// dominates the accelerometer, the last shock-free vibration values are held,
// so a passing press cannot move the features.
class FeatureAggregator {
 public:
  explicit FeatureAggregator(uint32_t window_ms = 1000) : window_ms_(window_ms) {}

  // Returns true when a new Features is ready (get()).
  bool add(uint32_t now_ms, const CtWindow& ct, const VibBands& vb) {
    if (!started_) { start_ms_ = now_ms; started_ = true; }
    hist_[hi_] = ct.amps;
    hi_ = (hi_ + 1) % HIST;
    if (hn_ < HIST) hn_++;
    sum_sq_ += ct.amps * ct.amps;
    crest_sum_ += ct.crest;
    if (!vb.shock) { held_[0] = vb.low_mg; held_[1] = vb.mid_mg; held_[2] = vb.high_mg; }
    for (int k = 0; k < 3; k++) vib_sq_[k] += held_[k] * held_[k];
    n_++;
    if (now_ms - start_ms_ < window_ms_) return false;
    out_.v[F_IRMS] = sqrtf(sum_sq_ / n_);
    float mean = 0, var = 0;
    for (int i = 0; i < hn_; i++) mean += hist_[i];
    mean /= hn_;
    for (int i = 0; i < hn_; i++) var += (hist_[i] - mean) * (hist_[i] - mean);
    out_.v[F_ISTD] = hn_ > 1 ? sqrtf(var / hn_) : 0.0f;
    out_.v[F_ICREST] = crest_sum_ / n_;
    for (int k = 0; k < 3; k++) out_.v[F_VLOW + k] = sqrtf(vib_sq_[k] / n_);
    sum_sq_ = crest_sum_ = 0;
    vib_sq_[0] = vib_sq_[1] = vib_sq_[2] = 0;
    n_ = 0;
    start_ms_ = now_ms;
    return true;
  }
  const Features& get() const { return out_; }

 private:
  static constexpr int HIST = 8;
  uint32_t window_ms_, start_ms_ = 0;
  bool started_ = false;
  float hist_[HIST] = {};
  int hi_ = 0, hn_ = 0, n_ = 0;
  float sum_sq_ = 0, crest_sum_ = 0, vib_sq_[3] = {0, 0, 0}, held_[3] = {0, 0, 0};
  Features out_ = {};
};

// ---------- calibration: centroids and spreads ----------

struct Centroid { float mean[NFEAT]; float sd[NFEAT]; };

using FeatureStats = FeatureStatsLite;

inline Centroid centroidOf(const FeatureStats& st) {
  Centroid c;
  for (int k = 0; k < NFEAT; k++) {
    c.mean[k] = st.mean[k];
    c.sd[k] = st.n > 1 ? sqrtf(st.m2[k] / (st.n - 1)) : 0.0f;
  }
  return c;
}

// Importance of each feature (sum 3: about the number of independent signals).
// Low-band vibration is where floor shock lives, so it barely votes. Load variance
// (i_std) votes hard: cutting pulses the load whatever the spindle speed.
constexpr float FEAT_W[NFEAT] = {0.8f, 0.8f, 0.2f, 0.1f, 0.5f, 0.6f};
// A feature never counts as more precise than this (noise floor), nor than a
// percentage of its own level (load and speed drift between calibration and use).
constexpr float FEAT_FLOOR[NFEAT] = {0.12f, 0.08f, 0.10f, 10.0f, 10.0f, 8.0f};
constexpr float FEAT_REL[NFEAT] = {0.03f, 0.0f, 0.0f, 0.20f, 0.20f, 0.20f};
constexpr float SD_MARGIN = 1.5f;  // calibration saw 20 s; the day is longer

inline float featSigma(const Centroid& c, int k) {
  float s = c.sd[k] * SD_MARGIN;
  const float floor_ = fmaxf(FEAT_FLOOR[k], FEAT_REL[k] * fabsf(c.mean[k]));
  return s > floor_ ? s : floor_;
}

// Weighted squared distance in units of sigma. About 3 for a typical member of
// the class (a chi-square with 3 degrees of freedom).
// w: per-feature weights (a machine profile's fusion weights); FEAT_W by default.
inline float classDistance(const Features& f, const Centroid& c, const float* w = FEAT_W) {
  float d = 0;
  for (int k = 0; k < NFEAT; k++) {
    if (w[k] <= 0) continue;  // a feature this profile does not use (welder: no vibration)
    const float z = (f.v[k] - c.mean[k]) / featSigma(c, k);
    d += w[k] * z * z;
  }
  return d;
}

struct FeatModel {
  bool valid = false;
  float w[NFEAT] = {0.8f, 0.8f, 0.2f, 0.1f, 0.5f, 0.6f};  // fusion weights (FEAT_W unless a profile says)
  Centroid c[3];                // OFF, IDLE, ACTIVE (same order as State)
  float on_amps = 0, off_amps = 0;  // powered-on detector, with hysteresis
  float idle_amps = 0, active_amps = 0;
};

struct ModelResult {
  bool ok;
  FeatModel model;
  const char* message;
};

inline Features asFeatures(const Centroid& c) {
  Features f;
  for (int k = 0; k < NFEAT; k++) f.v[k] = c.mean[k];
  return f;
}

// Needs the three recorded conditions. Refuses to guess when the evidence is
// poor, with a message that says what to check.
// w: fusion weights of the machine profile (nullptr = FEAT_W). relaxed: skip the
// idle-vs-working separation check, for profiles whose working state is decided by
// impacts rather than by the averages (a mechanical press: the flywheel draws the
// same current with or without strokes).
inline ModelResult buildModel(const FeatureStats& off, const FeatureStats& idle,
                              const FeatureStats& active, const float* w = nullptr,
                              bool relaxed = false) {
  ModelResult r = {false, FeatModel(), "ok"};
  if (off.n < CAL_MIN_SAMPLES || idle.n < CAL_MIN_SAMPLES || active.n < CAL_MIN_SAMPLES) {
    r.message = "too few good readings in a step: check sensors and repeat it";
    return r;
  }
  const float gap = idle.mean[F_IRMS] - off.mean[F_IRMS];
  if (gap < 0.3f || idle.mean[F_IRMS] < off.mean[F_IRMS] * 2) {
    r.message = "idle current is too close to off current: is the CT around one "
                "live conductor, with the jaws closed?";
    return r;
  }
  FeatModel& m = r.model;
  if (w) for (int k = 0; k < NFEAT; k++) m.w[k] = w[k];
  m.c[0] = centroidOf(off);
  m.c[1] = centroidOf(idle);
  m.c[2] = centroidOf(active);
  m.idle_amps = idle.mean[F_IRMS];
  m.active_amps = active.mean[F_IRMS];
  m.on_amps = off.mean[F_IRMS] + 0.4f * gap;
  m.off_amps = off.mean[F_IRMS] + 0.25f * gap;
  // Idle and working must be far apart seen from either side.
  const float d1 = classDistance(asFeatures(m.c[2]), m.c[1], m.w);
  const float d2 = classDistance(asFeatures(m.c[1]), m.c[2], m.w);
  if (!relaxed && (d1 < 12.0f || d2 < 12.0f)) {
    r.message = "idle and working look the same on both sensors: move the "
                "accelerometer closer to the tool or spindle bearing";
    return r;
  }
  m.valid = true;
  r.ok = true;
  return r;
}

// ---------- classifier with confidence ----------

struct Classification {
  State state;
  float confidence;  // 0-100
  float p[3];        // posterior of OFF, IDLE, ACTIVE
};

inline Classification classify(const Features& f, const FeatModel& m) {
  Classification r = {State::OFF, 0, {1, 0, 0}};
  if (!m.valid) return r;
  float d[3], dmin = 1e30f;
  int best = 0;
  for (int i = 0; i < 3; i++) {
    d[i] = classDistance(f, m.c[i], m.w);
    if (d[i] < dmin) { dmin = d[i]; best = i; }
  }
  float sum = 0;
  for (int i = 0; i < 3; i++) { r.p[i] = expf(-(d[i] - dmin) / 2); sum += r.p[i]; }
  for (int i = 0; i < 3; i++) r.p[i] /= sum;
  // Confident = clearly one class AND close enough to it to be a normal member.
  const float fit = expf(-fmaxf(0.0f, dmin - 7.8f) / 8.0f);
  r.state = (State)best;
  r.confidence = 100.0f * r.p[best] * fit;
  return r;
}

// ---------- state engine: asymmetric hysteresis with backdated accounting ----------

struct EngineConfig {
  uint32_t active_entry_ms = 2000;    // into ACTIVE: quick
  uint32_t idle_grace_ms = 30000;     // out of ACTIVE to IDLE: part swaps, tool changes
  uint32_t off_entry_ms = 3000;       // into OFF
  uint32_t on_entry_ms = 1000;        // OFF -> IDLE
  uint32_t inrush_mask_ms = 3000;     // after OFF -> ON the current is not believed
  float min_confidence = 15.0f;       // below this the window matches no calibrated condition: no vote
};

// Seconds and watt-seconds settled this tick, per State (OFF, IDLE, ACTIVE).
struct Credit {
  float s[3] = {0, 0, 0};
  float ws[3] = {0, 0, 0};
};

// A change of state needs evidence that lasts (confirm time). While it is
// being confirmed the seconds wait in a pending pot. If the change is
// confirmed they are credited to what actually happened (backdated); if the
// old state comes back they stay with the old state. So a 12 s part swap
// stays inside ACTIVE, and when production really ends the full 30 s of grace
// still ends up as IDLE: the totals do not carry the delay.
class StateEngine {
 public:
  explicit StateEngine(const EngineConfig& c = EngineConfig()) : c_(c) {}
  void configure(const EngineConfig& c) { c_ = c; }

  // One call per Features (about once a second). dt_s since the previous call;
  // watts = estimated power for this window. force: a machine-profile rule that
  // overrides this second's verdict while powered (IDLE or ACTIVE as an int), or -1.
  Credit update(uint32_t now_ms, float dt_s, const Features& f, const FeatModel& m, float watts,
                int force = -1) {
    Credit cr;
    cls_ = classify(f, m);
    raw_ = cls_.state;
    if (!m.valid) return cr;
    const bool on = on_ ? f.v[F_IRMS] >= m.off_amps : f.v[F_IRMS] >= m.on_amps;
    if (!init_) {
      init_ = true;
      state_ = on ? (cls_.state == State::OFF ? State::IDLE : cls_.state) : State::OFF;
    }
    if (on && !on_ && have_prev_) {  // OFF -> ON: the surge is not state information
      settle(cr, false);
      state_ = State::IDLE;
      mask_until_ = now_ms + c_.inrush_mask_ms;
      inrush_peak_ = 0;
    }
    on_ = on;
    have_prev_ = true;
    if (!on) raw_ = State::OFF;
    else if (raw_ == State::OFF) raw_ = State::IDLE;
    masked_ = (int32_t)(mask_until_ - now_ms) > 0 && on;
    if (masked_) {
      raw_ = State::IDLE;  // spinning up
      if (f.v[F_IRMS] > inrush_peak_) inrush_peak_ = f.v[F_IRMS];
    } else if (on && force >= (int)State::IDLE) {
      raw_ = (State)force;  // the profile knows better (impacts, heater trap)
      low_conf_s_ = 0;
    } else if (on && cls_.confidence < c_.min_confidence) {
      raw_ = state_;  // not sure: no vote
      low_conf_s_ += dt_s;
    } else {
      low_conf_s_ = 0;
    }

    const int rs = (int)raw_;
    watts_ = watts;
    if (raw_ == state_) {
      settle(cr, false);  // the attempt to leave failed: pending stays with state_
      cr.s[(int)state_] += dt_s;
      cr.ws[(int)state_] += watts * dt_s;
      cand_ = -1;
    } else {
      if (rs != cand_) { cand_ = rs; cand_ms_ = 0; }
      cand_ms_ += (uint32_t)(dt_s * 1000.0f + 0.5f);
      pend_s_[rs] += dt_s;
      pend_ws_[rs] += watts * dt_s;
      if (cand_ms_ >= confirmMs(state_, raw_)) {
        settle(cr, true);
        state_ = raw_;
        cand_ = -1;
      }
    }
    return cr;
  }

  // Resolves what is still pending as if it had been confirmed (end of a test).
  Credit flush() {
    Credit cr;
    settle(cr, true);
    return cr;
  }

  State state() const { return state_; }          // reported state
  State raw() const { return raw_; }              // this second's verdict
  float confidence() const { return cls_.confidence; }
  float activeScore() const { return cls_.p[2]; }  // 0..1, for the cycle counter
  bool masked() const { return masked_; }         // inrush mask running
  bool powered() const { return on_; }
  float inrushPeak() const { return inrush_peak_; }
  float lowConfidenceS() const { return low_conf_s_; }
  float pendingS() const { return pend_s_[0] + pend_s_[1] + pend_s_[2]; }
  void reset() { *this = StateEngine(c_); }

 private:
  uint32_t confirmMs(State from, State to) const {
    if (to == State::ACTIVE) return c_.active_entry_ms;
    if (to == State::OFF) return c_.off_entry_ms;
    if (from == State::ACTIVE) return c_.idle_grace_ms;  // ACTIVE -> IDLE
    return c_.on_entry_ms;                                 // OFF -> IDLE
  }
  // confirmed: pending seconds go to the states they were seen in; otherwise
  // they stay with the state that held on.
  void settle(Credit& cr, bool confirmed) {
    for (int i = 0; i < 3; i++) {
      const int to = confirmed ? i : (int)state_;
      cr.s[to] += pend_s_[i];
      cr.ws[to] += pend_ws_[i];
      pend_s_[i] = pend_ws_[i] = 0;
    }
  }

  EngineConfig c_;
  Classification cls_ = {State::OFF, 0, {1, 0, 0}};
  State state_ = State::OFF, raw_ = State::OFF;
  bool init_ = false, on_ = false, have_prev_ = false, masked_ = false;
  int cand_ = -1;
  uint32_t cand_ms_ = 0, mask_until_ = 0;
  float pend_s_[3] = {0, 0, 0}, pend_ws_[3] = {0, 0, 0};
  float inrush_peak_ = 0, low_conf_s_ = 0, watts_ = 0;
};


// =====================================================================
// Physical intelligence: attendance, fault matrix, wear
// =====================================================================

// ---------- micro-impacts: someone is working at the machine ----------
//
// A tool or fixture knock is a short, sharp, broadband burst (tens of ms). A
// neighbour's press is a long, low-frequency ring through the floor, and the
// machine's own spindle is a steady tone. The second difference of the signal
// (a crude high-pass that favours sharp edges) keeps the knock and almost
// removes both of the others: a 14 Hz floor ring shrinks 100-fold, a 58 Hz
// spindle 5-fold. A burst must also be brief, and the window must not be
// dominated by the low band.
constexpr float IMPACT_MIN_MG = 40.0f;      // second-difference magnitude, mg
constexpr float IMPACT_NOISE_RATIO = 4.5f;  // ...and 4.5x above the window's median
constexpr float IMPACT_MAX_WIDTH_S = 0.030f;  // time above 30% of the peak

struct ImpactResult { int count; float peak_mg; };

inline ImpactResult detectImpacts(const float* const axes[3], int n, float sample_hz,
                                  bool floor_shock, float min_mg = IMPACT_MIN_MG) {
  ImpactResult r = {0, 0};
  if (n < 64 || n > BAND_FFT_N * 4 || sample_hz <= 0 || floor_shock) return r;
  static float v[BAND_FFT_N * 4], tmp[BAND_FFT_N * 4];  // not reentrant: one caller
  const int m = n - 2;
  for (int i = 0; i < m; i++) {
    float s2 = 0;
    for (int a = 0; a < 3; a++) {
      const float d = axes[a][i + 2] - 2 * axes[a][i + 1] + axes[a][i];
      s2 += d * d;
    }
    v[i] = tmp[i] = sqrtf(s2);
  }
  std::nth_element(tmp, tmp + m / 2, tmp + m);
  const float quiet = tmp[m / 2];
  const float thr = fmaxf(min_mg, IMPACT_NOISE_RATIO * quiet);
  const int gap = (int)(0.04f * sample_hz) + 1;  // a ring this long without a sample is over
  const int max_width = (int)(IMPACT_MAX_WIDTH_S * sample_hz) + 1;
  int i = 0;
  while (i < m) {
    if (v[i] < thr) { i++; continue; }
    int end = i, last_hit = i;
    float peak = v[i];
    while (end < m && end - last_hit <= gap) {
      if (v[end] >= thr) { last_hit = end; if (v[end] > peak) peak = v[end]; }
      end++;
    }
    int width = 0;
    for (int k = i; k < end; k++) if (v[k] >= 0.3f * peak) width++;
    if (width <= max_width) {
      r.count++;
      if (peak > r.peak_mg) r.peak_mg = peak;
    }
    i = end;
  }
  return r;
}

// Turns impacts and the state into "who is at the machine?":
//   SETUP      >= min_impacts knocks in the last window_ms while IDLE or OFF:
//              an operator is changing tools, fixtures or material
//   ABANDONED  powered and idle with no knock and no change for abandon_ms:
//              nobody is there and it is burning power
// ABANDONED time is backdated to the last sign of life when it is declared.
enum class Attend : uint8_t { NONE = 0, SETUP = 1, ABANDONED = 2 };

inline const char* attendName(Attend a) {
  return a == Attend::SETUP ? "IDLE_SETUP" : a == Attend::ABANDONED ? "IDLE_ABANDONED" : "";
}

struct AttendConfig {
  uint32_t window_ms = 120000;
  int min_impacts = 3;
  uint32_t abandon_ms = 600000;  // flatline > 10 min
};

struct AttendResult {
  Attend kind = Attend::NONE;
  float backfill_s = 0;  // extra ABANDONED seconds to credit once, at the moment it is declared
};

class AttendanceTracker {
 public:
  explicit AttendanceTracker(const AttendConfig& c = AttendConfig()) : c_(c) {}
  void configure(const AttendConfig& c) { c_ = c; }

  void addImpacts(uint32_t now_ms, int count) {
    for (int i = 0; i < count; i++) {
      stamp_[head_] = now_ms;
      head_ = (head_ + 1) % N;
      if (n_ < N) n_++;
    }
    if (count > 0) { quiet_since_ = now_ms; abandoned_ = false; }
  }

  // idle_like: the engine's raw verdict was IDLE with decent confidence.
  AttendResult update(uint32_t now_ms, State state, bool idle_like) {
    AttendResult r;
    if (state == State::ACTIVE || state == State::FAULT || state == State::DETACHED || !idle_like) {
      if (state != State::OFF) { quiet_since_ = now_ms; abandoned_ = false; }
    }
    int recent = 0;
    for (int i = 0; i < n_; i++)
      if (now_ms - stamp_[i] <= c_.window_ms) recent++;
    if ((state == State::IDLE || state == State::OFF) && recent >= c_.min_impacts) {
      quiet_since_ = now_ms;
      abandoned_ = false;
      r.kind = Attend::SETUP;
      return r;
    }
    if (state == State::IDLE && idle_like && now_ms - quiet_since_ >= c_.abandon_ms) {
      if (!abandoned_) { abandoned_ = true; r.backfill_s = c_.abandon_ms / 1000.0f; }
      r.kind = Attend::ABANDONED;
      return r;
    }
    if (state == State::OFF) { quiet_since_ = now_ms; abandoned_ = false; }
    return r;
  }
  void reset() { *this = AttendanceTracker(c_); }

 private:
  static constexpr int N = 16;
  AttendConfig c_;
  uint32_t stamp_[N] = {};
  int head_ = 0, n_ = 0;
  uint32_t quiet_since_ = 0;
  bool abandoned_ = false;
};

// ---------- tool / bearing wear: slow drift of current AND high-frequency vibration ----------
//
// Compares the last ~10 minutes of confirmed working with a slow baseline
// (hours). Both current and vib_high must have drifted up, for 10 minutes in
// a row, before it speaks: one alone is a different job on the machine.
struct WearConfig {
  float tau_fast_s = 600;
  float tau_slow_s = 6 * 3600;
  float learn_s = 1200;         // working time seen before judging
  float amps_ratio = 1.15f;
  float high_ratio = 1.25f;
  float sustain_s = 600;
};

class WearTracker {
 public:
  explicit WearTracker(const WearConfig& c = WearConfig()) : c_(c) {}
  void configure(const WearConfig& c) { c_ = c; }

  // good = confirmed ACTIVE with decent confidence and not masked.
  bool update(float dt_s, bool good, float i_rms, float vib_high) {
    if (!good) return flag_;
    if (!init_) { fa_ = ba_ = i_rms; fv_ = bv_ = vib_high; init_ = true; }
    const float af = 1.0f - expf(-dt_s / c_.tau_fast_s);
    fa_ += (i_rms - fa_) * af;
    fv_ += (vib_high - fv_) * af;
    seen_s_ += dt_s;
    if (seen_s_ < c_.learn_s) { ba_ = fa_; bv_ = fv_; return flag_ = false; }
    const bool drift = fa_ > ba_ * c_.amps_ratio && fv_ > bv_ * c_.high_ratio;
    if (drift) {
      drift_s_ += dt_s;
    } else {
      drift_s_ = drift_s_ > dt_s ? drift_s_ - dt_s : 0;
      const float as = 1.0f - expf(-dt_s / c_.tau_slow_s);  // baseline moves only when healthy
      ba_ += (fa_ - ba_) * as;
      bv_ += (fv_ - bv_) * as;
    }
    flag_ = drift_s_ >= c_.sustain_s;
    return flag_;
  }
  bool flag() const { return flag_; }
  float baselineAmps() const { return ba_; }
  float baselineHigh() const { return bv_; }
  void reset() { *this = WearTracker(c_); }

 private:
  WearConfig c_;
  bool init_ = false, flag_ = false;
  float fa_ = 0, fv_ = 0, ba_ = 0, bv_ = 0, seen_s_ = 0, drift_s_ = 0;
};

// ---------- physics fault matrix ----------
//
// Cross-checks that one sensor alone cannot make. Flags are a bit mask; names
// are shared with server/app.py FLAG_NAMES and sim/virtual_factory.py.
enum FaultFlag : uint8_t {
  FLT_MOTOR_STALL_JAM = 1,      // current spike with no vibration: rotor locked
  FLT_GHOST_ACTIVE_DRY_RUN = 2, // working-level current without working vibration: air cutting
  FLT_TOOL_BEARING_WEAR = 4,    // current and high-frequency vibration creeping up
  FLT_DRY_RUN_CAVITATION = 8,   // pump: current down >25%, high-band vibration up >40%
  FLT_DOUBLE_HIT = 16,          // press: a second impact inside one stroke (clutch / brake)
};

inline const char* faultName(uint8_t bit) {
  switch (bit) {
    case FLT_MOTOR_STALL_JAM: return "MOTOR_STALL_JAM";
    case FLT_GHOST_ACTIVE_DRY_RUN: return "GHOST_ACTIVE_DRY_RUN";
    case FLT_TOOL_BEARING_WEAR: return "TOOL_BEARING_WEAR";
    case FLT_DRY_RUN_CAVITATION: return "DRY_RUN_CAVITATION";
    case FLT_DOUBLE_HIT: return "DOUBLE_HIT";
    default: return "";
  }
}

struct FaultConfig {
  float stall_ratio = 1.5f;        // x the working current
  float stall_vib_frac = 0.35f;    // vibration below this fraction of the idle level
  uint32_t stall_ms = 2000;
  float dry_amps_frac = 0.6f;      // current this far from idle toward working
  float dry_vib_frac = 0.3f;       // vib_high this far from idle toward working or less
  float dry_min_high_gap = 10.0f;  // mg between idle and working vib_high needed to judge
  uint32_t dry_ms = 10000;
  uint32_t clear_ms = 3000;
  bool air_cut = true;             // GHOST_ACTIVE_DRY_RUN enabled (profile rule air_cut_detector)
  bool cavitation = false;         // DRY_RUN_CAVITATION enabled (profile rule dry_run_cavitation)
  float cav_amps_drop = 0.25f;     // current this far below the calibrated working mean
  float cav_high_rise = 0.40f;     // and vib_high this far above the working mean
  uint32_t cav_ms = 5000;
};

class FaultMatrix {
 public:
  explicit FaultMatrix(const FaultConfig& c = FaultConfig(), const WearConfig& w = WearConfig())
      : c_(c), wear_(w) {}
  void configure(const FaultConfig& c, const WearConfig& w) { c_ = c; wear_.configure(w); }

  // Call once per Features. Returns the current flag mask.
  // active_pct = posterior of ACTIVE, 0-100 (StateEngine::activeScore() * 100). Not the
  // absolute confidence: a worn tool drifts away from the calibrated working centroid,
  // so its confidence falls, but it is still far closer to ACTIVE than to IDLE or OFF.
  uint8_t update(uint32_t dt_ms, State state, bool masked, float active_pct, const Features& f,
                 const FeatModel& m) {
    const float work = sqrtf(f.v[F_VMID] * f.v[F_VMID] + f.v[F_VHIGH] * f.v[F_VHIGH]);
    const Centroid& off = m.c[0];
    const Centroid& idle = m.c[1];
    const Centroid& act = m.c[2];
    const float off_work = sqrtf(off.mean[F_VMID] * off.mean[F_VMID] + off.mean[F_VHIGH] * off.mean[F_VHIGH]);
    const float idle_work = sqrtf(idle.mean[F_VMID] * idle.mean[F_VMID] + idle.mean[F_VHIGH] * idle.mean[F_VHIGH]);
    const bool live = m.valid && !masked && f.v[F_IRMS] >= m.on_amps;

    const float top = fmaxf(m.active_amps, m.idle_amps);
    const float quiet_level = off_work + fmaxf(10.0f, c_.stall_vib_frac * (idle_work - off_work));
    const bool stall = live && f.v[F_IRMS] >= c_.stall_ratio * top && work <= quiet_level;
    step(stall_, stall_on_ms_, stall_off_ms_, stall, dt_ms, c_.stall_ms);

    const float hi_gap = act.mean[F_VHIGH] - idle.mean[F_VHIGH];
    const float amps_gate = m.idle_amps + c_.dry_amps_frac * (m.active_amps - m.idle_amps);
    const bool dry = live && !stall_ && hi_gap >= c_.dry_min_high_gap && m.active_amps > m.idle_amps &&
                     f.v[F_IRMS] >= amps_gate && f.v[F_IRMS] <= c_.stall_ratio * top &&
                     f.v[F_VHIGH] <= idle.mean[F_VHIGH] + c_.dry_vib_frac * hi_gap;
    step(dry_, dry_on_ms_, dry_off_ms_, dry && c_.air_cut, dt_ms, c_.dry_ms);

    // Pump starved of liquid: the impeller unloads (current falls) while vapour bubbles
    // collapse on it (broadband high-frequency vibration rises).
    const bool cav = live && c_.cavitation && m.active_amps > 0 && act.mean[F_VHIGH] > 0 &&
                     f.v[F_IRMS] < (1.0f - c_.cav_amps_drop) * m.active_amps &&
                     f.v[F_VHIGH] > (1.0f + c_.cav_high_rise) * act.mean[F_VHIGH];
    step(cav_, cav_on_ms_, cav_off_ms_, cav, dt_ms, c_.cav_ms);

    const bool wear = wear_.update(dt_ms / 1000.0f, state == State::ACTIVE && !masked && active_pct >= 90.0f,
                                   f.v[F_IRMS], f.v[F_VHIGH]);
    (void)wear;
    return flags();
  }
  uint8_t flags() const {
    return (stall_ ? FLT_MOTOR_STALL_JAM : 0) | (dry_ ? FLT_GHOST_ACTIVE_DRY_RUN : 0) |
           (wear_.flag() ? FLT_TOOL_BEARING_WEAR : 0) | (cav_ ? FLT_DRY_RUN_CAVITATION : 0);
  }
  const WearTracker& wear() const { return wear_; }
  void reset() { *this = FaultMatrix(c_); }

 private:
  // Set after `need` ms of the condition, cleared after clear_ms without it.
  void step(bool& flag, uint32_t& on_ms, uint32_t& off_ms, bool cond, uint32_t dt, uint32_t need) {
    if (cond) { on_ms += dt; off_ms = 0; if (on_ms >= need) flag = true; }
    else { off_ms += dt; on_ms = 0; if (off_ms >= c_.clear_ms) flag = false; }
  }
  FaultConfig c_;
  WearTracker wear_;
  bool stall_ = false, dry_ = false, cav_ = false;
  uint32_t stall_on_ms_ = 0, stall_off_ms_ = 0, dry_on_ms_ = 0, dry_off_ms_ = 0;
  uint32_t cav_on_ms_ = 0, cav_off_ms_ = 0;
};


// ---------- vibration without current: the CT is not seeing the machine ----------
//
// Working-level vibration while the current says "off" for need_ms means the CT
// is unplugged, off the wire or around live and neutral together. Floor shock
// cannot cause this: it is gated out of the features before they get here.
class CtMismatch {
 public:
  explicit CtMismatch(uint32_t need_ms = 60000, uint32_t hold_ms = 20000)
      : need_ms_(need_ms), hold_ms_(hold_ms) {}

  // work_mg = sqrt(vib_mid^2 + vib_high^2) of the current second.
  bool update(uint32_t now_ms, bool powered, float work_mg, const FeatModel& m) {
    const float off_w = sqrtf(m.c[0].mean[F_VMID] * m.c[0].mean[F_VMID] + m.c[0].mean[F_VHIGH] * m.c[0].mean[F_VHIGH]);
    const float idle_w = sqrtf(m.c[1].mean[F_VMID] * m.c[1].mean[F_VMID] + m.c[1].mean[F_VHIGH] * m.c[1].mean[F_VHIGH]);
    const float level = off_w + fmaxf(10.0f, 0.5f * (idle_w - off_w));
    if (powered || !m.valid) { shaking_ = false; return false; }
    if (work_mg >= level) {
      if (!shaking_) since_ms_ = now_ms;
      shaking_ = true;
      last_ms_ = now_ms;
    } else if (shaking_ && now_ms - last_ms_ > hold_ms_) {
      shaking_ = false;
    }
    return shaking_ && now_ms - since_ms_ >= need_ms_;
  }
  void reset() { shaking_ = false; }

 private:
  uint32_t need_ms_, hold_ms_, since_ms_ = 0, last_ms_ = 0;
  bool shaking_ = false;
};


// ---------- start-up forensics: what a motor start looked like ----------
//
// On every OFF -> ON edge, watches the 200 ms current windows (not the 1 s features,
// which smear a 2 s surge) and records two numbers:
//   inrush_peak_a   the highest RMS window of the start
//   ramp_duration_ms  time from the first powered window until the current is back
//                     within settle_ratio of its running level for two windows in a row
// A start that has not settled after timeout_ms is closed with ramp = timeout and
// timed_out = true (a locked rotor, a failing start capacitor or a drive in current limit).
// Resolution is one round, about 0.5 s.
struct StartupConfig {
  float settle_ratio = 1.15f;
  uint32_t timeout_ms = 15000;
  float min_peak_ratio = 1.2f;  // below this the "start" was a soft start: still recorded
};

class StartupForensics {
 public:
  explicit StartupForensics(const StartupConfig& c = StartupConfig()) : c_(c) {}
  void configure(const StartupConfig& c) { c_ = c; }

  // amps: RMS of the latest 200 ms window. run_amps: the machine's calibrated idle
  // current (what the start settles to). on_amps/off_amps: powered thresholds.
  // Returns true on the update that closes a start.
  bool update(uint32_t now_ms, float amps, float run_amps, float on_amps, float off_amps) {
    const bool on = on_ ? amps >= off_amps : amps >= on_amps;
    bool done = false;
    if (on && !on_ && have_prev_) {  // OFF -> ON
      capturing_ = true;
      t0_ = now_ms;
      peak_ = 0;
      calm_ = 0;
    }
    if (!on && capturing_) capturing_ = false;  // gave up: it switched off again
    on_ = on;
    have_prev_ = true;
    if (!capturing_) return false;
    if (amps > peak_) peak_ = amps;
    if (amps <= run_amps * c_.settle_ratio) calm_++; else calm_ = 0;
    if (calm_ == 1) calm_start_ = now_ms;
    if (calm_ >= 2) {
      last_peak_ = peak_;
      last_ramp_ms_ = calm_start_ - t0_;
      last_timed_out_ = false;
      done = true;
    } else if (now_ms - t0_ >= c_.timeout_ms) {
      last_peak_ = peak_;
      last_ramp_ms_ = c_.timeout_ms;
      last_timed_out_ = true;
      done = true;
    }
    if (done) { capturing_ = false; starts_++; }
    return done;
  }
  uint32_t starts() const { return starts_; }          // completed starts since boot
  float lastPeakA() const { return last_peak_; }
  uint32_t lastRampMs() const { return last_ramp_ms_; }
  bool lastTimedOut() const { return last_timed_out_; }
  bool capturing() const { return capturing_; }
  void reset() { *this = StartupForensics(c_); }

 private:
  StartupConfig c_;
  bool on_ = false, have_prev_ = false, capturing_ = false, last_timed_out_ = false;
  int calm_ = 0;
  uint32_t t0_ = 0, calm_start_ = 0, last_ramp_ms_ = 0, starts_ = 0;
  float peak_ = 0, last_peak_ = 0;
};

// ---------- machine profiles: strokes, arcs, heater trap and the profile runtime ----------

// Press strokes from accelerometer impacts. A stroke is a peak of the dynamic
// acceleration magnitude (gravity removed per capture) above thr_mg, at least
// refractory_ms after the previous one; the signal must fall below half the
// threshold before another peak can count.
//
// The firmware does not watch the accelerometer all the time (about 62% of each
// round; the rest is the current window), so some strokes land in a blind gap.
// A running press is regular: when the interval between two seen strokes is k
// times the stroke period (within 20%), the k-1 strokes in between are counted
// too. Irregular single strokes (a foot pedal) that fall in a gap are missed.
class StrokeCounter {
 public:
  void configure(float thr_mg, uint32_t refractory_ms) { thr_ = thr_mg; refr_ = refractory_ms; }

  // One accelerometer capture of n samples per axis (mg), starting at t0_ms.
  // Returns the strokes added (seen plus filled).
  int feed(const float* const axes[3], int n, float sample_hz, uint32_t t0_ms) {
    if (n <= 0 || sample_hz <= 0) return 0;
    float mean[3] = {0, 0, 0};
    for (int a = 0; a < 3; a++) {
      for (int i = 0; i < n; i++) mean[a] += axes[a][i];
      mean[a] /= n;
    }
    const uint32_t before = count_;
    armed_ = true;  // a new capture: the gap ended any ring-down we were inside
    for (int i = 0; i < n; i++) {
      float s2 = 0;
      for (int a = 0; a < 3; a++) { const float d = axes[a][i] - mean[a]; s2 += d * d; }
      const float mag = sqrtf(s2);
      const uint32_t t = t0_ms + (uint32_t)(i * 1000.0f / sample_hz);
      if (armed_ && mag >= thr_) {
        armed_ = false;
        if (seen_ && t - last_ms_ < refr_) {
          if (t - last_ms_ >= 40) double_now_ = true;  // a second impact inside one stroke
        } else {
          onStroke(t);
        }
      } else if (!armed_ && mag < 0.5f * thr_) {
        armed_ = true;
      }
    }
    return (int)(count_ - before);
  }

  uint32_t count() const { return count_; }
  uint32_t seen() const { return seen_n_; }
  uint32_t filled() const { return count_ - seen_n_; }
  uint32_t periodMs() const { return period_ms_; }
  uint32_t lastStrokeMs() const { return last_ms_; }
  bool any() const { return seen_; }
  // Double hits in at least 2 of the last 20 strokes.
  bool doubleHit() const {
    int n = 0;
    for (int i = 0; i < 20; i++) n += dh_[i];
    return n >= 2;
  }
  void reset() { *this = StrokeCounter(thr_, refr_); }
  StrokeCounter(float thr_mg = 1500.0f, uint32_t refractory_ms = 250) : thr_(thr_mg), refr_(refractory_ms) {}

 private:
  static constexpr int HIST = 8;
  static constexpr int MAX_FILL = 6;

  uint32_t estimate() const {
    if (nint_ < 2) return 0;
    uint32_t lo = 0xFFFFFFFFu;
    for (int i = 0; i < nint_; i++) lo = std::min(lo, iv_[i]);
    uint32_t v[HIST];
    int m = 0;
    for (int i = 0; i < nint_; i++) if (iv_[i] <= lo + lo * 3 / 10) v[m++] = iv_[i];
    std::sort(v, v + m);
    return v[m / 2];
  }
  static int multiple(uint32_t interval, uint32_t period) {
    if (period == 0) return 1;
    const int k = (int)((interval + period / 2) / period);
    if (k < 2 || k > MAX_FILL) return 1;
    const int32_t err = (int32_t)interval - (int32_t)(k * period);
    return (err < 0 ? -err : err) <= (int32_t)(period / 5) ? k : 1;
  }
  void onStroke(uint32_t t) {
    dh_[dh_pos_] = double_now_;
    dh_pos_ = (dh_pos_ + 1) % 20;
    double_now_ = false;
    seen_n_++;
    if (!seen_) { seen_ = true; last_ms_ = t; count_ = 1; return; }
    const uint32_t iv = t - last_ms_;
    last_ms_ = t;
    const uint32_t p = period_ms_ ? period_ms_ : estimate();
    if (p && iv > p * (MAX_FILL + 1)) {  // the press stopped and started again
      count_ += 1;
      return;
    }
    if (nint_ < HIST) iv_[nint_++] = iv;
    else { memmove(iv_, iv_ + 1, sizeof(uint32_t) * (HIST - 1)); iv_[HIST - 1] = iv; }
    raw_.push(iv);
    if (nint_ == 4 && !period_ms_) {
      // Enough intervals to know the period: recount the first ones with it.
      period_ms_ = estimate();
      count_ = 1;
      for (int i = 0; i < raw_.n; i++) count_ += multiple(raw_.v[i], period_ms_);
      return;
    }
    if (period_ms_) period_ms_ = estimate();
    count_ += multiple(iv, period_ms_);
  }
  struct Early { uint32_t v[4]; int n = 0; void push(uint32_t x) { if (n < 4) v[n++] = x; } };
  float thr_;
  uint32_t refr_;
  bool armed_ = true, seen_ = false, double_now_ = false;
  bool dh_[20] = {};
  int dh_pos_ = 0;
  uint32_t last_ms_ = 0, count_ = 0, seen_n_ = 0, period_ms_ = 0;
  uint32_t iv_[HIST] = {};
  int nint_ = 0;
  Early raw_;
};

// Welding arc from the welder's mains current (CT-only). A window's RMS squared is
// the time-average of the current squared, so a window that is a share q arc reads
// idle^2 + q (arc^2 - idle^2): arc_s adds q x dt, which keeps bead edges exact to a
// few ms instead of a whole window. The arc level is learned from whole-arc windows
// (welding settings change it). A bead is an arc lasting at least min_bead_ms, with
// flickers shorter than merge_ms joined into one.
class ArcTracker {
 public:
  void configure(float on_amps, float off_amps, uint32_t min_bead_ms, uint32_t merge_ms = 300,
                 float idle_amps = 0, float arc_amps = 0) {
    on_ = on_amps; off_ = off_amps; min_bead_ = min_bead_ms; merge_ = merge_ms;
    idle_ = idle_amps;
    level0_ = arc_amps;
    level_ = arc_amps > on_amps ? arc_amps : on_amps * 2;
  }
  void update(uint32_t now_ms, float amps, float dt_s, bool powered) {
    if (powered) powered_s_ += dt_s;
    const bool arc = arc_ ? amps >= off_ : amps >= on_;
    if (arc && arc_) level_ += 0.1f * (amps - level_);  // inside an arc: a whole-arc window
    if (powered && level_ > idle_) {
      float q = (amps * amps - idle_ * idle_) / (level_ * level_ - idle_ * idle_);
      q = q < 0.03f ? 0.0f : q > 1.0f ? 1.0f : q;
      arc_s_ += q * dt_s;
    }
    if (arc) {
      if (!in_bead_) { in_bead_ = true; bead_start_ = now_ms - (uint32_t)(dt_s * 1000); }
      last_arc_ = now_ms;
    } else if (in_bead_ && now_ms - last_arc_ >= merge_) {
      if (last_arc_ - bead_start_ >= min_bead_) beads_++;
      in_bead_ = false;
    }
    arc_ = arc;
  }
  float arcS() const { return arc_s_; }
  float poweredS() const { return powered_s_; }
  float arcOnPct() const { return powered_s_ > 0 ? 100.0f * arc_s_ / powered_s_ : 0.0f; }
  uint32_t beads() const { return beads_; }
  bool arcing() const { return arc_; }
  void reset() { ArcTracker a; a.configure(on_, off_, min_bead_, merge_, idle_, level0_); *this = a; }
  float arcLevel() const { return level_; }
  ArcTracker() {}

 private:
  float on_ = 1e9f, off_ = 1e9f, idle_ = 0, level_ = 2e9f, level0_ = 0;
  uint32_t min_bead_ = 1000, merge_ = 300;
  bool arc_ = false, in_bead_ = false;
  uint32_t bead_start_ = 0, last_arc_ = 0, beads_ = 0;
  float arc_s_ = 0, powered_s_ = 0;
};

inline float workOf(const Centroid& c) {
  return sqrtf(c.mean[F_VMID] * c.mean[F_VMID] + c.mean[F_VHIGH] * c.mean[F_VHIGH]);
}

// Everything a machine profile changes, in one place. Pure logic: the firmware
// and the simulator feed it the same windows and captures.
class ProfileRuntime {
 public:
  void begin(int profile_index) {
    idx_ = profile_index;
    p_ = &profileAt(profile_index);
    mode_ = p_->cycle_mode;
    has_override_ = false;
    strokes_ = StrokeCounter(p_->impact_min_g * 1000.0f, p_->min_cycle_ms ? p_->min_cycle_ms : 250);
    resetCounters();
  }
  // GENERIC only: the 2.2 "cycsrc" setting (0 activity, 1 current, 2 vibration).
  void setLegacySource(int src) {
    if (p_->cycle_mode != CycleMode::ACTIVITY) return;
    mode_ = src == 1 ? CycleMode::CURRENT_PULSE : src == 2 ? CycleMode::PERIODIC_SHOCK : CycleMode::ACTIVITY;
    configureCycles();
  }
  // GENERIC only: the 2.2 cycmin / cycdeb / cycspan settings.
  void overrideCycles(const CycleConfig& c) {
    if (p_->cycle_mode == CycleMode::ACTIVITY) { cyc_override_ = c; has_override_ = true; cycles_.configure(c); }
  }
  void setModel(const FeatModel& m) {
    m_ = m;
    const float gap = m.active_amps - m.idle_amps;
    const float r = p_->cycle_threshold_ratio;
    arcs_.configure(m.idle_amps + r * gap, m.idle_amps + (r - 0.15f) * gap,
                    p_->min_cycle_ms ? p_->min_cycle_ms : 1000, 300, m.idle_amps, m.active_amps);
    const float iw = workOf(m.c[1]), aw = workOf(m.c[2]);
    mech_mg_ = iw + fmaxf(10.0f, 0.3f * (aw - iw));
    configureCycles();
  }
  void resetCounters() {
    cycles_ = CycleCounter();
    configureCycles();
    strokes_.reset();
    arcs_.reset();
    stops_ = 0;
    heater_ws_ = 0;
    last_mech_ = 0;
    mech_seen_ = false;
    prev_ = State::OFF;
  }

  bool ctOnly() const { return p_->w[3] <= 0 && p_->w[4] <= 0 && p_->w[5] <= 0; }
  // Current window per round. Impact profiles shorten it to one mains cycle: the
  // flywheel current only has to say on or off, and every millisecond spent on the
  // CT is a millisecond the accelerometer cannot see a stroke.
  uint32_t ctWindowMs() const { return mode_ == CycleMode::ACCEL_IMPACT ? 20 : 200; }
  const MachineProfile& profile() const { return *p_; }
  int index() const { return idx_; }

  // Every current window. enabled: powered, sensors fine, inrush mask over.
  void onCt(uint32_t now_ms, float amps, float dt_s, bool powered, bool enabled) {
    if (mode_ == CycleMode::ARC_BURST) arcs_.update(now_ms, amps, dt_s, powered);
    if (mode_ == CycleMode::CURRENT_PULSE) cycles_.update(now_ms, amps, enabled);
  }
  // Every accelerometer capture (not called in CT-only mode).
  void onCapture(uint32_t t0_ms, uint32_t end_ms, const float* const axes[3], int n, float hz,
                 const VibBands& vb, bool enabled) {
    if (mode_ == CycleMode::ACCEL_IMPACT && enabled) strokes_.feed(axes, n, hz, t0_ms);
    if (mode_ == CycleMode::PERIODIC_SHOCK) cycles_.update(end_ms, vb.work_mg, enabled);
    if (enabled && m_.valid && vb.work_mg >= mech_mg_) { last_mech_ = end_ms; mech_seen_ = true; }
  }

  // Override of this second's verdict for StateEngine::update (force), or -1.
  // Event-driven profiles decide ACTIVE from mechanical events, not from averages:
  //  - press (flywheel_impact_primary): a stroke within idle_grace_s (at least 3 periods)
  //  - molder (heater_trap_filter): platen movement within idle_grace_s. Current alone,
  //    however high, is the barrel heaters: IDLE.
  int gate(uint32_t now_ms, const Classification& c, bool powered) const {
    (void)c;
    if (!powered) return -1;
    if (p_->rules & RULE_FLYWHEEL_IMPACT_PRIMARY) {
      const uint32_t hold = std::max<uint32_t>((uint32_t)p_->idle_grace_s * 1000u, 3 * strokes_.periodMs());
      return strokes_.any() && now_ms - strokes_.lastStrokeMs() < hold ? (int)State::ACTIVE : (int)State::IDLE;
    }
    if (p_->rules & RULE_HEATER_TRAP_FILTER) return mechRecent(now_ms) ? (int)State::ACTIVE : (int)State::IDLE;
    return -1;
  }
  bool eventDriven() const { return (p_->rules & (RULE_FLYWHEEL_IMPACT_PRIMARY | RULE_HEATER_TRAP_FILTER)) != 0; }
  bool mechRecent(uint32_t now_ms) const {
    return mech_seen_ && now_ms - last_mech_ < (uint32_t)p_->idle_grace_s * 1000u;
  }

  // Once per feature tick, after the engine. state: the engine's reported state.
  void onTick(uint32_t now_ms, float dt_s, State state, bool masked, float active_score, float watts) {
    if (mode_ == CycleMode::ACTIVITY) cycles_.update(now_ms, active_score, state != State::OFF && !masked);
    if (mode_ == CycleMode::RHYTHM_TICK && prev_ == State::ACTIVE && state != State::ACTIVE) stops_++;
    if ((p_->rules & RULE_HEATER_TRAP_FILTER) && state == State::IDLE && !mechRecent(now_ms))
      heater_ws_ += watts * dt_s;
    prev_ = state;
  }

  // Cycles, strokes, beads or loom stops, by the profile's cycle mode.
  uint32_t count() const {
    switch (mode_) {
      case CycleMode::ACCEL_IMPACT: return strokes_.count();
      case CycleMode::ARC_BURST: return arcs_.beads();
      case CycleMode::RHYTHM_TICK: return stops_;
      case CycleMode::NONE: return 0;
      default: return cycles_.count();
    }
  }
  uint32_t lastCycleMs() const {
    return mode_ == CycleMode::ACCEL_IMPACT ? strokes_.periodMs() : cycles_.lastCycleMs();
  }
  uint8_t flags() const {
    return (p_->rules & RULE_DOUBLE_HIT_WATCH) && strokes_.doubleHit() ? FLT_DOUBLE_HIT : 0;
  }
  float arcS() const { return arcs_.arcS(); }
  float heaterWs() const { return heater_ws_; }
  const StrokeCounter& strokes() const { return strokes_; }
  const ArcTracker& arcs() const { return arcs_; }
  CycleMode mode() const { return mode_; }

  // What the rest of the firmware takes from the profile.
  EngineConfig engineConfig(EngineConfig e) const {
    // Event-driven profiles already hold ACTIVE for idle_grace_s after the last event.
    e.idle_grace_ms = eventDriven() ? 2000u : (uint32_t)p_->idle_grace_s * 1000u;
    e.inrush_mask_ms = (uint32_t)(p_->inrush_mask_s * 1000.0f);
    return e;
  }
  FaultConfig faultConfig(FaultConfig f) const {
    f.air_cut = (p_->rules & RULE_AIR_CUT_DETECTOR) != 0;
    f.cavitation = (p_->rules & RULE_DRY_RUN_CAVITATION) != 0;
    return f;
  }
  AttendConfig attendConfig(AttendConfig a) const {
    a.abandon_ms = p_->abandoned_idle_min ? (uint32_t)p_->abandoned_idle_min * 60000u : 0x7FFFFFFFu;
    return a;
  }
  float knockMinMg() const { return p_->setup_knock_min_g * 1000.0f; }  // 0 = no knock detection
  float shockRatio() const { return p_->shock_ratio > 0 ? p_->shock_ratio : 1e9f; }
  bool relaxedModel() const { return eventDriven(); }
  const char* label(State s) const {
    return s == State::ACTIVE ? p_->label_active : s == State::IDLE ? p_->label_idle :
           s == State::OFF ? p_->label_off : stateName(s);
  }

 private:
  void configureCycles() {
    if (has_override_) { cycles_.configure(cyc_override_); return; }
    CycleConfig c;
    c.min_cycle_ms = p_->min_cycle_ms ? p_->min_cycle_ms : 3000;
    c.min_rel_span = p_->cycle_threshold_ratio;
    if (mode_ == CycleMode::CURRENT_PULSE) c.min_span = 0.3f;
    else if (mode_ == CycleMode::PERIODIC_SHOCK) c.min_span = 10.0f;
    else { c.min_span = 0.5f; c.min_rel_span = 0.3f; }
    cycles_.configure(c);
  }
  int idx_ = 0;
  const MachineProfile* p_ = &MACHINE_PROFILES[0];
  CycleMode mode_ = CycleMode::ACTIVITY;
  FeatModel m_;
  CycleCounter cycles_;
  StrokeCounter strokes_;
  ArcTracker arcs_;
  float mech_mg_ = 1e9f, heater_ws_ = 0;
  uint32_t last_mech_ = 0, stops_ = 0;
  bool mech_seen_ = false, has_override_ = false;
  CycleConfig cyc_override_;
  State prev_ = State::OFF;
};

// ---------- SHA-256 and HMAC-SHA256 ----------
//
// Signs telemetry so the server can tell a real monitor from anything else on
// the network, and so the API key never has to cross the wire.
class Sha256 {
 public:
  Sha256() { reset(); }
  void reset() {
    static const uint32_t init[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                     0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    memcpy(h_, init, sizeof(h_));
    total_ = 0;
    fill_ = 0;
  }
  void update(const uint8_t* d, size_t n) {
    total_ += n;
    while (n) {
      const size_t take = n < 64 - fill_ ? n : 64 - fill_;
      memcpy(buf_ + fill_, d, take);
      fill_ += take; d += take; n -= take;
      if (fill_ == 64) { block(buf_); fill_ = 0; }
    }
  }
  void finish(uint8_t out[32]) {
    const uint64_t bits = total_ * 8;
    const uint8_t one = 0x80, zero = 0;
    update(&one, 1);
    while (fill_ != 56) update(&zero, 1);
    uint8_t len[8];
    for (int i = 0; i < 8; i++) len[i] = (uint8_t)(bits >> (56 - 8 * i));
    update(len, 8);
    for (int i = 0; i < 8; i++) {
      out[4 * i] = h_[i] >> 24; out[4 * i + 1] = h_[i] >> 16;
      out[4 * i + 2] = h_[i] >> 8; out[4 * i + 3] = h_[i];
    }
  }

 private:
  static uint32_t rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
  void block(const uint8_t* p) {
    static const uint32_t K[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2};
    uint32_t w[64];
    for (int i = 0; i < 16; i++)
      w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 |
             (uint32_t)p[4 * i + 2] << 8 | p[4 * i + 3];
    for (int i = 16; i < 64; i++) {
      const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3], e = h_[4], f = h_[5], g = h_[6], h = h_[7];
    for (int i = 0; i < 64; i++) {
      const uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const uint32_t ch = (e & f) ^ (~e & g);
      const uint32_t t1 = h + S1 + ch + K[i] + w[i];
      const uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
      const uint32_t t2 = S0 + mj;
      h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h_[0] += a; h_[1] += b; h_[2] += c; h_[3] += d;
    h_[4] += e; h_[5] += f; h_[6] += g; h_[7] += h;
  }
  uint32_t h_[8];
  uint8_t buf_[64];
  uint64_t total_;
  size_t fill_;
};

inline void hmacSha256(const uint8_t* key, size_t key_len, const uint8_t* msg, size_t msg_len,
                       uint8_t out[32]) {
  uint8_t k[64] = {};
  if (key_len > 64) {
    Sha256 s;
    s.update(key, key_len);
    s.finish(k);  // 32 bytes, the rest stays zero
  } else if (key_len) {
    memcpy(k, key, key_len);
  }
  uint8_t pad[64], inner[32];
  for (int i = 0; i < 64; i++) pad[i] = k[i] ^ 0x36;
  Sha256 s;
  s.update(pad, 64);
  s.update(msg, msg_len);
  s.finish(inner);
  for (int i = 0; i < 64; i++) pad[i] = k[i] ^ 0x5c;
  s.reset();
  s.update(pad, 64);
  s.update(inner, 32);
  s.finish(out);
}

// Lower-case hex, NUL terminated: out needs 65 bytes.
inline void hmacSha256Hex(const char* key, const uint8_t* msg, size_t msg_len, char out[65]) {
  uint8_t mac[32];
  hmacSha256((const uint8_t*)key, strlen(key), msg, msg_len, mac);
  static const char hex[] = "0123456789abcdef";
  for (int i = 0; i < 32; i++) { out[2 * i] = hex[mac[i] >> 4]; out[2 * i + 1] = hex[mac[i] & 15]; }
  out[64] = 0;
}

}  // namespace mon
