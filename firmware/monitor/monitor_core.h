// Hardware-independent logic: CT scaling, RMS current, inrush handling, FFT
// band energies, state detection with hysteresis, auto-calibration maths,
// detach detection, anomaly check, outage ring buffer and wiring hints.
// No Arduino or ESP-IDF includes, so it is unit tested on a PC (CLAUDE.md).
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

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
    until_ms_ = now_ms + duration_ms;
  }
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
  uint32_t until_ms_ = 0;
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
};
constexpr int HINT_COUNT = 13;

struct DiagInput {
  bool accel_found, accel_id_ok, accel_stuck, accel_overrun;
  float bias_mv, amps, vib_mg, gravity_mg, tilt_deg;
  bool ct_overrange, calibrated, detached, wifi_connected;
  int rssi_dbm;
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
    default: return "";
  }
}

}  // namespace mon
