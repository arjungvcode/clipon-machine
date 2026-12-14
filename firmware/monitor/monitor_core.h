// Hardware-independent logic: RMS current, FFT band energies, state detection,
// anomaly check. No Arduino includes, so it can be unit tested on a PC.
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>

namespace mon {

constexpr int FFT_N = 1024;  // must be a power of two
constexpr int BANDS = 4;
constexpr float BAND_EDGES_HZ[BANDS + 1] = {10, 50, 120, 300, 750};
constexpr float PI_F = 3.14159265358979f;

enum class State : uint8_t { OFF = 0, IDLE = 1, ACTIVE = 2, FAULT = 3 };

inline const char* stateName(State s) {
  switch (s) {
    case State::OFF: return "OFF";
    case State::IDLE: return "IDLE";
    case State::ACTIVE: return "ACTIVE";
    default: return "FAULT";
  }
}

// ---------- current ----------

struct CurrentReading {
  float mean_mv;  // DC level: about 1650 on an ESP32 pin, about 0 differential
  float amps;     // RMS amps after noise removal
};

// samples in millivolts, covering a whole number of mains cycles.
template <typename T>
inline CurrentReading rmsCurrent(const T* mv, size_t n,
                                 float amps_per_volt, float noise_amps) {
  if (n == 0) return {0, 0};
  double sum = 0, sq = 0;
  for (size_t i = 0; i < n; i++) sum += mv[i];
  const double mean = sum / n;
  for (size_t i = 0; i < n; i++) {
    const double d = mv[i] - mean;
    sq += d * d;
  }
  const float raw = (float)(sqrt(sq / n) / 1000.0) * amps_per_volt;
  const float p = raw * raw - noise_amps * noise_amps;
  return {(float)mean, p > 0 ? sqrtf(p) : 0.0f};
}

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

// Angle between two gravity vectors, to detect a magnet that moved or fell.
inline float angleDeg(const float a[3], const float b[3]) {
  const float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const float na = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  const float nb = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
  if (na < 1 || nb < 1) return 180;
  float c = dot / (na * nb);
  if (c > 1) c = 1;
  if (c < -1) c = -1;
  return acosf(c) * 180.0f / PI_F;
}

// ---------- state detection ----------

struct Thresholds {
  float off_amps = 0.8f;   // below this the machine is off
  float work_amps = 0.0f;  // 0 = current is not needed to call it working
  float work_mg = 150.0f;  // vibration above this means real work
};

// hold_ms keeps ACTIVE alive between press strokes or short tool changes.
// Working-level vibration with no current for mismatch_ms is a FAULT: the CT is
// probably unplugged or off the wire, and reporting OFF would be wrong.
class StateDetector {
 public:
  explicit StateDetector(uint32_t hold_ms = 20000, uint32_t mismatch_ms = 60000)
      : hold_ms_(hold_ms), mismatch_ms_(mismatch_ms) {}

  State update(uint32_t now_ms, float amps, float vib_mg, bool sensors_ok,
               const Thresholds& t) {
    if (!sensors_ok) { has_work_ = shaking_ = false; return State::FAULT; }
    if (amps < t.off_amps) {
      has_work_ = false;
      if (vib_mg >= t.work_mg) {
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
    if (vib_mg >= t.work_mg && amps >= t.work_amps) {
      has_work_ = true;
      last_work_ms_ = now_ms;
    }
    if (has_work_ && now_ms - last_work_ms_ <= hold_ms_) return State::ACTIVE;
    has_work_ = false;
    return State::IDLE;
  }

 private:
  uint32_t hold_ms_, mismatch_ms_;
  uint32_t last_work_ms_ = 0, shake_since_ms_ = 0, shake_last_ms_ = 0;
  bool has_work_ = false, shaking_ = false;
};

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

}  // namespace mon
