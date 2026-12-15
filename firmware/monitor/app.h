// Types shared by the sensing loop (main.cpp) and the network task (net.cpp).
#pragma once
#include <Arduino.h>

#include "monitor_core.h"

// Settings kept in NVS (Preferences namespace "cfg"). Set from the setup
// portal or the serial "set" command; never compiled in.
struct Settings {
  String ssid, pass, server, apiKey, device, admin, ca;
  bool ctVoltage;
  float turns, burden, ratedApv, noiseAmps;
  int phases;
  float volts, pfIdle, pfActive;
  bool sign;                 // HMAC-SHA256 signed uploads (API key never sent)
  int cycSource;             // 0 activity score, 1 current, 2 vibration (GENERIC profile only)
  String profile;            // machine profile id (machine_profiles.h), GENERIC by default
  uint32_t idleGraceS;       // ACTIVE -> IDLE only after this many seconds
  uint32_t cycMinMs, cycDebounceMs;
  float cycMinSpan;

  float ampsPerVolt() const { return mon::ctAmpsPerVolt(ctVoltage, ratedApv, turns, burden); }
  bool configured() const {
    return ssid.length() && server.length() && apiKey.length() >= 16 && device.length();
  }
};

void loadSettings(Settings& s);
void saveSettings(const Settings& s);
// key/value from the serial "set" command or the portal. Returns "" or an error.
String applySetting(Settings& s, const String& key, const String& value);
String settingsSummary(const Settings& s);  // passwords and keys masked
bool validDeviceId(const String& id);

// One telemetry record per REPORT_MS. Field names match server/app.py.
struct Record {
  uint32_t seq, end_ms;
  float off_s, idle_s, active_s, fault_s, detached_s, idle_wh, active_wh;
  float amps, vib_mg, peak_hz, active_amps, active_mg;
  float vib_low, vib_mid, vib_high;  // mg RMS: <20 Hz, 20-120 Hz, >120 Hz (interval mean)
  float setup_s, abandoned_s;        // idle time with an operator at the machine / unattended
  uint8_t conf, flags, attend;       // classifier confidence 0-100, fault bits, Attend
  uint32_t cycles, last_cycle_ms;    // cycles counted in this interval; latest cycle time
  float inrush_peak_a;               // latest motor start: highest 200 ms RMS window
  uint32_t ramp_ms, starts;          // ...time to settle, and starts measured since boot
  bool ramp_timeout;                 // the latest start never settled
  float arc_s;                       // welder: arc-on seconds in this interval
  float heater_wh;                   // molder: idle energy with no platen movement (barrel heaters)
  float vel_mm_s;                    // ISO 20816-3 RMS velocity while powered
  char iso_zone;                     // A-D, '-' when the profile has no ISO group or nothing was measured
  int8_t profile;                    // index into MACHINE_PROFILES
  uint8_t state;
  bool anomaly;
};

// Latest readings, for /diag, the serial "diag" command and telemetry.
struct Snapshot {
  uint8_t state;
  float amps, bias_mv, p2p_mv, vib_mg, peak_hz, gravity[3], gravity_mg, tilt_deg;
  bool ct_ok, ct_overrange, inrush, accel_ok, accel_stuck, accel_overrun;
  uint8_t accel_type, accel_addr, accel_id;
  float accel_hz;
  uint8_t i2c_found[8];
  int i2c_count;
  bool calibrated, detached;
  uint8_t cal_step;
  uint32_t cal_remaining_ms;
  char cal_message[96];
  uint32_t hints;
  int queued;
  uint32_t dropped, uptime_s;
  float vib_low, vib_mid, vib_high;
  float i_std, i_crest, inrush_peak_a, low_conf_s;
  uint8_t conf, flags, attend;
  bool shock, masked;
  uint32_t cycle_count, last_cycle_ms;
  uint32_t ramp_ms, starts;     // latest motor start: time to settle; starts measured since boot
  bool ramp_timeout;
};

// Implemented in main.cpp, called from the network task (thread safe).
bool outboxFront(Record& out);
void outboxPop(uint32_t seq);
Snapshot snapshot();
void postCommand(const char* cmd);  // "cal_off", "cal_idle", "cal_active", "cal_abort", "cal_clear"

// Implemented in net.cpp.
namespace net {
void runPortal(Settings& s);  // blocking; reboots after saving
void start(const Settings& s);
bool connected();
String diagJson(const Snapshot& s);
}  // namespace net
