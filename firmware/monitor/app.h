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
