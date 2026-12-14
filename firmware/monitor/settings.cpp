// Settings stored in NVS. Defaults come from hw_config.h.
#include <Preferences.h>

#include "app.h"
#include "hw_config.h"

bool validDeviceId(const String& id) {
  if (id.length() < 1 || id.length() > 32) return false;
  for (char c : id)
    if (!isalnum((unsigned char)c) && c != '-' && c != '_') return false;
  return true;
}

void loadSettings(Settings& s) {
  Preferences p;
  p.begin("cfg", true);
  s.ssid = p.getString("ssid", "");
  s.pass = p.getString("pass", "");
  s.server = p.getString("server", "");
  s.apiKey = p.getString("apikey", "");
  s.device = p.getString("device", "");
  s.admin = p.getString("admin", "");
  s.ca = p.getString("ca", "");
  s.ctVoltage = p.getBool("ctvolt", CT_IS_VOLTAGE_OUTPUT);
  s.turns = p.getFloat("turns", CT_TURNS_RATIO);
  s.burden = p.getFloat("burden", BURDEN_OHMS);
  s.ratedApv = p.getFloat("apv", CT_RATED_AMPS_PER_VOLT);
  s.noiseAmps = p.getFloat("noise", CT_NOISE_AMPS);
  s.phases = p.getInt("phases", PHASES);
  s.volts = p.getFloat("volts", LINE_VOLTS);
  s.pfIdle = p.getFloat("pfidle", PF_IDLE);
  s.pfActive = p.getFloat("pfact", PF_ACTIVE);
  p.end();
}

void saveSettings(const Settings& s) {
  Preferences p;
  p.begin("cfg", false);
  p.putString("ssid", s.ssid);
  p.putString("pass", s.pass);
  p.putString("server", s.server);
  p.putString("apikey", s.apiKey);
  p.putString("device", s.device);
  p.putString("admin", s.admin);
  p.putString("ca", s.ca);
  p.putBool("ctvolt", s.ctVoltage);
  p.putFloat("turns", s.turns);
  p.putFloat("burden", s.burden);
  p.putFloat("apv", s.ratedApv);
  p.putFloat("noise", s.noiseAmps);
  p.putInt("phases", s.phases);
  p.putFloat("volts", s.volts);
  p.putFloat("pfidle", s.pfIdle);
  p.putFloat("pfact", s.pfActive);
  p.end();
}

static bool number(const String& v, float lo, float hi, float& out) {
  char* end = nullptr;
  out = strtof(v.c_str(), &end);
  return end && *end == 0 && v.length() && out >= lo && out <= hi;
}

String applySetting(Settings& s, const String& key, const String& value) {
  float f;
  if (key == "ssid") s.ssid = value;
  else if (key == "pass") s.pass = value;
  else if (key == "server") {
    if (!value.startsWith("http://") && !value.startsWith("https://"))
      return "server must start with http:// or https://";
    s.server = value;
    while (s.server.endsWith("/")) s.server.remove(s.server.length() - 1);
  } else if (key == "apikey") {
    if (value.length() < 16) return "API key needs 16+ characters";
    s.apiKey = value;
  } else if (key == "device") {
    if (!validDeviceId(value)) return "device id: 1-32 of A-Z a-z 0-9 - _";
    s.device = value;
  } else if (key == "admin") {
    if (value.length() < 8) return "admin password needs 8+ characters";
    s.admin = value;
  } else if (key == "ct") {
    if (value != "current" && value != "voltage") return "ct is current or voltage";
    s.ctVoltage = value == "voltage";
  } else if (key == "turns") {
    if (!number(value, 100, 10000, f)) return "turns: 100-10000";
    s.turns = f;
  } else if (key == "burden") {
    if (!number(value, 1, 1000, f)) return "burden: 1-1000 ohm";
    s.burden = f;
  } else if (key == "apv") {
    if (!number(value, 1, 500, f)) return "apv: 1-500 A/V";
    s.ratedApv = f;
  } else if (key == "noise") {
    if (!number(value, 0, 5, f)) return "noise: 0-5 A";
    s.noiseAmps = f;
  } else if (key == "phases") {
    if (value != "1" && value != "3") return "phases: 1 or 3";
    s.phases = value.toInt();
  } else if (key == "volts") {
    if (!number(value, 50, 1000, f)) return "volts: 50-1000";
    s.volts = f;
  } else if (key == "pfidle") {
    if (!number(value, 0.05f, 1, f)) return "pfidle: 0.05-1";
    s.pfIdle = f;
  } else if (key == "pfactive") {
    if (!number(value, 0.05f, 1, f)) return "pfactive: 0.05-1";
    s.pfActive = f;
  } else {
    return "unknown setting " + key;
  }
  return "";
}

String settingsSummary(const Settings& s) {
  char buf[400];
  snprintf(buf, sizeof(buf),
           "device=%s ssid=%s server=%s apikey=%s admin=%s ca=%s\n"
           "ct=%s turns=%.0f burden=%.1f apv=%.1f -> %.2f A/V (max %.0f A rms) noise=%.2f\n"
           "phases=%d volts=%.0f pfidle=%.2f pfactive=%.2f",
           s.device.c_str(), s.ssid.c_str(), s.server.c_str(),
           s.apiKey.length() ? "set" : "missing", s.admin.length() ? "set" : "missing",
           s.ca.length() ? "set" : "none", s.ctVoltage ? "voltage" : "current", s.turns,
           s.burden, s.ratedApv, s.ampsPerVolt(),
           mon::ctMaxAmps(s.ampsPerVolt(), BIAS_NOMINAL_MV - ADC_LO_MV), s.noiseAmps,
           s.phases, s.volts, s.pfIdle, s.pfActive);
  return buf;
}
