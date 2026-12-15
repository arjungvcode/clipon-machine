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
  s.sign = p.getBool("sign", true);
  s.cycSource = p.getInt("cycsrc", CYCLE_SOURCE);
  s.profile = p.getString("profile", "GENERIC");
  if (mon::findProfile(s.profile.c_str()) < 0) s.profile = "GENERIC";
  s.idleGraceS = p.getUInt("grace", IDLE_GRACE_S);
  s.cycMinMs = p.getUInt("cycmin", CYCLE_MIN_MS);
  s.cycDebounceMs = p.getUInt("cycdeb", CYCLE_DEBOUNCE_MS);
  s.cycMinSpan = p.getFloat("cycspan", CYCLE_MIN_SPAN);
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
  p.putBool("sign", s.sign);
  p.putInt("cycsrc", s.cycSource);
  p.putString("profile", s.profile);
  p.putUInt("grace", s.idleGraceS);
  p.putUInt("cycmin", s.cycMinMs);
  p.putUInt("cycdeb", s.cycDebounceMs);
  p.putFloat("cycspan", s.cycMinSpan);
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
    if (value != "auto" && !value.startsWith("http://") && !value.startsWith("https://"))
      return "server must be auto, http://... or https://...";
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
  } else if (key == "sign") {
    if (value != "on" && value != "off") return "sign is on or off";
    s.sign = value == "on";
  } else if (key == "profile") {
    String id = value;
    id.trim();
    id.toUpperCase();
    const int i = mon::findProfile(id.c_str());
    if (i < 0) return "profile: one of the 12 ids (type 'profiles'), or GENERIC";
    if (id != s.profile) s.idleGraceS = mon::profileAt(i).idle_grace_s;  // the profile's grace
    s.profile = id;
  } else if (key == "cycsrc") {
    if (value != "activity" && value != "current" && value != "vibration")
      return "cycsrc is activity, current or vibration";
    s.cycSource = value == "activity" ? 0 : value == "current" ? 1 : 2;
  } else if (key == "grace") {
    if (!number(value, 2, 600, f)) return "grace: 2-600 seconds";
    s.idleGraceS = (uint32_t)f;
  } else if (key == "cycmin") {
    if (!number(value, 1000, 600000, f)) return "cycmin: 1000-600000 ms";
    s.cycMinMs = (uint32_t)f;
  } else if (key == "cycdeb") {
    if (!number(value, 0, 10000, f)) return "cycdeb: 0-10000 ms";
    s.cycDebounceMs = (uint32_t)f;
  } else if (key == "cycspan") {
    if (!number(value, 0.01f, 10000, f)) return "cycspan: 0.01-10000 (A or mg)";
    s.cycMinSpan = f;
  } else {
    return "unknown setting " + key;
  }
  return "";
}

String settingsSummary(const Settings& s) {
  char buf[640];
  snprintf(buf, sizeof(buf),
           "device=%s ssid=%s server=%s apikey=%s admin=%s ca=%s\n"
           "ct=%s turns=%.0f burden=%.1f apv=%.1f -> %.2f A/V (max %.0f A rms) noise=%.2f\n"
           "phases=%d volts=%.0f pfidle=%.2f pfactive=%.2f\n"
           "sign=%s cycsrc=%s cycmin=%lu ms cycdeb=%lu ms cycspan=%.2f grace=%lu s\nprofile=%s",

           s.device.c_str(), s.ssid.c_str(), s.server.c_str(),
           s.apiKey.length() ? "set" : "missing", s.admin.length() ? "set" : "missing",
           s.ca.length() ? "set" : "none", s.ctVoltage ? "voltage" : "current", s.turns,
           s.burden, s.ratedApv, s.ampsPerVolt(),
           mon::ctMaxAmps(s.ampsPerVolt(), BIAS_NOMINAL_MV - ADC_LO_MV), s.noiseAmps,
           s.phases, s.volts, s.pfIdle, s.pfActive, s.sign ? "on" : "off",
           s.cycSource == 0 ? "activity" : s.cycSource == 1 ? "current" : "vibration",
           (unsigned long)s.cycMinMs, (unsigned long)s.cycDebounceMs, s.cycMinSpan,
           (unsigned long)s.idleGraceS, s.profile.c_str());
  return buf;
}
