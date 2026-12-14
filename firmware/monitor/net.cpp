// Wi-Fi, setup portal, device web pages (/, /diag, /cal, /update) and the
// telemetry/command link to the server. Runs in its own task on core 0.
#include <DNSServer.h>
#include <HTTPClient.h>
#include <HTTPUpdateServer.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <esp_random.h>

#include "app.h"
#include "hal.h"
#include "hw_config.h"

namespace net {

static Settings cfg;
static uint32_t bootId;

static String esc(const String& in) {  // HTML and JSON safe enough for our values
  String o;
  for (char c : in) {
    switch (c) {
      case '&': o += "&amp;"; break;
      case '<': o += "&lt;"; break;
      case '>': o += "&gt;"; break;
      case '"': o += "&quot;"; break;
      case '\\': o += "\\\\"; break;
      default: if ((unsigned char)c >= 0x20) o += c;
    }
  }
  return o;
}

// ---------- setup portal (SoftAP + captive DNS) ----------

static const char PORTAL_HEAD[] PROGMEM =
    "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>Clip-on monitor setup</title><style>body{font:16px system-ui;margin:16px;"
    "background:#111;color:#eee}input,select,textarea{width:100%;padding:8px;margin:4px 0 12px;"
    "background:#222;color:#eee;border:1px solid #555;border-radius:6px;box-sizing:border-box}"
    "button{padding:12px 20px;font-size:16px;background:#2d7ff9;color:#fff;border:0;"
    "border-radius:6px}.e{color:#ff8080}small{color:#999}</style>";

static String field(const char* name, const char* label, const String& value,
                    const char* type = "text", const char* note = "") {
  return String("<label>") + label + "<input name='" + name + "' type='" + type +
         "' value='" + esc(value) + "'></label>" + (*note ? String("<small>") + note + "</small><br>" : "");
}

static String portalPage(const Settings& s, const String& error) {
  String h = FPSTR(PORTAL_HEAD);
  h += "<h2>Clip-on monitor setup</h2>";
  if (error.length()) h += "<p class=e>" + esc(error) + "</p>";
  h += "<form method=post action=/save><h3>Network</h3>";
  h += field("ssid", "Wi-Fi name (2.4 GHz)", s.ssid);
  h += field("pass", "Wi-Fi password", "", "password", "Leave blank to keep the saved one.");
  h += field("server", "Server URL", s.server, "url", "For example http://192.168.1.10:8000");
  h += field("apikey", "Server API key", "", "password", "API_KEY from server/.env. Blank keeps it.");
  h += "<label>Server CA certificate (only for https)<textarea name=ca rows=4>" + esc(s.ca) +
       "</textarea></label>";
  h += "<h3>Machine</h3>";
  h += field("device", "Machine ID", s.device, "text", "Letters, digits, - and _. Example: lathe-01");
  h += field("admin", "Device admin password", "", "password",
             "For this device's web page and firmware updates. 8+ characters. Blank keeps it.");
  h += "<label>Current sensor<select name=ct><option value=current";
  h += s.ctVoltage ? ">" : " selected>";
  h += "Current output (SCT-013-000) with burden</option><option value=voltage";
  h += s.ctVoltage ? " selected>" : ">";
  h += "Voltage output (SCT-013-030 etc.)</option></select></label>";
  h += field("turns", "CT turns ratio", String(s.turns, 0), "number");
  h += field("burden", "Burden resistor (ohm)", String(s.burden, 1), "number");
  h += field("apv", "Voltage-output CT rating (A per V)", String(s.ratedApv, 1), "number");
  h += field("phases", "Phases (1 or 3)", String(s.phases), "number");
  h += field("volts", "Line voltage", String(s.volts, 0), "number");
  h += "<button>Save and restart</button></form>";
  return h;
}

void runPortal(Settings& s) {
  WiFi.mode(WIFI_AP);
  uint8_t mac[6];
  WiFi.macAddress(mac);
  char apName[24];
  snprintf(apName, sizeof(apName), "clipon-%02X%02X", mac[4], mac[5]);
  WiFi.softAP(apName, SETUP_AP_PASSWORD);
  delay(200);
  const IPAddress ip = WiFi.softAPIP();
  DNSServer dns;
  dns.start(53, "*", ip);  // every name resolves here, so phones open the page
  WebServer web(80);
  Serial.printf("SETUP MODE: join Wi-Fi '%s' (password in hw_config.h) and open http://%s/\n",
                apName, ip.toString().c_str());

  web.on("/", HTTP_GET, [&]() { web.send(200, "text/html", portalPage(s, "")); });
  web.on("/save", HTTP_POST, [&]() {
    Settings n = s;
    String err;
    const char* keys[] = {"ssid", "server", "device", "ct", "turns", "burden", "apv", "phases", "volts"};
    for (const char* k : keys) {
      if (err.length()) break;
      err = applySetting(n, k, web.arg(k));
    }
    if (!err.length() && web.arg("pass").length()) n.pass = web.arg("pass");
    if (!err.length() && web.arg("apikey").length()) err = applySetting(n, "apikey", web.arg("apikey"));
    if (!err.length() && web.arg("admin").length()) err = applySetting(n, "admin", web.arg("admin"));
    n.ca = web.arg("ca");
    n.ca.trim();
    if (!err.length() && n.server.startsWith("https://") && !n.ca.startsWith("-----BEGIN"))
      err = "An https server needs its CA certificate (PEM).";
    if (!err.length() && n.admin.length() < 8) err = "Set a device admin password (8+ characters).";
    if (!err.length() && !n.configured()) err = "Wi-Fi name, server, API key and machine ID are required.";
    if (err.length()) {
      web.send(400, "text/html", portalPage(n, err));
      return;
    }
    saveSettings(n);
    web.send(200, "text/html", String(FPSTR(PORTAL_HEAD)) +
                                   "<h2>Saved</h2><p>The monitor restarts and joins " + esc(n.ssid) +
                                   ". Reconnect your phone to your normal Wi-Fi.</p>");
    delay(1500);
    ESP.restart();
  });
  web.onNotFound([&]() {  // captive-portal checks from phones
    web.sendHeader("Location", String("http://") + ip.toString() + "/");
    web.send(302, "text/plain", "");
  });
  web.begin();

  const uint32_t start = millis();
  for (;;) {
    dns.processNextRequest();
    web.handleClient();
    hal::led((millis() / 150) % 2);  // fast blink = setup mode
    if (s.configured() && millis() - start > PORTAL_TIMEOUT_MS) ESP.restart();
    delay(2);
  }
}

// ---------- JSON ----------

String diagJson(const Snapshot& s) {
  String j;
  j.reserve(1400);
  char b[160];
  j += "{\"device\":\"" + esc(cfg.device) + "\",\"fw\":\"" FW_VERSION "\",";
  snprintf(b, sizeof(b), "\"uptime_s\":%lu,\"state\":\"%s\",", (unsigned long)s.uptime_s,
           mon::stateName((mon::State)s.state));
  j += b;
  snprintf(b, sizeof(b),
           "\"ct\":{\"amps\":%.2f,\"bias_mv\":%.0f,\"p2p_mv\":%.0f,\"ok\":%s,"
           "\"overrange\":%s,\"inrush\":%s,\"amps_per_volt\":%.2f},",
           s.amps, s.bias_mv, s.p2p_mv, s.ct_ok ? "true" : "false",
           s.ct_overrange ? "true" : "false", s.inrush ? "true" : "false", cfg.ampsPerVolt());
  j += b;
  snprintf(b, sizeof(b),
           "\"accel\":{\"type\":\"%s\",\"addr\":\"0x%02X\",\"who_am_i\":\"0x%02X\",\"hz\":%.0f,"
           "\"ok\":%s,\"stuck\":%s,\"overrun\":%s,",
           hal::accelName((hal::AccelType)s.accel_type), s.accel_addr, s.accel_id, s.accel_hz,
           s.accel_ok ? "true" : "false", s.accel_stuck ? "true" : "false",
           s.accel_overrun ? "true" : "false");
  j += b;
  snprintf(b, sizeof(b),
           "\"vib_rms_mg\":%.1f,\"peak_hz\":%.1f,\"gravity_mg\":[%.0f,%.0f,%.0f],"
           "\"gravity_total_mg\":%.0f,\"tilt_deg\":%.1f},",
           s.vib_mg, s.peak_hz, s.gravity[0], s.gravity[1], s.gravity[2], s.gravity_mg,
           s.tilt_deg);
  j += b;
  j += "\"i2c\":[";
  for (int i = 0; i < s.i2c_count; i++) {
    snprintf(b, sizeof(b), "%s\"0x%02X\"", i ? "," : "", s.i2c_found[i]);
    j += b;
  }
  snprintf(b, sizeof(b), "],\"wifi\":{\"connected\":%s,\"rssi\":%d},",
           connected() ? "true" : "false", hal::wifiRssi());
  j += b;
  snprintf(b, sizeof(b), "\"cal\":{\"calibrated\":%s,\"step\":\"%s\",\"remaining_s\":%lu,\"message\":\"",
           s.calibrated ? "true" : "false", mon::calStepName((mon::CalStep)s.cal_step),
           (unsigned long)(s.cal_remaining_ms / 1000));
  j += b;
  j += esc(s.cal_message);
  snprintf(b, sizeof(b), "\"},\"queued\":%d,\"dropped\":%lu,\"hints\":[", s.queued,
           (unsigned long)s.dropped);
  j += b;
  bool first = true;
  for (int i = 0; i < mon::HINT_COUNT; i++) {
    if (!(s.hints & (1u << i))) continue;
    j += first ? "\"" : ",\"";
    j += esc(mon::hintText(1u << i));
    j += "\"";
    first = false;
  }
  j += "]}";
  return j;
}

static String recordJson(const Record& r, const Snapshot& s) {
  char b[700];
  snprintf(b, sizeof(b),
           "{\"v\":2,\"device\":\"%s\",\"boot\":%lu,\"seq\":%lu,\"age_s\":%lu,"
           "\"off_s\":%.1f,\"idle_s\":%.1f,\"active_s\":%.1f,\"fault_s\":%.1f,"
           "\"detached_s\":%.1f,\"idle_wh\":%.3f,\"active_wh\":%.3f,\"amps\":%.2f,"
           "\"vib_mg\":%.1f,\"peak_hz\":%.1f,\"active_amps\":%.2f,\"active_mg\":%.1f,"
           "\"state\":\"%s\",\"anomaly\":%s,\"rssi\":%d,\"queued\":%d,\"fw\":\"" FW_VERSION "\","
           "\"cal\":\"%s\"}",
           cfg.device.c_str(), (unsigned long)bootId, (unsigned long)r.seq,
           (unsigned long)((millis() - r.end_ms) / 1000), r.off_s, r.idle_s, r.active_s,
           r.fault_s, r.detached_s, r.idle_wh, r.active_wh, r.amps, r.vib_mg, r.peak_hz,
           r.active_amps, r.active_mg, mon::stateName((mon::State)r.state),
           r.anomaly ? "true" : "false", hal::wifiRssi(), s.queued,
           esc(String(s.cal_message)).c_str());
  return b;
}

// ---------- HTTP client ----------

static WiFiClient plain;
static WiFiClientSecure tls;

static bool begin(HTTPClient& http, const String& url) {
  if (url.startsWith("https://")) {
    tls.setCACert(cfg.ca.c_str());
    return http.begin(tls, url);
  }
  return http.begin(plain, url);
}

// 200 = stored; 400 = the server will never accept it, so drop it too.
static bool post(const Record& r) {
  HTTPClient http;
  if (!begin(http, cfg.server + "/api/telemetry")) return false;
  http.setTimeout(5000);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-Api-Key", cfg.apiKey);
  const String body = recordJson(r, snapshot());
  const int code = http.POST(body);
  http.end();
  if (code != 200) Serial.printf("Upload failed: %d\n", code);
  return code == 200 || code == 400;
}

static void pollCommand() {
  HTTPClient http;
  if (!begin(http, cfg.server + "/api/command?device=" + cfg.device)) return;
  http.setTimeout(4000);
  http.addHeader("X-Api-Key", cfg.apiKey);
  if (http.GET() == 200) {
    const String body = http.getString();
    const int k = body.indexOf("\"cmd\":\"");
    if (k >= 0) {
      const int start = k + 7, end = body.indexOf('"', start);
      if (end > start && end - start < 20) postCommand(body.substring(start, end).c_str());
    }
  }
  http.end();
}

// ---------- device web pages (Wi-Fi client mode) ----------

static WebServer* web = nullptr;
static HTTPUpdateServer updater;

static const char DEVICE_PAGE[] PROGMEM = R"HTML(<!doctype html>
<meta name=viewport content='width=device-width,initial-scale=1'><title>Monitor</title>
<style>body{font:15px system-ui;margin:16px;background:#111;color:#eee}button{padding:10px 14px;
margin:4px;background:#2d7ff9;color:#fff;border:0;border-radius:6px}pre{background:#1b1b1b;
padding:10px;border-radius:6px;white-space:pre-wrap}.h{color:#ffb347}a{color:#8cf}</style>
<h2 id=t>Monitor</h2><p>Wiring doctor refreshes every 2 s. [SIMULATED until verified on hardware]</p>
<div id=h class=h></div>
<p>Calibration: put the machine in each condition, then press its button. Each step takes 20 s.</p>
<button onclick="c('cal_off')">1. Machine OFF</button><button onclick="c('cal_idle')">2. Running, not working</button>
<button onclick="c('cal_active')">3. Working normally</button><button onclick="c('cal_abort')">Stop</button>
<pre id=d>loading</pre><p><a href=/update>Firmware update</a></p>
<script>
function c(x){fetch('/cal?cmd='+x,{method:'POST'})}
async function r(){try{const j=await (await fetch('/diag')).json();
document.getElementById('t').textContent=j.device+': '+j.state;
document.getElementById('h').innerHTML=j.hints.map(x=>'&#9888; '+x.replace(/</g,'&lt;')).join('<br>');
document.getElementById('d').textContent=JSON.stringify(j,null,1)}catch(e){}}
r();setInterval(r,2000)</script>)HTML";

static bool authed() {
  if (web->authenticate("admin", cfg.admin.c_str())) return true;
  web->requestAuthentication();
  return false;
}

static void startWeb() {
  if (cfg.admin.length() < 8) {
    Serial.println("No admin password: device web page and OTA disabled.");
    return;
  }
  web = new WebServer(80);
  web->on("/", HTTP_GET, []() {
    if (authed()) web->send(200, "text/html", FPSTR(DEVICE_PAGE));
  });
  web->on("/diag", HTTP_GET, []() {
    if (authed()) web->send(200, "application/json", diagJson(snapshot()));
  });
  web->on("/cal", HTTP_POST, []() {
    if (!authed()) return;
    const String c = web->arg("cmd");
    if (c != "cal_off" && c != "cal_idle" && c != "cal_active" && c != "cal_abort" && c != "cal_clear") {
      web->send(400, "text/plain", "bad cmd");
      return;
    }
    postCommand(c.c_str());
    web->send(200, "text/plain", "ok");
  });
  web->on("/reboot", HTTP_POST, []() {
    if (!authed()) return;
    web->send(200, "text/plain", "restarting");
    delay(500);
    ESP.restart();
  });
  updater.setup(web, "/update", "admin", cfg.admin.c_str());  // same login
  web->begin();
}

// ---------- task ----------

static void task(void*) {
  hal::watchdogAddThisTask();
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg.device.c_str());
  WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
  uint32_t lastTry = millis(), lastPoll = 0;
  bool webStarted = false;
  for (;;) {
    hal::watchdogFeed();
    if (WiFi.status() != WL_CONNECTED) {
      if (millis() - lastTry > 15000) {
        lastTry = millis();
        WiFi.disconnect();
        WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    if (!webStarted) {
      webStarted = true;
      Serial.printf("Wi-Fi connected: http://%s/  (RSSI %d dBm)\n",
                    WiFi.localIP().toString().c_str(), WiFi.RSSI());
      startWeb();
    }
    if (web) web->handleClient();
    if (millis() - lastPoll > COMMAND_POLL_MS) {
      lastPoll = millis();
      pollCommand();
    }
    Record r;
    if (outboxFront(r)) {
      if (post(r)) outboxPop(r.seq);  // oldest first, so the server sees them in order
      else vTaskDelay(pdMS_TO_TICKS(3000));
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

bool connected() { return WiFi.status() == WL_CONNECTED; }

void start(const Settings& s) {
  cfg = s;
  bootId = esp_random();
  xTaskCreatePinnedToCore(task, "net", 12288, nullptr, 1, nullptr, 0);
}

}  // namespace net
