// Clip-on machine monitor firmware for ESP32-S3 (Arduino core 2.0.9).
// Board in Arduino IDE: "ESP32S3 Dev Module". Serial monitor: 115200 baud.
//
// Setup:  copy config.example.h -> config.h  and  secrets.example.h -> secrets.h
// Serial commands (see docs/BUILD.md): status, cal idle, cal work, cal base,
//                                      cal clear

#include <Arduino.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <esp_random.h>

#include "monitor_core.h"
#include "config.h"
#include "secrets.h"

using namespace mon;

// ---------- ADXL345 over SPI ----------
namespace adxl {
SPISettings spi(ADXL_SPI_HZ, MSBFIRST, SPI_MODE3);
constexpr float MG_PER_LSB = 3.9f;  // full-resolution mode

void write(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(spi);
  digitalWrite(PIN_ADXL_CS, LOW);
  SPI.transfer(reg);
  SPI.transfer(val);
  digitalWrite(PIN_ADXL_CS, HIGH);
  SPI.endTransaction();
}

uint8_t read(uint8_t reg) {
  SPI.beginTransaction(spi);
  digitalWrite(PIN_ADXL_CS, LOW);
  SPI.transfer(reg | 0x80);
  const uint8_t v = SPI.transfer(0);
  digitalWrite(PIN_ADXL_CS, HIGH);
  SPI.endTransaction();
  return v;
}

void readXYZ(int16_t out[3]) {
  uint8_t b[6];
  SPI.beginTransaction(spi);
  digitalWrite(PIN_ADXL_CS, LOW);
  SPI.transfer(0x32 | 0xC0);  // read, multi-byte
  for (auto& v : b) v = SPI.transfer(0);
  digitalWrite(PIN_ADXL_CS, HIGH);
  SPI.endTransaction();
  for (int i = 0; i < 3; i++) out[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
  delayMicroseconds(5);  // FIFO needs this before the next read
}

bool begin() {
  if (read(0x00) != 0xE5) return false;  // device ID
  write(0x2D, 0x00);                     // standby while configuring
  write(0x2C, 0x0E);                     // 1600 samples/s
  write(0x31, 0x0B);                     // full resolution, +-16 g
  write(0x38, 0x00);                     // FIFO bypass (clears it)
  write(0x38, 0x80);                     // FIFO stream mode
  write(0x2D, 0x08);                     // measure
  return true;
}
}  // namespace adxl

constexpr float VIB_HZ = 1600.0f;

static float axisBuf[3][FFT_N];
static float fftRe[FFT_N], fftIm[FFT_N], powerBuf[FFT_N / 2];

// Fills one window. Returns false if the sensor is missing, stuck or overran.
bool captureVibration(Spectrum& out, float gravity[3]) {
  if (!adxl::begin()) return false;
  int n = 0, skip = 8;  // drop the first samples while the sensor settles
  int16_t raw[3];
  bool varied = false;
  int16_t first[3] = {0, 0, 0};
  const uint32_t start = millis();
  while (n < FFT_N) {
    if (millis() - start > 1500) return false;
    int avail = adxl::read(0x39) & 0x3F;
    if (avail >= 32) return false;  // fell behind: window has a gap
    while (avail-- > 0 && n < FFT_N) {
      adxl::readXYZ(raw);
      if (skip > 0) { skip--; continue; }
      if (n == 0) memcpy(first, raw, sizeof(first));
      else if (memcmp(first, raw, sizeof(first)) != 0) varied = true;
      for (int a = 0; a < 3; a++) axisBuf[a][n] = raw[a] * adxl::MG_PER_LSB;
      n++;
    }
  }
  if (!varied) return false;  // identical samples = broken wiring
  memset(powerBuf, 0, sizeof(powerBuf));
  for (int a = 0; a < 3; a++) {
    double sum = 0;
    for (int i = 0; i < FFT_N; i++) sum += axisBuf[a][i];
    gravity[a] = sum / FFT_N;
    addAxisPower(axisBuf[a], fftRe, fftIm, powerBuf);
  }
  out = summarise(powerBuf, VIB_HZ);
  return true;
}

// ---------- current ----------
bool ctOverrange = false;  // signal too large to measure correctly

#if HW_PCB_V2
namespace ads {
constexpr int ADDR = 0x48;
// AIN0 minus AIN1, +-2.048 V, continuous, 860 samples/s, comparator off
constexpr uint16_t CONFIG = 0x84E3;
constexpr float MV_PER_LSB = 0.0625f;

bool write(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)val);
  return Wire.endTransmission() == 0;
}

bool read(uint8_t reg, uint16_t& out) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADDR, 2) != 2) return false;
  const uint8_t hi = Wire.read();
  const uint8_t lo = Wire.read();
  out = (uint16_t)((hi << 8) | lo);
  return true;
}
}  // namespace ads

constexpr int CT_SAMPLES = 172;  // 200 ms at 860/s = 10 cycles at 50 Hz
static float ctBuf[CT_SAMPLES];

// ok is false if the ADC does not answer or the input has a DC offset.
CurrentReading captureCurrent(bool& ok) {
  ok = false;
  ctOverrange = false;
  uint16_t raw;
  // Writing the config every time also recovers from a brown-out of the ADC.
  if (!ads::write(0x01, ads::CONFIG) || !ads::read(0x01, raw) ||
      (raw & 0x7FFF) != (ads::CONFIG & 0x7FFF)) {
    return {0, 0};
  }
  delay(3);  // first conversion
  uint32_t next = micros();
  for (int i = 0; i < CT_SAMPLES; i++) {
    if (!ads::read(0x00, raw)) return {0, 0};
    ctBuf[i] = (int16_t)raw * ads::MV_PER_LSB;
    // Beyond this the CT input reaches the supply rails and clips.
    if (fabsf(ctBuf[i]) > 1650.0f) ctOverrange = true;
    next += 1163;
    while ((int32_t)(micros() - next) < 0) {}
  }
  const CurrentReading r = rmsCurrent(ctBuf, CT_SAMPLES, CT_AMPS_PER_VOLT, CT_NOISE_AMPS);
  ok = fabsf(r.mean_mv) < 100;
  return r;
}
#else
constexpr int CT_SAMPLES = 800;  // 200 ms at 4 kHz = 10 cycles at 50 Hz
static uint16_t ctBuf[CT_SAMPLES];

// ok is false if the bias is far from mid-rail (CT plug or bias resistors wrong).
CurrentReading captureCurrent(bool& ok) {
  uint32_t next = micros();
  for (int i = 0; i < CT_SAMPLES; i++) {
    ctBuf[i] = analogReadMilliVolts(PIN_CT);
    next += 250;
    while ((int32_t)(micros() - next) < 0) {}
  }
  const CurrentReading r = rmsCurrent(ctBuf, CT_SAMPLES, CT_AMPS_PER_VOLT, CT_NOISE_AMPS);
  ok = r.mean_mv > 1350 && r.mean_mv < 1950;
  return r;
}
#endif

// ---------- calibration (stored in flash) ----------
struct Calibration {
  Thresholds th;
  float idle_mg = 0, work_mg = 0, idle_amps = 0, work_amps = 0;
  float baseline[BANDS] = {0, 0, 0, 0};
  float gravity[3] = {0, 0, 0};
};
Calibration cal;
Preferences prefs;

void saveCal() { prefs.putBytes("cal", &cal, sizeof(cal)); }

void loadCal() {
  if (prefs.getBytesLength("cal") == sizeof(cal)) {
    prefs.getBytes("cal", &cal, sizeof(cal));
  } else {
    cal.th.off_amps = DEFAULT_OFF_AMPS;
    cal.th.work_mg = DEFAULT_WORK_MG;
  }
}

enum class CalMode { NONE, IDLE, WORK, BASE };
struct CalRun {
  CalMode mode = CalMode::NONE;
  uint32_t until = 0;
  int n = 0;
  float mg = 0, amps = 0, bands[BANDS] = {0}, g[3] = {0};
} run;

void startCal(CalMode m) {
  run = CalRun();
  run.mode = m;
  run.until = millis() + 60000;
  Serial.println("Recording for 60 s. Keep the machine in that condition.");
}

void finishCal() {
  if (run.n < 10) {
    Serial.println("Calibration failed: too few good readings.");
    run.mode = CalMode::NONE;
    return;
  }
  const float mg = run.mg / run.n, amps = run.amps / run.n;
  if (run.mode == CalMode::IDLE) {
    cal.idle_mg = mg;
    cal.idle_amps = amps;
  } else if (run.mode == CalMode::WORK) {
    cal.work_mg = mg;
    cal.work_amps = amps;
  } else {
    for (int b = 0; b < BANDS; b++) cal.baseline[b] = run.bands[b] / run.n;
    for (int a = 0; a < 3; a++) cal.gravity[a] = run.g[a] / run.n;
  }
  if (cal.idle_mg > 0 && cal.work_mg > 0) {
    if (cal.work_mg > cal.idle_mg * 1.3f) {
      // Geometric mean sits between the two levels.
      cal.th.work_mg = sqrtf(cal.idle_mg * cal.work_mg);
      Serial.printf("Work threshold set to %.0f mg\n", cal.th.work_mg);
    } else {
      Serial.println("WARNING: idle and work vibration are too similar. "
                     "Move the sensor closer to the tool/bearing and redo.");
    }
  }
  saveCal();
  Serial.printf("Saved. Average %.2f A, %.0f mg\n", amps, mg);
  run.mode = CalMode::NONE;
}

// ---------- telemetry queue (sent by a separate task) ----------
struct Record {
  uint32_t seq, end_ms;
  float off_s, idle_s, active_s, fault_s, idle_wh, active_wh;
  float amps, vib_mg, peak_hz;
  uint8_t state;
  bool anomaly;
};
constexpr int QUEUE_LEN = 1440;  // 12 hours at one record per 30 s
static Record queueBuf[QUEUE_LEN];
int qHead = 0, qCount = 0;
SemaphoreHandle_t qLock;
uint32_t bootId;

void enqueue(const Record& r) {
  xSemaphoreTake(qLock, portMAX_DELAY);
  if (qCount == QUEUE_LEN) {  // full: drop the oldest
    qHead = (qHead + 1) % QUEUE_LEN;
    qCount--;
  }
  queueBuf[(qHead + qCount) % QUEUE_LEN] = r;
  qCount++;
  xSemaphoreGive(qLock);
}

bool post(const Record& r) {
  char body[512];
  snprintf(body, sizeof(body),
           "{\"device\":\"%s\",\"boot\":%lu,\"seq\":%lu,\"age_s\":%lu,"
           "\"off_s\":%.1f,\"idle_s\":%.1f,\"active_s\":%.1f,\"fault_s\":%.1f,"
           "\"idle_wh\":%.3f,\"active_wh\":%.3f,\"amps\":%.2f,\"vib_mg\":%.1f,"
           "\"peak_hz\":%.1f,\"state\":\"%s\",\"anomaly\":%s}",
           DEVICE_ID, (unsigned long)bootId, (unsigned long)r.seq,
           (unsigned long)((millis() - r.end_ms) / 1000), r.off_s, r.idle_s,
           r.active_s, r.fault_s, r.idle_wh, r.active_wh, r.amps, r.vib_mg,
           r.peak_hz, stateName((State)r.state), r.anomaly ? "true" : "false");

  HTTPClient http;
  WiFiClient plain;
  WiFiClientSecure tls;
  const String url = SERVER_URL;
  bool ok;
  if (url.startsWith("https://")) {
    tls.setCACert(SERVER_CA_CERT);
    ok = http.begin(tls, url);
  } else {
    ok = http.begin(plain, url);
  }
  if (!ok) return false;
  http.setTimeout(5000);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-Api-Key", API_KEY);
  const int code = http.POST((uint8_t*)body, strlen(body));
  http.end();
  if (code != 200) Serial.printf("Upload failed: %d\n", code);
  // 400 means the server will never accept this record, so do not retry it.
  return code == 200 || code == 400;
}

void networkTask(void*) {
  uint32_t lastTry = 0;
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      if (millis() - lastTry > 15000) {
        lastTry = millis();
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    xSemaphoreTake(qLock, portMAX_DELAY);
    const bool have = qCount > 0;
    Record r = {};
    if (have) r = queueBuf[qHead];
    xSemaphoreGive(qLock);

    if (have && post(r)) {
      xSemaphoreTake(qLock, portMAX_DELAY);
      // The oldest entry may have been dropped while we were sending.
      if (qCount > 0 && queueBuf[qHead].seq == r.seq) {
        qHead = (qHead + 1) % QUEUE_LEN;
        qCount--;
      }
      xSemaphoreGive(qLock);
      vTaskDelay(pdMS_TO_TICKS(100));
    } else {
      vTaskDelay(pdMS_TO_TICKS(have ? 5000 : 500));
    }
  }
}

// ---------- main loop ----------
StateDetector detector(ACTIVE_HOLD_MS);
AnomalyDetector anomaly(ANOMALY_RATIO, ANOMALY_WINDOWS);
Record acc = {};
uint32_t lastMs, lastReportMs, seqNo = 0;
State state = State::OFF;
float lastAmps = 0, lastMg = 0, lastBias = 0;

void handleSerial() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n');
  c.trim();
  if (c == "cal idle") startCal(CalMode::IDLE);
  else if (c == "cal work") startCal(CalMode::WORK);
  else if (c == "cal base") startCal(CalMode::BASE);
  else if (c == "cal clear") {
    prefs.remove("cal");
    cal = Calibration();
    loadCal();
    anomaly.reset();
    Serial.println("Calibration cleared.");
  } else if (c == "status") {
    Serial.printf("state=%s amps=%.2f vib=%.0fmg bias=%.0fmV work_thr=%.0fmg "
                  "wifi=%d queued=%d\n", stateName(state), lastAmps, lastMg,
                  lastBias, cal.th.work_mg, WiFi.status() == WL_CONNECTED, qCount);
    if (ctOverrange) Serial.println("WARNING: current above CT range, reading is wrong.");
  } else {
    Serial.println("Commands: status, cal idle, cal work, cal base, cal clear");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_ADXL_CS, OUTPUT);
  digitalWrite(PIN_ADXL_CS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);  // CS is driven by hand
#if HW_PCB_V2
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
#else
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
#endif
  prefs.begin("monitor", false);
  loadCal();
  bootId = esp_random();
  qLock = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(networkTask, "net", 8192, nullptr, 1, nullptr, 0);
  lastMs = lastReportMs = millis();
}

void loop() {
  handleSerial();

  bool ctOk = false;
  const CurrentReading cur = captureCurrent(ctOk);
  Spectrum spec = {};
  float gravity[3] = {0, 0, 0};
  const bool vibOk = captureVibration(spec, gravity);
  const bool calibrated = cal.gravity[0] != 0 || cal.gravity[1] != 0 || cal.gravity[2] != 0;
  const bool mounted = !calibrated || angleDeg(gravity, cal.gravity) < MAX_TILT_DEG;

  const uint32_t now = millis();
  state = detector.update(now, cur.amps, spec.total_mg, vibOk && ctOk && mounted, cal.th);
  lastAmps = cur.amps;
  lastMg = spec.total_mg;
  lastBias = cur.mean_mv;

  // Anomaly is judged only while idle, so cutting noise does not confuse it.
  if (state == State::IDLE && spec.total_mg < cal.th.work_mg) anomaly.update(spec, cal.baseline);

  if (run.mode != CalMode::NONE) {
    if (vibOk && ctOk && cur.amps >= cal.th.off_amps) {
      run.n++;
      run.mg += spec.total_mg;
      run.amps += cur.amps;
      for (int b = 0; b < BANDS; b++) run.bands[b] += spec.band_mg[b];
      for (int a = 0; a < 3; a++) run.g[a] += gravity[a];
    }
    if ((int32_t)(now - run.until) >= 0) finishCal();
  }

  const float dt = (now - lastMs) / 1000.0f;
  lastMs = now;
  if (state == State::OFF) {
    acc.off_s += dt;
  } else if (state == State::IDLE) {
    acc.idle_s += dt;
    acc.idle_wh += estimateWatts(cur.amps, LINE_VOLTS, PHASES, PF_IDLE) * dt / 3600;
  } else if (state == State::ACTIVE) {
    acc.active_s += dt;
    acc.active_wh += estimateWatts(cur.amps, LINE_VOLTS, PHASES, PF_ACTIVE) * dt / 3600;
  } else {
    acc.fault_s += dt;
  }

  // LED: on = working, slow blink = idle, fast blink = fault, off = machine off
  const bool led = state == State::ACTIVE ||
                   (state == State::IDLE && (now / 1000) % 2) ||
                   (state == State::FAULT && (now / 200) % 2);
  digitalWrite(PIN_LED, led);

  if (now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;
    acc.seq = ++seqNo;
    acc.end_ms = now;
    acc.amps = cur.amps;
    acc.vib_mg = spec.total_mg;
    acc.peak_hz = spec.peak_hz;
    acc.state = (uint8_t)state;
    acc.anomaly = anomaly.active();
    enqueue(acc);
    acc = Record{};
  }
}
