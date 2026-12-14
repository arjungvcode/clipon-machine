// Clip-on machine monitor firmware for ESP32-S3 (Arduino core 2.0.x / 3.x).
// Board in Arduino IDE: "ESP32S3 Dev Module". Serial monitor: 115200 baud.
//
// No source edits are needed to deploy: on first boot (or with BOOT held for
// 3 s at power-up) the monitor opens a setup Wi-Fi network. See
// docs/DAY1_BRINGUP.md. Serial commands: type "help".

#include <Arduino.h>
#include <Preferences.h>

#include "app.h"
#include "hal.h"
#include "hw_config.h"
#include "monitor_core.h"

using namespace mon;

static Settings settings;

// ---------- calibration (NVS namespace "cal") ----------
struct Calibration {
  uint32_t version = 2;
  bool calibrated = false;
  Thresholds th;
  float gravity[3] = {0, 0, 0};
  float baseline[BANDS] = {0, 0, 0, 0};
  CalStats off, idle, active;
};
static Calibration cal;
static Preferences calPrefs;

static void saveCal() { calPrefs.putBytes("cal", &cal, sizeof(cal)); }
static void loadCal() {
  Calibration c;
  if (calPrefs.getBytesLength("cal") == sizeof(c)) {
    calPrefs.getBytes("cal", &c, sizeof(c));
    if (c.version == 2) cal = c;
  }
}

// ---------- shared with the network task ----------
static SemaphoreHandle_t lock;
static RingBuffer<Record, OUTBOX_LEN> outbox;
static Snapshot snap = {};
static char pendingCmd[20] = "";

bool outboxFront(Record& out) {
  xSemaphoreTake(lock, portMAX_DELAY);
  const bool ok = outbox.front(out);
  xSemaphoreGive(lock);
  return ok;
}

void outboxPop(uint32_t seq) {
  xSemaphoreTake(lock, portMAX_DELAY);
  Record r;
  // The oldest may have been dropped while it was being sent.
  if (outbox.front(r) && r.seq == seq) outbox.pop();
  xSemaphoreGive(lock);
}

Snapshot snapshot() {
  xSemaphoreTake(lock, portMAX_DELAY);
  Snapshot s = snap;
  s.queued = outbox.size();
  s.dropped = outbox.dropped();
  xSemaphoreGive(lock);
  return s;
}

void postCommand(const char* cmd) {
  xSemaphoreTake(lock, portMAX_DELAY);
  strlcpy(pendingCmd, cmd, sizeof(pendingCmd));
  xSemaphoreGive(lock);
}

// ---------- sensing ----------
constexpr int CT_SAMPLES = 800;  // 200 ms at 4 kHz: 10 cycles at 50 Hz, 12 at 60 Hz
static uint16_t ctBuf[CT_SAMPLES];
static float ax[FFT_N], ay[FFT_N], az[FFT_N];
static float fftRe[FFT_N], fftIm[FFT_N], powerBuf[FFT_N / 2];
static hal::AccelInfo accel;

struct Vibration {
  bool ok, stuck, overrun;
  Spectrum spec;
  float gravity[3];
};

static Vibration captureVibration() {
  Vibration v = {};
  if (accel.sample_hz <= 0) {
    accel = hal::accelProbe();  // try again: cable may have been plugged in
    if (accel.sample_hz <= 0) return v;
  }
  if (!hal::accelRead(ax, ay, az, FFT_N, v.overrun)) {
    accel.sample_hz = 0;  // re-probe next time
    return v;
  }
  bool varied = false;
  for (int i = 1; i < FFT_N && !varied; i++)
    varied = ax[i] != ax[0] || ay[i] != ay[0] || az[i] != az[0];
  v.stuck = !varied;
  float* axes[3] = {ax, ay, az};
  memset(powerBuf, 0, sizeof(powerBuf));
  for (int a = 0; a < 3; a++) {
    double sum = 0;
    for (int i = 0; i < FFT_N; i++) sum += axes[a][i];
    v.gravity[a] = sum / FFT_N;
    addAxisPower(axes[a], fftRe, fftIm, powerBuf);
  }
  v.spec = summarise(powerBuf, accel.sample_hz);
  v.ok = !v.stuck;
  return v;
}

// ---------- state ----------
static StateDetector detector(ACTIVE_HOLD_MS, MISMATCH_MS);
static InrushFilter inrush(INRUSH_SETTLE_MS);
static DetachDetector detach(MAX_TILT_DEG, MAX_TILT_DEG - 5);
static AnomalyDetector anomaly(ANOMALY_RATIO, ANOMALY_WINDOWS);
static CalSession calRun;
static Record acc = {};
static float activeAmpsSum = 0, activeMgSum = 0;
static int activeN = 0;
static uint32_t lastMs, lastReportMs, seqNo = 0;
static char calMessage[96] = "not calibrated";
static uint8_t calDone = 0;  // bit per finished step in this session

static void setCalMessage(const char* m) {
  strlcpy(calMessage, m, sizeof(calMessage));
  Serial.printf("Calibration: %s\n", m);
}

static void startCalStep(CalStep step) {
  calRun.start(step, millis(), CAL_STEP_MS);
  char m[96];
  snprintf(m, sizeof(m), "recording %s for %lu s", calStepName(step),
           (unsigned long)(CAL_STEP_MS / 1000));
  setCalMessage(m);
}

static void finishCalStep() {
  const CalStep step = calRun.step();
  const CalStats& st = calRun.stats();
  calRun.stop();
  if (st.n < CAL_MIN_SAMPLES) {
    setCalMessage("step failed: too few good readings (sensor fault or machine starting up)");
    return;
  }
  if (step == CalStep::OFF) {
    cal.off = st;
    memcpy(cal.gravity, st.g, sizeof(cal.gravity));  // mounted orientation
    calDone |= 1;
  } else if (step == CalStep::IDLE) {
    cal.idle = st;
    memcpy(cal.baseline, st.bands, sizeof(cal.baseline));  // healthy idle spectrum
    calDone |= 2;
  } else {
    cal.active = st;
    calDone |= 4;
  }
  char m[96];
  snprintf(m, sizeof(m), "%s done: %.2f A, %.0f mg", calStepName(step), st.amps, st.mg);
  setCalMessage(m);
  if (calDone == 7) {
    const CalResult r = computeThresholds(cal.off, cal.idle, cal.active);
    if (r.ok) {
      cal.th = r.th;
      cal.calibrated = true;
      saveCal();
      detach.reset();
      anomaly.reset();
      snprintf(m, sizeof(m), "saved: on %.2f A, work %.0f mg%s", r.th.off_amps, r.th.work_mg,
               (r.warnings & CAL_USES_CURRENT) ? " (using current)" : "");
      setCalMessage(m);
    } else {
      setCalMessage(r.message);
    }
    calDone = 0;
  } else {
    saveCal();  // keep steps done so far across a reboot
  }
}

static void runCommand(const String& c) {
  if (c == "cal_off") startCalStep(CalStep::OFF);
  else if (c == "cal_idle") startCalStep(CalStep::IDLE);
  else if (c == "cal_active") startCalStep(CalStep::ACTIVE);
  else if (c == "cal_abort") { calRun.stop(); setCalMessage("stopped"); }
  else if (c == "cal_clear") {
    cal = Calibration();
    saveCal();
    calDone = 0;
    detach.reset();
    anomaly.reset();
    setCalMessage("cleared: not calibrated");
  }
}

// ---------- serial CLI ----------
static void printDiag() {
  Serial.println(net::diagJson(snapshot()));
  const Snapshot s = snapshot();
  for (int i = 0; i < HINT_COUNT; i++)
    if (s.hints & (1u << i)) Serial.printf("  ! %s\n", hintText(1u << i));
}

static void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  const int sp = line.indexOf(' ');
  const String cmd = sp < 0 ? line : line.substring(0, sp);
  String arg = sp < 0 ? "" : line.substring(sp + 1);
  arg.trim();
  if (cmd == "diag") printDiag();
  else if (cmd == "i2c") {
    uint8_t found[16];
    const int n = hal::i2cScan(found, 16);
    Serial.printf("I2C devices: %d\n", n);
    for (int i = 0; i < n; i++) Serial.printf("  0x%02X\n", found[i]);
    accel = hal::accelProbe();
    Serial.printf("Accelerometer: %s at 0x%02X, ID 0x%02X, %.0f Hz\n", hal::accelName(accel.type),
                  accel.addr, accel.who_am_i, accel.sample_hz);
  } else if (cmd == "cal") {
    if (arg == "off" || arg == "idle" || arg == "active" || arg == "abort" || arg == "clear")
      runCommand("cal_" + arg);
    else
      Serial.printf("cal off|idle|active|abort|clear   (%s)\n", calMessage);
  } else if (cmd == "wifi") {
    if (arg == "reset") {
      settings.ssid = "";
      saveSettings(settings);
      Serial.println("Wi-Fi cleared. Restarting into setup mode.");
      delay(300);
      ESP.restart();
    }
    Serial.printf("Wi-Fi %s, RSSI %d dBm, server %s, queued %d\n",
                  net::connected() ? "connected" : "NOT connected", hal::wifiRssi(),
                  settings.server.c_str(), snapshot().queued);
  } else if (cmd == "set") {
    const int s2 = arg.indexOf(' ');
    const String err = s2 < 0 ? String("usage: set <key> <value>")
                              : applySetting(settings, arg.substring(0, s2), arg.substring(s2 + 1));
    if (err.length()) Serial.println(err);
    else {
      saveSettings(settings);
      Serial.println("Saved. CT and supply values apply now; network values after 'reset'.");
    }
  } else if (cmd == "show") Serial.println(settingsSummary(settings));
  else if (cmd == "setup") {
    Serial.println("Restarting into setup mode.");
    Preferences p;
    p.begin("boot", false);
    p.putBool("portal", true);
    p.end();
    delay(300);
    ESP.restart();
  } else if (cmd == "reset") ESP.restart();
  else if (line.length()) {
    Serial.println("Commands: diag | i2c | cal off|idle|active|abort|clear | wifi [reset] |\n"
                   "          show | set <key> <value> | setup | reset\n"
                   "Settings: ct current|voltage, turns, burden, apv, noise, phases, volts,\n"
                   "          pfidle, pfactive, device, server, apikey, admin, ssid, pass");
  }
}

// ---------- BOOT button ----------
static bool lastButton = false;
static uint32_t buttonSince = 0;

static void handleButton(uint32_t now) {
  const bool pressed = hal::bootPressed();
  if (pressed && !lastButton) buttonSince = now;
  if (!pressed && lastButton && now - buttonSince > 50 && now - buttonSince < 2000 &&
      !calRun.running()) {
    // Each press records the next step: OFF, then IDLE, then ACTIVE.
    startCalStep(!(calDone & 1) ? CalStep::OFF : !(calDone & 2) ? CalStep::IDLE : CalStep::ACTIVE);
  }
  lastButton = pressed;
}

// ---------- setup ----------
void setup() {
  Serial.begin(115200);
  delay(200);
  hal::begin();
  Serial.printf("\nClip-on machine monitor %s\n", FW_VERSION);
  loadSettings(settings);

  bool portal = !settings.configured();
  Preferences boot;
  boot.begin("boot", false);
  if (boot.getBool("portal", false)) {
    portal = true;
    boot.putBool("portal", false);
  }
  boot.end();
  const uint32_t t0 = millis();
  while (hal::bootPressed() && millis() - t0 < 3000) delay(10);
  if (hal::bootPressed()) portal = true;  // held for 3 s
  if (portal) net::runPortal(settings);   // does not return

  calPrefs.begin("cal", false);
  loadCal();
  if (cal.calibrated) strlcpy(calMessage, "calibrated", sizeof(calMessage));
  accel = hal::accelProbe();
  Serial.println(settingsSummary(settings));
  Serial.printf("Accelerometer: %s at 0x%02X, %.0f Hz\n", hal::accelName(accel.type), accel.addr,
                accel.sample_hz);

  lock = xSemaphoreCreateMutex();
  hal::watchdogBegin(WDT_TIMEOUT_S);
  hal::watchdogAddThisTask();
  net::start(settings);
  lastMs = lastReportMs = millis();
}

// ---------- loop ----------
void loop() {
  hal::watchdogFeed();
  handleSerial();
  const uint32_t now0 = millis();
  handleButton(now0);
  {
    char cmd[20];
    xSemaphoreTake(lock, portMAX_DELAY);
    strlcpy(cmd, pendingCmd, sizeof(cmd));
    pendingCmd[0] = 0;
    xSemaphoreGive(lock);
    if (cmd[0]) runCommand(cmd);
  }

  // Current: 200 ms window, own mean removed
  hal::sampleCt(ctBuf, CT_SAMPLES, 250);
  const CurrentReading cur =
      rmsCurrent(ctBuf, CT_SAMPLES, settings.ampsPerVolt(), settings.noiseAmps, ADC_LO_MV, ADC_HI_MV);
  const bool ctOk = fabsf(cur.mean_mv - BIAS_NOMINAL_MV) < 300;
  const Thresholds& th = cal.th;
  const bool settling = inrush.update(millis(), cur.amps, th.off_amps);

  hal::watchdogFeed();
  const Vibration vib = captureVibration();
  const uint32_t now = millis();

  bool detached = false;
  if (cal.calibrated && vib.ok) detached = detach.update(vib.gravity, cal.gravity);
  State state;
  if (detached) {
    state = State::DETACHED;
    detector.reset();
  } else {
    state = detector.update(now, cur.amps, vib.spec.total_mg, vib.ok && ctOk, th, !settling);
  }

  // Anomaly is judged only while idle, so cutting noise does not confuse it.
  if (state == State::IDLE && !settling && vib.spec.total_mg < th.work_mg)
    anomaly.update(vib.spec, cal.baseline);

  if (calRun.running()) {
    calRun.add(now, vib.ok && ctOk && !settling, cur.amps, vib.spec.total_mg, vib.gravity,
               vib.spec.band_mg);
    if (calRun.finished(now)) finishCalStep();
  }

  // Accumulate the report
  const float dt = (now - lastMs) / 1000.0f;
  lastMs = now;
  switch (state) {
    case State::OFF: acc.off_s += dt; break;
    case State::IDLE:
      acc.idle_s += dt;
      acc.idle_wh += estimateWatts(cur.amps, settings.volts, settings.phases, settings.pfIdle) * dt / 3600;
      break;
    case State::ACTIVE:
      acc.active_s += dt;
      acc.active_wh += estimateWatts(cur.amps, settings.volts, settings.phases, settings.pfActive) * dt / 3600;
      if (!settling) {
        activeAmpsSum += cur.amps;
        activeMgSum += vib.spec.total_mg;
        activeN++;
      }
      break;
    case State::DETACHED: acc.detached_s += dt; break;
    default: acc.fault_s += dt;
  }

  // LED: on = working, slow blink = idle, fast blink = fault/detached,
  // double blink = calibrating, off = machine off
  const uint32_t ph = now % 1000;
  bool led = state == State::ACTIVE || (state == State::IDLE && ph < 500) ||
             ((state == State::FAULT || state == State::DETACHED) && (now / 150) % 2);
  if (calRun.running()) led = ph < 100 || (ph > 200 && ph < 300);
  hal::led(led);

  // Diagnostics snapshot
  DiagInput d = {accel.type != hal::AccelType::NONE,
                 accel.type == hal::AccelType::ADXL345 || accel.type == hal::AccelType::LIS3DH,
                 vib.stuck, vib.overrun, cur.mean_mv, cur.amps, vib.spec.total_mg,
                 norm3(vib.gravity), detach.angle(), cur.overrange, cal.calibrated, detached,
                 net::connected(), hal::wifiRssi()};
  xSemaphoreTake(lock, portMAX_DELAY);
  snap.state = (uint8_t)state;
  snap.amps = cur.amps;
  snap.bias_mv = cur.mean_mv;
  snap.p2p_mv = cur.p2p_mv;
  snap.ct_ok = ctOk;
  snap.ct_overrange = cur.overrange;
  snap.inrush = settling;
  snap.vib_mg = vib.spec.total_mg;
  snap.peak_hz = vib.spec.peak_hz;
  memcpy(snap.gravity, vib.gravity, sizeof(snap.gravity));
  snap.gravity_mg = norm3(vib.gravity);
  snap.tilt_deg = cal.calibrated ? detach.angle() : 0;
  snap.accel_ok = vib.ok;
  snap.accel_stuck = vib.stuck;
  snap.accel_overrun = vib.overrun;
  snap.accel_type = (uint8_t)accel.type;
  snap.accel_addr = accel.addr;
  snap.accel_id = accel.who_am_i;
  snap.accel_hz = accel.sample_hz;
  snap.calibrated = cal.calibrated;
  snap.detached = detached;
  snap.cal_step = (uint8_t)calRun.step();
  snap.cal_remaining_ms = calRun.remainingMs(now);
  strlcpy(snap.cal_message, calMessage, sizeof(snap.cal_message));
  snap.hints = diagnose(d);
  snap.uptime_s = now / 1000;
  xSemaphoreGive(lock);
  static uint32_t lastScan = 0;
  if (now - lastScan > 10000 || lastScan == 0) {  // I2C scan for the wiring doctor
    lastScan = now;
    uint8_t found[8];
    const int n = hal::i2cScan(found, 8);
    xSemaphoreTake(lock, portMAX_DELAY);
    memcpy(snap.i2c_found, found, sizeof(found));
    snap.i2c_count = n;
    xSemaphoreGive(lock);
  }

  if (now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;
    acc.seq = ++seqNo;
    acc.end_ms = now;
    acc.amps = cur.amps;
    acc.vib_mg = vib.spec.total_mg;
    acc.peak_hz = vib.spec.peak_hz;
    acc.active_amps = activeN ? activeAmpsSum / activeN : 0;
    acc.active_mg = activeN ? activeMgSum / activeN : 0;
    acc.state = (uint8_t)state;
    acc.anomaly = anomaly.active();
    xSemaphoreTake(lock, portMAX_DELAY);
    outbox.push(acc);
    xSemaphoreGive(lock);
    acc = Record{};
    activeAmpsSum = activeMgSum = 0;
    activeN = 0;
  }
}
