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
  uint32_t version = 5;  // 5: + machine profile and fusion weights; 4: feature centroids
  bool calibrated = false;
  int8_t profile = 0;    // the profile this calibration was recorded with
  FeatModel model;
  float gravity[3] = {0, 0, 0};
  float baseline[BANDS] = {0, 0, 0, 0};
  FeatureStats off, idle, active;  // steps recorded so far
};
static Calibration cal;
static Preferences calPrefs;

static void saveCal() { calPrefs.putBytes("cal", &cal, sizeof(cal)); }
static void loadCal() {
  Calibration c;
  if (calPrefs.getBytesLength("cal") == sizeof(c)) {
    calPrefs.getBytes("cal", &c, sizeof(c));
    if (c.version == 5) cal = c;
  }
}

// ---------- shared with the network task ----------
static SemaphoreHandle_t lock;
static RingBuffer<Record, OUTBOX_LEN> outbox;
static Snapshot snap = {};
static char pendingCmd[40] = "";  // "profile:MECHANICAL_PUNCH_PRESS" fits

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
constexpr int CT_SAMPLES = 800;  // up to 200 ms at 4 kHz: 10 cycles at 50 Hz (impact profiles use 20 ms)
static uint16_t ctBuf[CT_SAMPLES];
static float ax[BAND_FFT_N], ay[BAND_FFT_N], az[BAND_FFT_N];  // 256 samples: 320 ms at 800 Hz
static hal::AccelInfo accel;

struct Vibration {
  bool ok, stuck, overrun;
  VibBands bands;      // low / mid / high with floor-shock gating, plus the anomaly bands
  ImpactResult knocks; // tool and fixture knocks in this window
  float gravity[3];
  uint32_t t0_ms, end_ms;  // when the capture started and ended (strokes are timed from t0)
};

static ProfileRuntime prof;  // the machine profile: cycle mode, gates, arcs, strokes

static Vibration captureVibration() {
  Vibration v = {};
  v.t0_ms = millis();
  if (accel.sample_hz <= 0) {
    accel = hal::accelProbe();  // try again: cable may have been plugged in
    if (accel.sample_hz <= 0) return v;
  }
  if (!hal::accelRead(ax, ay, az, BAND_FFT_N, v.overrun)) {
    accel.sample_hz = 0;  // re-probe next time
    return v;
  }
  bool varied = false;
  for (int i = 1; i < BAND_FFT_N && !varied; i++)
    varied = ax[i] != ax[0] || ay[i] != ay[0] || az[i] != az[0];
  v.stuck = !varied;
  const float* axes[3] = {ax, ay, az};
  for (int a = 0; a < 3; a++) {
    double sum = 0;
    for (int i = 0; i < BAND_FFT_N; i++) sum += axes[a][i];
    v.gravity[a] = sum / BAND_FFT_N;
  }
  v.bands = analyzeBands(axes, BAND_FFT_N, accel.sample_hz, prof.shockRatio());
  if (prof.knockMinMg() > 0)  // 0: this profile does not use knocks (attendance by knocks off)
    v.knocks = detectImpacts(axes, BAND_FFT_N, accel.sample_hz, v.bands.shock, prof.knockMinMg());
  v.end_ms = millis();
  v.ok = !v.stuck;
  return v;
}

// ---------- state ----------
static StateEngine engine;
static FeatureAggregator features;
static AttendanceTracker attendance;
static FaultMatrix faults;
static CtMismatch ctMismatch;  // vibration with no current: the CT is not on the machine
static bool ctFault = false;
static StateDetector legacy(ACTIVE_HOLD_MS, MISMATCH_MS);  // only until the unit is calibrated
static InrushFilter inrush(INRUSH_SETTLE_MS);
static DetachDetector detach(MAX_TILT_DEG, MAX_TILT_DEG - 5);
static AnomalyDetector anomaly(ANOMALY_RATIO, ANOMALY_WINDOWS);
static CalSession calRun;
static StartupForensics startup;
static float velSq = 0, arcAtReport = 0, heaterAtReport = 0;
static int velN = 0;
static uint32_t cyclesAtReport = 0;
static float bandSum[3] = {0, 0, 0};
static int bandN = 0;
static Record acc = {};
static float activeAmpsSum = 0, activeMgSum = 0;
static int activeN = 0;
static uint8_t flagsSeen = 0, lastAttend = 0;
static uint32_t lastMs, lastTickMs, lastReportMs, seqNo = 0;
static bool wasFaulted = false;
static char calMessage[96] = "not calibrated";
static uint8_t calDone = 0;  // bit per finished step in this session

static void configureEngine() {
  EngineConfig ec;
  ec.active_entry_ms = ACTIVE_ENTRY_MS;
  ec.off_entry_ms = OFF_ENTRY_MS;
  ec = prof.engineConfig(ec);  // grace and inrush mask from the profile
  if (!prof.eventDriven()) ec.idle_grace_ms = settings.idleGraceS * 1000UL;  // "grace" can still tune it
  engine.configure(ec);
  AttendConfig ac;
  ac.abandon_ms = ABANDON_MS;
  attendance.configure(prof.attendConfig(ac));
  faults.configure(prof.faultConfig(FaultConfig()), WearConfig());
}

// Loads the profile from settings: runtime, accelerometer range, engine. A
// calibration recorded with another profile no longer applies.
static void applyProfile() {
  const int i = findProfile(settings.profile.c_str());
  prof.begin(i < 0 ? 0 : i);
  if (prof.profile().cycle_mode == CycleMode::ACTIVITY) {  // GENERIC keeps the 2.2 settings
    CycleConfig cc;
    cc.min_cycle_ms = settings.cycMinMs;
    cc.debounce_ms = settings.cycDebounceMs;
    cc.min_span = settings.cycMinSpan;
    prof.setLegacySource(settings.cycSource);
    prof.overrideCycles(cc);
  }
  hal::accelSetRange(prof.profile().accel_range_g);
  if (cal.calibrated && cal.profile != prof.index()) {
    cal.calibrated = false;
    cal.model.valid = false;
    strlcpy(calMessage, "machine type changed: run the 3 calibration steps", sizeof(calMessage));
  }
  if (cal.calibrated) prof.setModel(cal.model);
  cyclesAtReport = 0;
  arcAtReport = heaterAtReport = 0;
  configureEngine();
}

static void setCalMessage(const char* m) {
  strlcpy(calMessage, m, sizeof(calMessage));
  Serial.printf("Calibration: %s\n", m);
}

static void startCalStep(CalStep step) {
  const uint32_t ms = prof.profile().cal_step_s * 1000UL;  // long machine cycles need longer steps
  calRun.start(step, millis(), ms);
  char m[96];
  snprintf(m, sizeof(m), "recording %s for %lu s", calStepName(step), (unsigned long)(ms / 1000));
  setCalMessage(m);
}

static void finishCalStep() {
  const CalStep step = calRun.step();
  const CalStats st = calRun.stats();
  const FeatureStats fs = calRun.features();
  calRun.stop();
  if (st.n < CAL_MIN_SAMPLES || fs.n < CAL_MIN_SAMPLES) {
    setCalMessage("step failed: too few good readings (sensor fault or machine starting up)");
    return;
  }
  if (step == CalStep::OFF) {
    cal.off = fs;
    memcpy(cal.gravity, st.g, sizeof(cal.gravity));  // mounted orientation
    calDone |= 1;
  } else if (step == CalStep::IDLE) {
    cal.idle = fs;
    memcpy(cal.baseline, st.bands, sizeof(cal.baseline));  // healthy idle spectrum
    calDone |= 2;
  } else {
    cal.active = fs;
    calDone |= 4;
  }
  char m[96];
  snprintf(m, sizeof(m), "%s done: %.2f A, %.0f mg work vibration", calStepName(step), st.amps, st.mg);
  setCalMessage(m);
  if (calDone == 7) {
    const ModelResult r = buildModel(cal.off, cal.idle, cal.active, prof.profile().w, prof.relaxedModel());
    if (r.ok) {
      cal.model = r.model;
      cal.calibrated = true;
      cal.profile = (int8_t)prof.index();
      prof.setModel(cal.model);
      prof.resetCounters();
      cyclesAtReport = 0;
      arcAtReport = heaterAtReport = 0;
      saveCal();
      detach.reset();
      anomaly.reset();
      engine.reset();
      configureEngine();
      attendance.reset();
      startup.reset();
      faults.reset();
      ctMismatch.reset();
      ctFault = false;
      snprintf(m, sizeof(m), "saved: on at %.2f A, idle %.1f A, working %.1f A", r.model.on_amps,
               r.model.idle_amps, r.model.active_amps);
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
  } else if (c.startsWith("profile:")) {  // from the server's setup wizard
    const String err = applySetting(settings, "profile", c.substring(8));
    if (err.length()) { setCalMessage(err.c_str()); return; }
    saveSettings(settings);
    applyProfile();
    char m[96];
    snprintf(m, sizeof(m), "profile %s set: run the 3 calibration steps", settings.profile.c_str());
    setCalMessage(m);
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
      if (arg.substring(0, s2) == "profile") {
        applyProfile();
        const MachineProfile& p = prof.profile();
        Serial.printf("Profile %s: %s\nCT: %s\nAccelerometer (%u g range): %s\nBurden: %u ohm recommended "
                      "(set burden <ohm> to the one fitted). Now run: cal off, cal idle, cal active.\n",
                      p.id, p.name, p.ct_guide, p.accel_range_g, p.mounting_guide, p.recommended_rb_ohms);
      }
      Serial.println("Saved. CT and supply values apply now; network, signing and cycle values after 'reset'.");
    }
  } else if (cmd == "show") Serial.println(settingsSummary(settings));
  else if (cmd == "profiles") {
    for (int i = 0; i < PROFILE_COUNT; i++)
      Serial.printf("  %-24s %s%s\n", profileAt(i).id, profileAt(i).name, i == prof.index() ? "  <- current" : "");
  }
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
                   "          show | profiles | set <key> <value> | setup | reset\n"
                   "Settings: ct current|voltage, turns, burden, apv, noise, phases, volts,\n"
                   "          pfidle, pfactive, device, server (url or auto), apikey, admin, ssid, pass,\n"
                   "          sign on|off, profile <id>, grace s; GENERIC only: cycsrc, cycmin, cycdeb, cycspan");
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
  applyProfile();
  Serial.println(settingsSummary(settings));
  Serial.printf("Accelerometer: %s at 0x%02X, %.0f Hz\n", hal::accelName(accel.type), accel.addr,
                accel.sample_hz);

  lock = xSemaphoreCreateMutex();
  hal::watchdogBegin(WDT_TIMEOUT_S);
  hal::watchdogAddThisTask();
  net::start(settings);
  lastMs = lastTickMs = lastReportMs = millis();
  configureEngine();
}

// ---------- loop ----------
void loop() {
  hal::watchdogFeed();
  handleSerial();
  const uint32_t now0 = millis();
  handleButton(now0);
  {
    char cmd[40];
    xSemaphoreTake(lock, portMAX_DELAY);
    strlcpy(cmd, pendingCmd, sizeof(cmd));
    pendingCmd[0] = 0;
    xSemaphoreGive(lock);
    if (cmd[0]) runCommand(cmd);
  }

  // Current: 200 ms window (20 ms for impact profiles), own mean removed
  const int ctN = (int)prof.ctWindowMs() * 4;
  hal::sampleCt(ctBuf, ctN, 250);
  const CtWindow ct =
      ctWindow(ctBuf, ctN, settings.ampsPerVolt(), settings.noiseAmps, ADC_LO_MV, ADC_HI_MV);
  const uint32_t ctEnd = millis();
  const bool ctOk = fabsf(ct.mean_mv - BIAS_NOMINAL_MV) < 300;
  const bool settling = inrush.update(millis(), ct.amps, 0.8f);  // calibration and legacy path

  hal::watchdogFeed();
  // 256 samples, about 320 ms. CT-only profiles (welder) skip it: back-to-back current
  // windows give 200 ms arc timing, and the accelerometer, if fitted, is ignored.
  Vibration vib = {};
  if (prof.ctOnly()) {
    vib.ok = true;
    memcpy(vib.gravity, cal.gravity, sizeof(vib.gravity));
  } else {
    vib = captureVibration();
  }
  const uint32_t now = millis();
  const float dt = (now - lastMs) / 1000.0f;
  lastMs = now;
  const bool sensorsOk = vib.ok && ctOk;
  const float workMg = vib.bands.gated_mg;
  const bool useEngine = cal.calibrated && cal.model.valid;

  bool detached = false;
  if (cal.calibrated && vib.ok && !prof.ctOnly()) detached = detach.update(vib.gravity, cal.gravity);
  {
    const bool enabled = useEngine && !detached && sensorsOk && engine.powered() && !engine.masked();
    if (useEngine) prof.onCt(ctEnd, ct.amps, dt, ct.amps >= cal.model.on_amps, enabled);
    if (useEngine && !prof.ctOnly() && vib.ok) {
      const float* axes[3] = {ax, ay, az};
      prof.onCapture(vib.t0_ms, vib.end_ms, axes, BAND_FFT_N, accel.sample_hz, vib.bands, enabled);
      if (engine.powered()) { velSq += vib.bands.vel_mm_s * vib.bands.vel_mm_s; velN++; }
    }
  }
  if (vib.ok) attendance.addImpacts(now, vib.knocks.count);

  auto credit = [&](const Credit& c) {
    acc.off_s += c.s[0];
    acc.idle_s += c.s[1];
    acc.active_s += c.s[2];
    acc.idle_wh += c.ws[1] / 3600;
    acc.active_wh += c.ws[2] / 3600;
  };

  // One Features per second, only from trusted windows.
  const bool tick = (!detached && sensorsOk) ? features.add(now, ct, vib.bands) : false;
  if (useEngine && !detached && sensorsOk)  // every 200 ms window: the 1 s features smear a 2 s surge
    startup.update(now, ct.amps, cal.model.idle_amps, cal.model.on_amps, cal.model.off_amps);

  State state;
  if (detached || !sensorsOk) {
    // Not trusted: settle what the engine was still weighing, then count the gap as such.
    if (useEngine && !wasFaulted) credit(engine.flush());
    wasFaulted = true;
    state = detached ? State::DETACHED : State::FAULT;
    ctMismatch.reset();
    ctFault = false;
    (detached ? acc.detached_s : acc.fault_s) += dt;
    legacy.reset();
  } else if (!useEngine) {
    // Not calibrated yet: the simple rule, so the unit is usable on day one.
    wasFaulted = false;
    state = legacy.update(now, ct.amps, workMg, true, Thresholds(), !settling);
    switch (state) {
      case State::OFF: acc.off_s += dt; break;
      case State::IDLE:
        acc.idle_s += dt;
        acc.idle_wh += estimateWatts(ct.amps, settings.volts, settings.phases, settings.pfIdle) * dt / 3600;
        break;
      case State::ACTIVE:
        acc.active_s += dt;
        acc.active_wh += estimateWatts(ct.amps, settings.volts, settings.phases, settings.pfActive) * dt / 3600;
        break;
      default: acc.fault_s += dt;
    }
  } else {
    wasFaulted = false;
    if (tick) {
      const Features& f = features.get();
      const float tdt = (now - lastTickMs) / 1000.0f;
      lastTickMs = now;
      const Classification c0 = classify(f, cal.model);
      const float watts = estimateWatts(f.v[F_IRMS], settings.volts, settings.phases,
                                        c0.state == State::ACTIVE ? settings.pfActive : settings.pfIdle);
      const int force = prof.gate(now, c0, engine.powered() || f.v[F_IRMS] >= cal.model.on_amps);
      Credit cr = engine.update(now, tdt, f, cal.model, watts, force);
      const float work = sqrtf(f.v[F_VMID] * f.v[F_VMID] + f.v[F_VHIGH] * f.v[F_VHIGH]);
      ctFault = ctMismatch.update(now, engine.powered(), work, cal.model);
      if (ctFault) {  // working vibration for a minute with no current: sensor fault, not "off"
        acc.fault_s += cr.s[0];
        cr.s[0] = cr.ws[0] = 0;
      }
      credit(cr);
      if (engine.state() == State::ACTIVE && !engine.masked()) {
        activeAmpsSum += f.v[F_IRMS];
        activeMgSum += work;
        activeN++;
      }
      flagsSeen |= faults.update((uint32_t)(tdt * 1000), engine.state(), engine.masked(),
                                 100.0f * engine.activeScore(), f, cal.model);
      flagsSeen |= prof.flags();
      prof.onTick(now, tdt, engine.state(), engine.masked(), engine.activeScore(), watts);
      const AttendResult ar = attendance.update(
          now, engine.state(), engine.raw() == State::IDLE && engine.confidence() >= 60);
      lastAttend = (uint8_t)ar.kind;
      if (ar.kind == Attend::SETUP) acc.setup_s += tdt;
      if (ar.kind == Attend::ABANDONED) acc.abandoned_s += tdt + ar.backfill_s;
    }
    state = ctFault ? State::FAULT : engine.state();
  }

  // Anomaly is judged only while idle, so cutting noise does not confuse it.
  if (useEngine && state == State::IDLE && engine.raw() == State::IDLE && !engine.masked() && !vib.bands.shock)
    anomaly.update(vib.bands.fine, cal.baseline);

  if (calRun.running()) {
    const bool valid = sensorsOk && !settling;
    calRun.add(now, valid, ct.amps, workMg, vib.gravity, vib.bands.fine.band_mg);
    if (tick && valid) calRun.addFeatures(now, true, features.get());
    if (calRun.finished(now)) finishCalStep();
  }
  if (vib.ok) {
    bandSum[0] += vib.bands.low_mg;
    bandSum[1] += vib.bands.mid_mg;
    bandSum[2] += vib.bands.high_mg;
    bandN++;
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
                 vib.stuck, vib.overrun, ct.mean_mv, ct.amps, workMg,
                 norm3(vib.gravity), detach.angle(), ct.overrange, cal.calibrated, detached,
                 net::connected(), hal::wifiRssi()};
  d.low_confidence = useEngine && engine.lowConfidenceS() > 120;
  xSemaphoreTake(lock, portMAX_DELAY);
  snap.state = (uint8_t)state;
  snap.amps = ct.amps;
  snap.bias_mv = ct.mean_mv;
  snap.p2p_mv = ct.p2p_mv;
  snap.ct_ok = ctOk;
  snap.ct_overrange = ct.overrange;
  snap.inrush = useEngine ? engine.masked() : settling;
  snap.vib_mg = workMg;
  snap.vib_low = vib.bands.low_mg;
  snap.vib_mid = vib.bands.mid_mg;
  snap.vib_high = vib.bands.high_mg;
  snap.shock = vib.bands.shock;
  snap.i_std = features.get().v[F_ISTD];
  snap.i_crest = ct.crest;
  snap.conf = (uint8_t)(useEngine ? engine.confidence() + 0.5f : 0);
  snap.flags = faults.flags();
  snap.attend = lastAttend;
  snap.masked = useEngine && engine.masked();
  snap.low_conf_s = engine.lowConfidenceS();
  snap.cycle_count = prof.count();
  snap.inrush_peak_a = startup.lastPeakA();
  snap.ramp_ms = startup.lastRampMs();
  snap.starts = startup.starts();
  snap.ramp_timeout = startup.lastTimedOut();
  snap.last_cycle_ms = prof.lastCycleMs();
  snap.peak_hz = vib.bands.fine.peak_hz;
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
    acc.amps = ct.amps;
    acc.vib_mg = workMg;
    acc.vib_low = bandN ? bandSum[0] / bandN : 0;
    acc.vib_mid = bandN ? bandSum[1] / bandN : 0;
    acc.vib_high = bandN ? bandSum[2] / bandN : 0;
    acc.cycles = prof.count() - cyclesAtReport;  // cycles, strokes, beads or loom stops
    acc.last_cycle_ms = prof.lastCycleMs();
    acc.arc_s = prof.arcS() - arcAtReport;
    acc.heater_wh = (prof.heaterWs() - heaterAtReport) / 3600.0f;
    arcAtReport = prof.arcS();
    heaterAtReport = prof.heaterWs();
    acc.vel_mm_s = velN ? sqrtf(velSq / velN) : 0;
    acc.iso_zone = velN ? isoZone(acc.vel_mm_s, prof.profile().iso_group) : '-';
    acc.profile = (int8_t)prof.index();
    velSq = 0;
    velN = 0;
    acc.inrush_peak_a = startup.lastPeakA();
    acc.ramp_ms = startup.lastRampMs();
    acc.starts = startup.starts();
    acc.ramp_timeout = startup.lastTimedOut();
    cyclesAtReport = prof.count();
    bandSum[0] = bandSum[1] = bandSum[2] = 0;
    bandN = 0;
    acc.peak_hz = vib.bands.fine.peak_hz;
    acc.active_amps = activeN ? activeAmpsSum / activeN : 0;
    acc.active_mg = activeN ? activeMgSum / activeN : 0;
    acc.state = (uint8_t)state;
    acc.anomaly = anomaly.active();
    acc.conf = (uint8_t)(useEngine ? engine.confidence() + 0.5f : 0);
    acc.flags = flagsSeen | faults.flags();
    acc.attend = lastAttend;
    flagsSeen = 0;
    xSemaphoreTake(lock, portMAX_DELAY);
    outbox.push(acc);
    xSemaphoreGive(lock);
    acc = Record{};
    activeAmpsSum = activeMgSum = 0;
    activeN = 0;
  }
}
