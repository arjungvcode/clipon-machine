// ESP32-S3 implementation of hal.h. Compiles on Arduino-ESP32 core 2.0.x
// (ESP-IDF 4.4) and 3.x (ESP-IDF 5); differences are guarded below.
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "hal.h"
#include "hw_config.h"

// Tells the Arduino core NOT to confirm a new OTA image at boot (its default), so
// that net.cpp can confirm it only after Wi-Fi and the first server heartbeat work.
// Needs a core built with CONFIG_APP_ROLLBACK_ENABLE (true for 2.0.9 and 3.x).
extern "C" bool verifyRollbackLater() { return true; }

namespace hal {

void begin() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  analogReadResolution(12);
  // 11 dB in core 2.x; core 3.x maps it to the 12 dB setting (0-3.1 V range).
  analogSetPinAttenuation(PIN_CT, ADC_11db);
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(50);
}

// ---------- watchdog ----------

void watchdogBegin(uint32_t timeout_s) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = timeout_s * 1000;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  // The core usually starts the watchdog already; then only reconfigure it.
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(timeout_s, true);  // updates it if already running
#endif
}

void watchdogAddThisTask() { esp_task_wdt_add(nullptr); }
void watchdogFeed() { esp_task_wdt_reset(); }

// ---------- current ----------

void sampleCt(uint16_t* out_mv, int n, uint32_t interval_us) {
  uint32_t next = micros();
  for (int i = 0; i < n; i++) {
    out_mv[i] = analogReadMilliVolts(PIN_CT);
    next += interval_us;
    while ((int32_t)(micros() - next) < 0) {}
  }
}

// ---------- I2C helpers ----------

static AccelInfo info = {AccelType::NONE, 0, 0, 0};

static bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static bool present(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

int i2cScan(uint8_t* found, int max_found) {
  int n = 0;
  for (uint8_t a = 0x08; a < 0x78 && n < max_found; a++)
    if (present(a)) found[n++] = a;
  return n;
}

void i2cRecover() {
  Wire.end();
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  // A slave stuck mid-byte holds SDA low; up to 9 clocks release it.
  for (int i = 0; i < 9 && digitalRead(PIN_SDA) == LOW; i++) {
    digitalWrite(PIN_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_SCL, HIGH);
    delayMicroseconds(5);
  }
  // STOP condition: SDA low to high while SCL is high.
  pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(5);
  digitalWrite(PIN_SDA, HIGH);
  delayMicroseconds(5);
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(50);
}

// ---------- accelerometers ----------
// ADXL345: ID register 0x00 = 0xE5, address 0x53 (SDO low) or 0x1D.
// LIS3DH:  WHO_AM_I 0x0F = 0x33, address 0x18 (SA0 low) or 0x19.

const char* accelName(AccelType t) {
  switch (t) {
    case AccelType::ADXL345: return "ADXL345";
    case AccelType::LIS3DH: return "LIS3DH";
    case AccelType::UNKNOWN: return "unknown";
    default: return "none";
  }
}

static uint8_t rangeG = 8;
static float lisMgPerDigit = 4.0f;

// ADXL345 DATA_FORMAT: FULL_RES (bit 3) keeps 3.9 mg per LSB at every range; bits 1:0
// select +-2/4/8/16 g. LIS3DH CTRL_REG4: FS bits 5:4, HR bit 3; mg per digit
// (12-bit, high resolution) is 2, 4 and 12 at +-4, 8 and 16 g.
static uint8_t adxlFormat() { return 0x08 | (rangeG == 4 ? 0x01 : rangeG == 8 ? 0x02 : 0x03); }
static uint8_t lisCtrl4() { return 0x08 | (rangeG == 4 ? 0x10 : rangeG == 8 ? 0x20 : 0x30); }
static void lisScale() { lisMgPerDigit = rangeG == 4 ? 2.0f : rangeG == 8 ? 4.0f : 12.0f; }

static bool setupAdxl(uint8_t addr) {
  const bool fast = I2C_HZ >= 400000;
  return writeReg(addr, 0x2D, 0x00) &&                // standby
         writeReg(addr, 0x2C, fast ? 0x0E : 0x0D) &&  // 1600 or 800 samples/s
         writeReg(addr, 0x31, adxlFormat()) &&        // full resolution, profile range
         writeReg(addr, 0x38, 0x00) &&                // FIFO bypass (clears it)
         writeReg(addr, 0x38, 0x80) &&                // FIFO stream
         writeReg(addr, 0x2D, 0x08);                  // measure
}

static bool setupLis(uint8_t addr) {
  const bool fast = I2C_HZ >= 400000;
  return writeReg(addr, 0x20, fast ? 0x97 : 0x77) &&  // 1344 or 400 Hz, XYZ on
         writeReg(addr, 0x23, lisCtrl4()) &&          // profile range, high resolution
         writeReg(addr, 0x24, 0x40) &&                // FIFO enable
         writeReg(addr, 0x2E, 0x00) &&                // bypass clears FIFO
         writeReg(addr, 0x2E, 0x80);                  // stream mode
}

bool accelSetRange(uint8_t g) {
  rangeG = (g == 4 || g == 8) ? g : 16;
  lisScale();
  if (info.sample_hz <= 0) return false;
  if (info.type == AccelType::ADXL345)
    return writeReg(info.addr, 0x2D, 0x00) && writeReg(info.addr, 0x31, adxlFormat()) &&
           writeReg(info.addr, 0x2D, 0x08);
  if (info.type == AccelType::LIS3DH) return writeReg(info.addr, 0x23, lisCtrl4());
  return false;
}
uint8_t accelRange() { return rangeG; }

AccelInfo accelProbe() {
  const bool fast = I2C_HZ >= 400000;
  lisScale();
  info = {AccelType::NONE, 0, 0, 0};
  uint8_t id = 0;
  for (uint8_t addr : {0x53, 0x1D}) {
    if (!present(addr)) continue;
    readRegs(addr, 0x00, &id, 1);
    info = {id == 0xE5 ? AccelType::ADXL345 : AccelType::UNKNOWN, addr, id, 0};
    if (id == 0xE5 && setupAdxl(addr)) info.sample_hz = fast ? 1600 : 800;
    return info;
  }
  for (uint8_t addr : {0x18, 0x19}) {
    if (!present(addr)) continue;
    readRegs(addr, 0x0F, &id, 1);
    info = {id == 0x33 ? AccelType::LIS3DH : AccelType::UNKNOWN, addr, id, 0};
    if (id == 0x33 && setupLis(addr)) info.sample_hz = fast ? 1344 : 400;
    return info;
  }
  return info;
}

bool accelRead(float* x, float* y, float* z, int n, bool& overrun) {
  overrun = false;
  if (info.sample_hz <= 0) return false;
  const uint32_t start = millis();
  const uint32_t limit_ms = (uint32_t)(n * 1000.0f / info.sample_hz) + 1000;
  int got = 0, skip = 8;  // drop the first samples while the FIFO settles
  uint8_t b[120];
  while (got < n) {
    if (millis() - start > limit_ms) { i2cRecover(); return false; }
    if (info.type == AccelType::ADXL345) {
      uint8_t st;
      if (!readRegs(info.addr, 0x39, &st, 1)) { i2cRecover(); return false; }
      int avail = st & 0x3F;
      if (avail >= 32) overrun = true;
      while (avail-- > 0 && got < n) {
        if (!readRegs(info.addr, 0x32, b, 6)) { i2cRecover(); return false; }
        if (skip > 0) { skip--; continue; }
        x[got] = (int16_t)(b[0] | b[1] << 8) * 3.9f;
        y[got] = (int16_t)(b[2] | b[3] << 8) * 3.9f;
        z[got] = (int16_t)(b[4] | b[5] << 8) * 3.9f;
        got++;
      }
    } else {
      uint8_t src;
      if (!readRegs(info.addr, 0x2F, &src, 1)) { i2cRecover(); return false; }
      if (src & 0x40) overrun = true;
      int avail = src & 0x1F;
      while (avail > 0 && got < n) {
        const int chunk = avail > 20 ? 20 : avail;  // Wire buffer limit
        if (!readRegs(info.addr, 0x28 | 0x80, b, chunk * 6)) { i2cRecover(); return false; }
        for (int i = 0; i < chunk && got < n; i++) {
          if (skip > 0) { skip--; continue; }
          const uint8_t* p = b + 6 * i;
          // 12-bit left-justified; mg per digit depends on the range
          x[got] = ((int16_t)(p[0] | p[1] << 8) >> 4) * lisMgPerDigit;
          y[got] = ((int16_t)(p[2] | p[3] << 8) >> 4) * lisMgPerDigit;
          z[got] = ((int16_t)(p[4] | p[5] << 8) >> 4) * lisMgPerDigit;
          got++;
        }
        avail -= chunk;
      }
    }
    if (got < n) delay(2);
  }
  return true;
}

// ---------- misc ----------

bool bootPressed() { return digitalRead(PIN_BOOT) == LOW; }
void led(bool on) { digitalWrite(PIN_LED, on ? HIGH : LOW); }
int wifiRssi() { return WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0; }

uint32_t freeHeap() { return ESP.getFreeHeap(); }

const char* resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default: return "OTHER";
  }
}

bool otaPendingVerify() {
  esp_ota_img_states_t st;
  const esp_partition_t* running = esp_ota_get_running_partition();
  return running && esp_ota_get_state_partition(running, &st) == ESP_OK &&
         st == ESP_OTA_IMG_PENDING_VERIFY;
}

void otaMarkValid() { esp_ota_mark_app_valid_cancel_rollback(); }

[[noreturn]] void otaRollback() {
  esp_ota_mark_app_invalid_rollback_and_reboot();
  ESP.restart();  // only reached when there is no previous image to return to
  for (;;) {}
}

}  // namespace hal
