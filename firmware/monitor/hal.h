// Hardware abstraction: everything that touches ESP32 peripherals. The logic
// in monitor_core.h never includes this. Implemented in hal_esp32.cpp for
// Arduino-ESP32 core 2.0.x and 3.x.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace hal {

void begin();  // pins, ADC, I2C

// Task watchdog. Each task that calls watchdogAddThisTask() must feed it.
void watchdogBegin(uint32_t timeout_s);
void watchdogAddThisTask();
void watchdogFeed();

// Factory-calibrated millivolts on the CT pin, one sample every interval_us.
void sampleCt(uint16_t* out_mv, int n, uint32_t interval_us);

enum class AccelType : uint8_t { NONE = 0, ADXL345, LIS3DH, UNKNOWN };
struct AccelInfo {
  AccelType type;
  uint8_t addr;       // I2C address, 0 if none
  uint8_t who_am_i;   // ID register value
  float sample_hz;
};
const char* accelName(AccelType t);

// Finds the accelerometer on I2C, checks its ID and configures it.
AccelInfo accelProbe();
// Full-scale range in g (4, 8 or 16; anything else is treated as 16). Stored and
// re-applied by accelProbe(). Returns false if no accelerometer answers.
bool accelSetRange(uint8_t g);
uint8_t accelRange();
// Fills n samples per axis in mg. Returns false on bus error or timeout (the
// bus is then recovered). overrun is set if the FIFO overflowed.
bool accelRead(float* x_mg, float* y_mg, float* z_mg, int n, bool& overrun);

int i2cScan(uint8_t* found, int max_found);
void i2cRecover();  // clocks out a stuck slave, then restarts the bus

bool bootPressed();
void led(bool on);
int wifiRssi();  // 0 when not connected

// ---- device health and OTA safety ----
uint32_t freeHeap();
const char* resetReason();     // "POWERON", "SW", "PANIC", "TASK_WDT", "BROWNOUT", ...
bool otaPendingVerify();       // true while a freshly flashed image is on trial
void otaMarkValid();           // cancels the rollback: call only once the unit is proven good
[[noreturn]] void otaRollback();  // marks the image bad and reboots into the previous one

}  // namespace hal
