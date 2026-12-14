// Copy to config.h and edit for each machine.
#pragma once

// Which hardware is this?
//   0 = ESP32-S3-DevKitC-1 on a breadboard (docs/BUILD.md)
//   1 = USB-powered board with ADS1115 (hardware/v2)
#define HW_PCB_V2 0

// Pins, both versions
constexpr int PIN_ADXL_CS = 10;
constexpr int PIN_MOSI = 11;
constexpr int PIN_SCK = 12;
constexpr int PIN_MISO = 13;
constexpr int PIN_LED = 4;

#if HW_PCB_V2
constexpr int PIN_SDA = 8;
constexpr int PIN_SCL = 9;
constexpr uint32_t ADXL_SPI_HZ = 1000000;  // slower: the sensor is on a cable
// SCT-013-000 (100 A : 50 mA, no internal burden) with the 33 ohm on the board.
constexpr float CT_AMPS_PER_VOLT = 2000.0f / 33.0f;
#else
constexpr int PIN_CT = 1;  // ADC1 channel 0
constexpr uint32_t ADXL_SPI_HZ = 2000000;
// SCT-013-030 (30 A / 1 V) = 30.  SCT-013-050 (50 A / 1 V) = 50.
constexpr float CT_AMPS_PER_VOLT = 30.0f;
#endif
// Reading with the CT clipped on and the machine switched off.
constexpr float CT_NOISE_AMPS = 0.15f;

// Machine supply. Indian 3-phase is typically 415 V line-to-line, single 230 V.
constexpr int PHASES = 3;
constexpr float LINE_VOLTS = 415.0f;
// Power factor is not measured. An unloaded induction motor has a LOW power
// factor, so read both values with a power analyser at installation.
constexpr float PF_IDLE = 0.25f;
constexpr float PF_ACTIVE = 0.75f;

// State detection (refined by "cal idle" and "cal work")
constexpr float DEFAULT_OFF_AMPS = 0.8f;
constexpr float DEFAULT_WORK_MG = 150.0f;
constexpr uint32_t ACTIVE_HOLD_MS = 20000;  // gap between strokes still "working"
constexpr float MAX_TILT_DEG = 25.0f;       // sensor moved or fell off

// Anomaly: band vibration this many times the baseline, for this many windows
constexpr float ANOMALY_RATIO = 2.0f;
constexpr int ANOMALY_WINDOWS = 30;

constexpr uint32_t REPORT_MS = 30000;
