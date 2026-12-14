// The single hardware config header. Pins match hardware/v2 (schematic and
// PCB) and the DevKit wiring in docs/BUILD.md. Values marked [NVS] are only
// defaults: the setup portal or the serial "set" command changes them on the
// device, so switching CT model or burden needs no code change.
#pragma once
#include <stdint.h>

#define FW_VERSION "2.1.0"

// ---- pins (ESP32-S3) ----
constexpr int PIN_CT = 4;    // ADC1_CH3. Never an ADC2 pin: ADC2 stops working with Wi-Fi on.
constexpr int PIN_SDA = 8;   // accelerometer I2C
constexpr int PIN_SCL = 9;
constexpr int PIN_LED = 21;  // status LED via 330 ohm
constexpr int PIN_BOOT = 0;  // BOOT button: hold 3 s at power-up for setup, press to calibrate

// I2C clock for the accelerometer cable. 100 kHz suits a shielded cable up to
// 1 m. It limits the sample rate: ADXL345 800 Hz / LIS3DH 400 Hz. At 400 kHz
// they run at 1600 / 1344 Hz (keep the cable short).
constexpr uint32_t I2C_HZ = 100000;

// ---- current transformer [NVS] ----
// SCT-013-000: current output, 2000 turns (100 A : 50 mA), burden on the board.
// SCT-013-030: voltage output, 30 A per volt, burden inside: set CT_IS_VOLTAGE_OUTPUT
// and remove the board's burden resistor R3.
constexpr bool CT_IS_VOLTAGE_OUTPUT = false;
constexpr float CT_TURNS_RATIO = 2000.0f;
constexpr float BURDEN_OHMS = 47.0f;            // R3: 47 ohm -> about 30 A rms range
constexpr float CT_RATED_AMPS_PER_VOLT = 30.0f; // used only for voltage-output CTs
constexpr float CT_NOISE_AMPS = 0.15f;          // reading with the machine off
// ADC limits at 11/12 dB attenuation; samples outside mean the input clipped.
constexpr float ADC_LO_MV = 120.0f;
constexpr float ADC_HI_MV = 3050.0f;
constexpr float BIAS_NOMINAL_MV = 1650.0f;

// ---- machine supply [NVS] ----
constexpr int PHASES = 3;           // 1 or 3
constexpr float LINE_VOLTS = 415.0f;
constexpr float PF_IDLE = 0.25f;    // measure with a power analyser at install
constexpr float PF_ACTIVE = 0.75f;

// ---- behaviour ----
constexpr uint32_t ACTIVE_HOLD_MS = 20000;   // gap between strokes still "working"
constexpr uint32_t MISMATCH_MS = 60000;      // vibration with no current -> FAULT
constexpr uint32_t INRUSH_SETTLE_MS = 3000;  // motor start-up surge
constexpr uint32_t CAL_STEP_MS = 20000;      // each calibration step
constexpr float MAX_TILT_DEG = 25.0f;        // detach detection
constexpr float ANOMALY_RATIO = 2.0f;
constexpr int ANOMALY_WINDOWS = 30;
constexpr uint32_t REPORT_MS = 30000;        // telemetry interval
constexpr uint32_t COMMAND_POLL_MS = 5000;   // asks the server for commands
constexpr int OUTBOX_LEN = 1440;             // 12 h of records in RAM during outages
constexpr uint32_t WDT_TIMEOUT_S = 30;

// Setup Wi-Fi (SoftAP) password. Change it before deploying, and write it on
// the enclosure label. 8+ characters.
#define SETUP_AP_PASSWORD "clipon-setup"
constexpr uint32_t PORTAL_TIMEOUT_MS = 10 * 60 * 1000;  // then reboot if already set up
