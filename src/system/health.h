// Self-Status Check:
// LED: yellow flash when fault occurs
#pragma once

#include <stdint.h>

// IMU status reported by the data acquisition module
void healthSetImuDown(bool down);  // true: initialization failed or no data for IMU_STALL_MS; false: IMU is back
void healthNoteSampleLoss();       // FIFO overflow, misalignment, or an I2C read that failed halfway
void healthNoteClipping();         // number of clipping sets in a batch reaches CLIP_SETS_FOR_FAULT

// true while the LED should flash yellow:
// IMU no response, sample loss or clipping since the last self-check, or low battery
bool healthHasFault();

struct SelfCheckReport {
  bool    imuFault       = false;  // send [FAIL] IMU (no response, sample loss, clipping)
  bool    batteryLow     = false;  // send [BATTERY] LOW (latched: once below BATTERY_LOW_V, set until restart)
  uint8_t batteryPercent = 0;      // send [BATTERY] xx% when not low
  float   batteryVolts   = 0.0f;   // measured voltage behind batteryPercent and batteryLow
};

// called once per self-check period: read battery, summarize faults, then clear sample loss and clipping faults
SelfCheckReport healthRunSelfCheck();

