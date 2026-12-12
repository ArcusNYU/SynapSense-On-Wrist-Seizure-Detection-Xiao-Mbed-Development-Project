#include "system/health.h"

#include "config.h"
#include "system/battery.h"

namespace {

bool imuDown         = false;  // hard fault
bool imuIssueSeen    = false;  // sample loss or clipping since the last self-check
bool batteryLowLatch = false;

}  // namespace

void healthSetImuDown(bool down) { imuDown = down; }

void healthNoteSampleLoss() { imuIssueSeen = true; }

void healthNoteClipping() { imuIssueSeen = true; }

bool healthHasFault() { return imuDown || imuIssueSeen || batteryLowLatch; }

SelfCheckReport healthRunSelfCheck() {
  SelfCheckReport report;
  report.batteryVolts   = batteryReadVolts();
  report.batteryPercent = batteryPercent(report.batteryVolts);

  // stop reminding "low battery voltage" when USB is connected:
  if (!batteryOnUsbPower() && report.batteryVolts < cfg::BATTERY_LOW_V) {
    batteryLowLatch = true;
  }
  report.batteryLow = batteryLowLatch;
  report.imuFault   = imuDown || imuIssueSeen;
  imuIssueSeen      = false;
  return report;
}

/*
 * Diagnostic Flow & Lifecycle (everything runs in the main loop):
 *
 *   [serviceImu() / startImu(), main.cpp]          [serviceSelfCheck() every 30 s, main.cpp]
 *
 *   IMU init failed / no data for 3 s                     runSelfCheck()
 *     --> healthSetImuDown(true)   imuDown = true              |
 *   IMU init succeeded                                         v
 *     --> healthSetImuDown(false)  imuDown = false        healthRunSelfCheck()
 *                                                              |
 *   Sample loss (overflow, misalignment, partial read)        +--> read battery voltage & percentage
 *     --> healthNoteSampleLoss()   imuIssueSeen = true        +--> below BATTERY_LOW_V and not on USB:
 *   Clipping (>= CLIP_SETS_FOR_FAULT sets in a batch)         |    batteryLowLatch = true (until restart)
 *     --> healthNoteClipping()     imuIssueSeen = true        +--> report.imuFault = imuDown || imuIssueSeen
 *                                                              +--> clear imuIssueSeen (one-shot faults)
 *                                                              v
 *                                                         SelfCheckReport --> runSelfCheck() sends
 *                                                                             [BATTERY] xx% / LOW, [FAIL] IMU
 *
 *   [chooseLedMode(), every loop pass]
 *     healthHasFault() = imuDown || imuIssueSeen || batteryLowLatch  --> true: LED flashes yellow
 */