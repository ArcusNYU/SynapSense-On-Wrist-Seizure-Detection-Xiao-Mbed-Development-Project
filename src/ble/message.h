// Messages sent to the phone: each starts with [type], UTF-8 text, max MESSAGE_MAX_LEN (31) bytes.
#pragma once

#include <stdint.h>

#include "config.h"

struct Message {
  char text[cfg::MESSAGE_MAX_LEN + 1];
};

// Initialization: [INIT] PASS / [INIT] FAIL
Message makeInitMessage(bool passed);  // [INIT] PASS / [INIT] FAIL

// Self-Check: [BATTERY] 87% / [BATTERY] LOW / [FAIL] IMU
Message makeBatteryMessage(uint8_t percent);  // [BATTERY] 87%
Message makeBatteryLowMessage();              // [BATTERY] LOW
Message makeFailImuMessage();                 // [FAIL] IMU

// Seizure Event: [PRE] CONF: 45 Cancel if False / [CANCEL] TIME: 3 / [ALARM] 1 CONF: 71 Call 911 / [COLD] TIME: 74
Message makePreAlertMessage(uint8_t confidence);                    // [PRE] CONF: 45 Cancel if False
Message makeCancelMessage(uint16_t elapsedS);                       // [CANCEL] TIME: 3
Message makeAlarmMessage(uint16_t alarmCount, uint8_t confidence);  // [ALARM] 1 CONF: 71 Call 911
Message makeColdMessage(uint16_t elapsedS);                         // [COLD] TIME: 74
