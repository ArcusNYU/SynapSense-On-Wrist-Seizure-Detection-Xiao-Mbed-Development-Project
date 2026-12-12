
#pragma once

#include <stddef.h>
#include <stdint.h>


// IMU FIFO: 12bit = gyr: x,y,z & accel: x,y,z
struct ImuSample {
  int16_t gyro[3];
  int16_t accel[3];
};


// window(4s) feature: accRms, varRate, gyroRms, gatePassed, domFreq
struct FeatureVector {
  float accRms;      // dynamic accel rms (g): how intense the action is
  float varRate;     // accel var rate (g/s): how fast the accel changes
  float gyroRms;     // gyro rms (dps): how intense the wrist rotation is
  bool  gatePassed;  // whether all three intensity features are over the gate
  float domFreq;     // dominant frequency (Hz): only calculated when gatePassed is true, otherwise 0
};


// Process Status:
enum class State : uint8_t {
  Init,      // power on, initialize IMU
  Monitor,   // monitoring: sleep and calculate intensity features / check status when interrupted
  Confirm,   // confirming: recent 10 windows are qualified for alarm
  PreAlert,  // pre-alert: triggered (can be cancelled within 5 seconds)
  Alarm,     // alarm: officially triggered, wait for the action to cool down
  Cooldown,  // cooling: 120 s after an alarm or 5 s after a cancel, no further triggers, and review at the entry
};


// Event Types distinguished by the classifier:
// the classifier produces at most one event, and the main program sends Bluetooth messages and saves snapshots based on it
enum class EventType : uint8_t {
  None,
  PreAlert,   // enter pre-alert            → [PRE] CONF: xx Cancel if False
  Cancelled,  // cancelled during pre-alert → [CANCEL] TIME: xx
  Alarm,      // officially triggered       → [ALARM] cc CONF: xx Call 911
  Cold,       // action cooled down         → [COLD] TIME: xx
};


struct DetectionEvent {
  EventType type       = EventType::None;
  uint8_t   confidence = 0;  // PreAlert, Alarm: confidence 0–100
  uint16_t  alarmCount = 0;  // Alarm count
  uint16_t  elapsedS   = 0;  // Cancelled, Cold: elapsed seconds since pre-alert
};


// three-letter abbreviations for state, used by the serial debug output (commented out)
// inline const char* stateName(State state) {
//   switch (state) {
//     case State::Init:     return "INI";
//     case State::Monitor:  return "MON";
//     case State::Confirm:  return "CFM";
//     case State::PreAlert: return "PRE";
//     case State::Alarm:    return "ALR";
//     case State::Cooldown: return "CLD";
//   }
//   return "???";
// }
