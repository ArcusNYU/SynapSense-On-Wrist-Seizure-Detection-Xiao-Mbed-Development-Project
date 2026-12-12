#include "ble/message.h"

#include <stdio.h>

namespace {

Message fixed(const char* text) {
  Message m{};
  snprintf(m.text, sizeof(m.text), "%s", text);
  return m;
}

unsigned limit(unsigned value, unsigned maximum) { return value > maximum ? maximum : value; }

}  // namespace

Message makeInitMessage(bool passed) { return fixed(passed ? "[INIT] PASS" : "[INIT] FAIL"); }

Message makeBatteryMessage(uint8_t percent) {
  Message m{};
  snprintf(m.text, sizeof(m.text), "[BATTERY] %u%%", limit(percent, 100));
  return m;
}

Message makeBatteryLowMessage() { return fixed("[BATTERY] LOW"); }

Message makeFailImuMessage() { return fixed("[FAIL] IMU"); }

Message makePreAlertMessage(uint8_t confidence) {
  Message m{};
  snprintf(m.text, sizeof(m.text), "[PRE] CONF: %u Cancel if False", limit(confidence, 100));
  return m;
}

Message makeCancelMessage(uint16_t elapsedS) {
  Message m{};
  snprintf(m.text, sizeof(m.text), "[CANCEL] TIME: %u", limit(elapsedS, cfg::ELAPSED_MAX_S));
  return m;
}

Message makeAlarmMessage(uint16_t alarmCount, uint8_t confidence) {
  Message m{};
  snprintf(m.text, sizeof(m.text), "[ALARM] %u CONF: %u Call 911", limit(alarmCount, cfg::ALARM_COUNT_MAX),
           limit(confidence, 100));
  return m;
}

Message makeColdMessage(uint16_t elapsedS) {
  Message m{};
  snprintf(m.text, sizeof(m.text), "[COLD] TIME: %u", limit(elapsedS, cfg::ELAPSED_MAX_S));
  return m;
}
