// LED: blink by mbed's Ticker timer, main loop only handles mode selection.
#pragma once

#include <stdint.h>

enum class LedMode : uint8_t {
  Off,
  WaitingForPhone,    // waiting for phone: blue slow blink
  Initializing,       // initializing: blue steady
  Monitoring,         // normal monitoring: green steady
  MonitoringBleLost,  // monitoring with lost BLE: green steady, blue slow blink
  Fault,              // device fault: red and green slow blink, looks yellow
  PreAlert,           // pre-alert: only red, fast blink
  Alarm,              // alarm: only red, slow blink
};

void ledBegin();
void ledSetMode(LedMode mode);
