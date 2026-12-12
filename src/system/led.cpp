#include "system/led.h"

#include <mbed.h>

#include "config.h"
#include "pins.h"

namespace {

// LED is low-level active, so initial value 1 means off
mbed::DigitalOut red(LED_RED_PIN, 1);
mbed::DigitalOut green(LED_GREEN_PIN, 1);
mbed::DigitalOut blue(LED_BLUE_PIN, 1);
mbed::Ticker     ticker;

volatile LedMode mode  = LedMode::Off;
uint32_t         ticks = 0;  // only read/write in timer interrupt

// blink at halfTicks on, halfTicks off, return true if this tick should be on
// blinkon realized by generating a 50% duty cycle square wave:
bool blinkOn(uint32_t tick, uint8_t halfTicks) { return (tick / halfTicks) % 2 == 0; }

void show(bool r, bool g, bool b) {
  red   = r ? 0 : 1;
  green = g ? 0 : 1;
  blue  = b ? 0 : 1;
}

// run in timer interrupt: only write GPIO, no other logic
// onTick() called by mbed ISR: (<1us)
void onTick() {
  const uint32_t t    = ticks++;
  const bool     fast = blinkOn(t, cfg::LED_FAST_HALF_TICKS);
  const bool     slow = blinkOn(t, cfg::LED_SLOW_HALF_TICKS);
  switch (mode) {
    case LedMode::Off:               show(false, false, false); break;
    case LedMode::WaitingForPhone:   show(false, false, slow);  break;
    case LedMode::Initializing:      show(false, false, true);  break;
    case LedMode::Monitoring:        show(false, true, false);  break;
    case LedMode::MonitoringBleLost: show(false, true, slow);   break;
    case LedMode::Fault:             show(slow, slow, false);   break;
    case LedMode::PreAlert:          show(fast, false, false);  break;
    case LedMode::Alarm:             show(slow, false, false);  break;
  }
}

}  // namespace

// attach timer interrupt to onTick()
void ledBegin() { ticker.attach(&onTick, std::chrono::milliseconds(cfg::LED_TICK_MS)); }

// change LED mode: called by main loop
void ledSetMode(LedMode newMode) { mode = newMode; }
