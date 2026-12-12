#include "system/button.h"

#include <mbed.h>

#include "config.h"
#include "pins.h"

namespace {

mbed::InterruptIn button(BUTTON_PIN, PullUp);  // 1 when not pressed; 0 when pressed
mbed::Timeout     debounce;
volatile uint32_t pressCount   = 0; // effective press count 
uint32_t          handledCount = 0; // handled press count
void (*volatile wakeHook)()    = nullptr;

void onDebounceElapsed();

// 1. attach the falling edge interrupt
void onFallingEdge() { debounce.attach(&onDebounceElapsed, std::chrono::milliseconds(cfg::BUTTON_DEBOUNCE_MS)); }
// a 30ms timer is hooked to this interrupt

// 2. after falling edge, wait for 30 ms again: only if still 0, it's a valid press.
// (in case of bounce)
void onDebounceElapsed() {
  if (button.read() == 0) { // read again when bounce has done
    core_util_atomic_incr_u32(&pressCount, 1); // effective press count + 1
    void (*hook)() = wakeHook;
    if (hook != nullptr) {
      hook(); // wake up the main loop: wakeOnButton() -> wakeFlags.set(WAKE_BUTTON)
    }
  }
}

}  // namespace

void buttonBegin() { button.fall(&onFallingEdge); } // button interrupt attached to the falling edge

void buttonSetWakeHook(void (*hook)()) { wakeHook = hook; }

bool buttonTakePress() {
  const uint32_t count = core_util_atomic_load_u32(&pressCount);
  if (count == handledCount) {
    return false;
  }
  handledCount = count;
  return true;
}

/*
 * =========================================================================================
 *                          BUTTON DEBOUNCE & DISPATCH TIMELINE
 * =========================================================================================
 *
 *  Physical Event:
 *    User pushes physical button down
 *          |
 *          v (Signal transition: 1 -> 0, Falling Edge)
 *
 *  [Hardware GPIO Interrupt]
 *     |
 *     +--> onFallingEdge()
 *             |
 *             +--> Arm a single-shot hardware timer (30ms debounce window)
 *             +--> Return from ISR immediately (< 1 us overhead)
 *
 *          ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 *          [30ms elapse: mechanical bouncing and switch contact settle]
 *          ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 *
 *  [Hardware Timeout Interrupt]
 *     |
 *     +--> onDebounceElapsed()
 *             |
 *             +-- Check: button.read() == 0 ? (still pressed? discard glitches)
 *             |      |
 *             |      +-- YES (Valid press confirmed):
 *             |            |
 *             |            +-- core_util_atomic_incr_u32(&pressCount, 1)
 *             |            +-- wakeHook()
 *             |                  |
 *             |                  v
 *             |             wakeFlags.set(WAKE_BUTTON)  <-- Unblocks RTOS event loop
 *             |
 *             +-- NO: Glitch/spike detected, ignore and do nothing.
 *
 *  [Main Thread Loop]
 *     |
 *     +--> CPU wakes up from sleepUntilWork()
 *     |
 *     +--> buttonTakePress()
 *             |
 *             +-- atomic_load(pressCount) != handledCount ?
 *             +-- Update handledCount = pressCount
 *             +-- Return true  ===> Consume event, trigger alarm/alert logic
 *
 * =========================================================================================
 */