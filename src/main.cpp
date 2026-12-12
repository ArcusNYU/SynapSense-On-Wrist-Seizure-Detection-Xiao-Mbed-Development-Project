#include <Arduino.h>
#include <mbed.h>

#include "acquire/imu_driver.h"
#include "acquire/sample_buffer.h"
#include "ble/ble_link.h"
#include "ble/message.h"
#include "config.h"
#include "detect/classifier.h"
#include "detect/features.h"
#include "system/battery.h"
#include "system/button.h"
#include "system/health.h"
#include "system/led.h"
#include "system/storage.h"
#include "types.h"

namespace {

// Waiting for the phone in setup(): each blePoll() call sleeps at most this long and returns early on any
// BLE event.
constexpr uint32_t WAIT_PERIOD_MS = 5000;

// ============================================================ A. Global Initialization

// 1) interrupt flags
constexpr uint32_t WAKE_IMU    = 1u << 0; // assign imu interrupt -> 0th
constexpr uint32_t WAKE_BUTTON = 1u << 1; // assign button interrupt -> 1st
rtos::EventFlags   wakeFlags; // set by the IMU and button interrupts, waited on by sleepUntilWork()

// 2) Instances
Classifier    classifier;
SampleBuffer  sampleBuffer;   // 32s raw IMU data (20 kB)
// Snapshot: when an [ALARM] is declared, the last 32 s of raw IMU data in sampleBuffer are copied here
// together with the alarm time and number (course step 6: timestamp the event and keep a short piece of
// sensor data). It lives in RAM only and is overwritten by the next alarm.
EventSnapshot snapshot;       // last alarm snapshot (20 kB)
ImuSample     batch[cfg::FIFO_MAX_READ_SETS]; //FIFO_MAX_READ_SETS: 128
ImuSample     window[cfg::WINDOW_SAMPLES]; //WINDOW_SAMPLES: 208 -> 4s

// 3) IMU status
bool     imuOnline       = false;

// 4) Timers
uint32_t lastImuDataMs   = 0;  // last time read data from IMU
uint32_t lastImuPollMs   = 0;  // last time poll FIFO
uint32_t lastImuRetryMs  = 0;  // last time try to initialize IMU
size_t   pendingSamples  = 0;  // number of new samples after last window calculation
uint32_t nextSelfCheckMs = 0;  // next self check time
// uint32_t debugLines      = 0;  // number of debug lines printed

// ============================================================ B. Output

// communication: BLE (Serial debug output is commented out)
// void logLine(const char* text) {
//   if (Serial) {
//     Serial.println(text);
//   }
// }

void send(const Message& message) {
  /* const bool delivered = */ bleSend(message.text);
  // if (Serial) {
  //   Serial.print(delivered ? "BLE> " : "BLE (no phone)> ");
  //   Serial.println(message.text);
  // }
}

// LED priority:
// seizure pre-alert(red fast blink) > seizure alarm(red slow blink) >
// status fault(yellow blink) > ble lost(blue blink) > normal monitoring(green steady)
LedMode chooseLedMode() {
  if (classifier.state() == State::PreAlert) {
    return LedMode::PreAlert;
  }
  if (classifier.state() == State::Alarm) {
    return LedMode::Alarm;
  }
  if (healthHasFault()) {
    return LedMode::Fault;
  }
  if (!bleIsReady()) {
    return LedMode::MonitoringBleLost;
  }
  return LedMode::Monitoring;
}

// Event Handling: sending message, taking snapshot, and saving what the review has learned
void handleEvent(const DetectionEvent& event, uint32_t now) {
  switch (event.type) {
    case EventType::None:
      return;
    case EventType::PreAlert:
      send(makePreAlertMessage(event.confidence));
      break;
    case EventType::Cancelled:
      send(makeCancelMessage(event.elapsedS));
      break;
    case EventType::Alarm:
      // Snapshot: freeze the raw data around the alarm before anything else happens.
      takeSnapshot(sampleBuffer, snapshot, now, event.alarmCount);
      send(makeAlarmMessage(event.alarmCount, event.confidence));
      break;
    case EventType::Cold:
      send(makeColdMessage(event.elapsedS));
      break;
  }
  ledSetMode(chooseLedMode());  // immediately change the LED mode, wait for the next loop

  // A cancel or the end of an alarm has just run the review: keep S_POS and the templates across restarts
  if (event.type == EventType::Cancelled || event.type == EventType::Cold) {
    storageSave(classifier.learned());
  }
}

// ### Serial:print window report when connected to USB
// void printWindow(uint32_t now, const FeatureVector& f) {
//   if (!cfg::DEBUG_PRINT_WINDOWS || !Serial) {
//     return;
//   }
//   if (debugLines++ % cfg::DEBUG_HEADER_EVERY == 0) {
//     Serial.println("    t[s] acc[g] var[g/s] gyro[dps] gate f[Hz]    S hit hits/req on  st conf S_POS");
//   }
//   const WindowReport& r = classifier.lastWindow();
//   char line[128];
//   snprintf(line, sizeof(line), "%8.1f %6.3f %8.2f %9.1f %4d %5.2f %4.2f %3d %4u/%-3u %2u %s %4u %5.2f",
//            now / 1000.0f, f.accRms, f.varRate, f.gyroRms, f.gatePassed ? 1 : 0, f.domFreq, r.score, r.hit ? 1 : 0,
//            static_cast<unsigned>(r.hits), static_cast<unsigned>(r.required), static_cast<unsigned>(r.ongoings),
//            stateName(classifier.state()), static_cast<unsigned>(r.confidence), classifier.sPos());
//   Serial.println(line);
// }

// ============================================================ C. Acquisition & Detection

// 1) IMU Initialization:
// imuBegin() -> healthSetImuDown() -> sampleBuffer.clear() -> pendingSamples = 0 
// -> timestamp reset -> classifier.onDataGap() -> return ok
bool startImu(uint32_t now) {
  const bool ok = imuBegin();
  healthSetImuDown(!ok);
  sampleBuffer.clear();
  pendingSamples = 0;
  lastImuDataMs  = now;
  lastImuPollMs  = now;
  lastImuRetryMs = now;
  classifier.onDataGap();
  return ok;
}

// 2) Service IMU:
void processWindows(uint32_t now) {
  // Limit the number of pending samples to avoid overflow:
  const size_t maxPending = cfg::BUFFER_SAMPLES - cfg::WINDOW_SAMPLES;
  if (pendingSamples > maxPending) {
    pendingSamples = maxPending;
  }

  // calculate the windows in chronological order:
  // (sliding window algorithm)
  while (pendingSamples >= cfg::HOP_SAMPLES) {
    pendingSamples -= cfg::HOP_SAMPLES;
    if (!sampleBuffer.copyLatest(window, cfg::WINDOW_SAMPLES, pendingSamples)) {
      continue;  // wait for more samples when just powered on
    }
    const FeatureVector features = extractFeatures(window, cfg::WINDOW_SAMPLES);
    handleEvent(classifier.update(features, now), now);
    // printWindow(now, features);
  }
}

void serviceImu(uint32_t now) {
  // step a: IMU Retry
  if (!imuOnline) {
    if (now - lastImuRetryMs >= cfg::IMU_RETRY_MS) {
      imuOnline = startImu(now); // try restart IMU
      // logLine(imuOnline ? "IMU recovered" : "IMU retry failed");
    }
    return;
  }

  //step b: Polling Timestamp Reset & Timeout Check(Bottom Mechanism)
  const bool interrupted = imuTakeDataReady();
  if (!interrupted && now - lastImuPollMs < cfg::IMU_POLL_TIMEOUT_MS) {
    return;
  } // use poll timeout to avoid missing interrupt
  lastImuPollMs = now;

  // step c: Read FIFO
  const ImuBatch result = imuReadFifo(batch, cfg::FIFO_MAX_READ_SETS);
  // fallback 1: data clipping
  if (result.clipped >= cfg::CLIP_SETS_FOR_FAULT) {
    healthNoteClipping(); // note clipping when values in FIFO exceed the IMU sensor limit = IMU fault
  } 
  // fallback 2: data loss
  if (result.sampleLoss) {
    healthNoteSampleLoss();
    sampleBuffer.clear();   // clear the buffer when data loss
    pendingSamples = 0;     // reset the pending samples
    classifier.onDataGap(); // notify the classifier that data is lost
    lastImuDataMs = now;    // reset the timestamp (to avoid being misjudged as IMU no response)
    // logLine("IMU samples lost, FIFO restarted");
  }
  // step d: Push data to buffer
  if (result.ok && result.count > 0) {
    lastImuDataMs = now;
    sampleBuffer.push(batch, result.count); // add read data into circular buffer
    pendingSamples += result.count;
    processWindows(now); // core processing
  } else if (now - lastImuDataMs >= cfg::IMU_STALL_MS) { // fallback 3: IMU stalled
    imuOnline = false;
    healthSetImuDown(true);
    classifier.onDataGap();
    lastImuRetryMs = now;
    // logLine("IMU stalled");
  }
}

// ============================================================ D. Self-Status Check

void runSelfCheck(uint32_t now) {
  nextSelfCheckMs              = now + cfg::SELF_CHECK_PERIOD_MS; // pre-calculate the next self-check time
  const SelfCheckReport report = healthRunSelfCheck();
  send(report.batteryLow ? makeBatteryLowMessage() : makeBatteryMessage(report.batteryPercent));
  if (report.imuFault) {
    send(makeFailImuMessage());
  }
  // if (Serial) {
  //   char line[64];
  //   snprintf(line, sizeof(line), "self-check: battery %.2f V%s, templates +%u/-%u", report.batteryVolts,
  //            batteryOnUsbPower() ? " (USB)" : "", static_cast<unsigned>(classifier.positiveTemplates()),
  //            static_cast<unsigned>(classifier.negativeTemplates()));
  //   Serial.println(line);
  // }
}

void serviceSelfCheck(uint32_t now) {
  if (static_cast<int32_t>(now - nextSelfCheckMs) < 0) {
    return;
  }
  if (classifier.inEvent()) {
    nextSelfCheckMs = now + cfg::SELF_CHECK_PERIOD_MS;  // skip self-check message during event
    return;
  }
  runSelfCheck(now);
}

// ============================================================ E. Sleep

// [ISR]:
// (using EventFlags defined on 0th and 1st bit)
void wakeOnImu() { wakeFlags.set(WAKE_IMU); }
void wakeOnButton() { wakeFlags.set(WAKE_BUTTON); }

// [Sleep Schedule]
// how many milliseconds until the next task:
// IMU bottom polling or retry, classifier timer, self-check, take the nearest one
// wrap around:
uint32_t msUntil(uint32_t deadlineMs, uint32_t now) {
  const int32_t leftMs = static_cast<int32_t>(deadlineMs - now);
  return leftMs > 0 ? static_cast<uint32_t>(leftMs) : 0;
}
// EDF - earliest deadline first:
uint32_t msUntilNextWork(uint32_t now) {
  if (imuOnline && imuDataWaiting()) {
    return 0;  // WARNING!: keep the current read until empty in case of dead lock
  }
  const uint32_t candidates[] = {
      // IMU bottom polling or retry:
      // if IMU online: wait time = lastIMU poll time + timeout
      // if IMU offline: wait time = lastIMU retry time + retry interval
      msUntil(imuOnline ? lastImuPollMs + cfg::IMU_POLL_TIMEOUT_MS : lastImuRetryMs + cfg::IMU_RETRY_MS, now),
      // self-check: (every 30 seconds)
      msUntil(nextSelfCheckMs, now),
      // classifier timer: (pre-alarm 5 seconds)
      classifier.msUntilTick(now),
  };
  uint32_t waitMs = candidates[0];
  for (const uint32_t candidate : candidates) {
    if (candidate < waitMs) {
      waitMs = candidate;
    }
  }
  return waitMs;
}

// [Sleep Until Work]
void sleepUntilWork() {
  const uint32_t waitMs = msUntilNextWork(millis());
  if (waitMs == 0) {
    return;
  }
  if (bleIsConnecting()) { // phone connected but not subscribed yet: first connection or a reconnect
    blePoll(waitMs);
  } else {
    wakeFlags.wait_any_for(WAKE_IMU | WAKE_BUTTON, rtos::Kernel::Clock::duration_u32(waitMs));
  }
}

// wait for phone to connect and subscribe in LightBlue:
void waitForPhone() {
  // uint32_t lastLogMs = millis() - WAIT_PERIOD_MS;
  while (!bleIsReady()) {
    // if (millis() - lastLogMs >= WAIT_PERIOD_MS) {
    //   lastLogMs = millis();
    //   logLine("waiting for phone: connect and subscribe in LightBlue");
    // }
    blePoll(WAIT_PERIOD_MS);  // sleep when no BLE event
  }
}

}  // namespace


// ============================================================ [MAIN] Program Entry

void setup() {
  // INIT LED
  ledBegin();
  ledSetMode(LedMode::WaitingForPhone); // blue slow blink
  // Serial.begin(cfg::SERIAL_BAUD);  // optional

  // INIT interrupt hooks: IMU and Button
  imuSetWakeHook(&wakeOnImu);
  buttonSetWakeHook(&wakeOnButton);
  buttonBegin(); // button interrupt attached to the falling edge

  // INIT battery monitor
  batteryBegin(); // p0.14 low & sample capacitor charging -> enable voltage measurement

  // INIT classifier, then bring back what it learned before the last restart
  classifier.begin(); // Object `classifier` initialization & set state to `Monitor`
  LearnedState learned;
  if (storageLoad(learned)) {
    classifier.restore(learned);
  }

  // INIT BLE
  if (bleBegin()) {
    waitForPhone();
  }
  // else {
  //   logLine("BLE init failed, monitoring without phone");
  // }

  ledSetMode(LedMode::Initializing);// blue steady
  const uint32_t now = millis();         // init timestamp

  // INIT IMU:
  imuOnline          = startImu(now);    // start IMU polling
  // logLine(imuOnline ? "IMU ready" : "IMU init failed");
  send(makeInitMessage(imuOnline));

  // RUN self-check:
  runSelfCheck(now);
  ledSetMode(chooseLedMode());     // commonly green steady
}

void loop() {
  const uint32_t now = millis();
  blePoll();
  serviceImu(now);  // acquire -> window -> feature -> classifier, same in normal and event periods
  handleEvent(classifier.tick(now), now);  // cancel window, alarm limit, cool down timer (5 seconds)
  if (buttonTakePress()) {
    handleEvent(classifier.onButton(now), now);
  } // button press: handle event immediately
  serviceSelfCheck(now);             // read battery, summarize faults, then clear sample loss and clipping faults
  ledSetMode(chooseLedMode()); // update LED mode based on current state
  sleepUntilWork();                 // wait for next work
}

// Procedure of SynapSense main program:
//
//  setup()  runs once
//  +----------------------------------------------------------------------------------+
//  | init LED, IMU/button wake hooks, button, battery monitor, classifier             |
//  | storageLoad()        restore S_POS and templates saved in Flash                  |
//  +----------------------------------------------------------------------------------+
//                                            |
//                                            v
//  +----------------------------------------------------------------------------------+
//  | bleBegin()           start advertising                                           |
//  | waitForPhone()       sleep in blePoll() until the phone subscribes               |
//  +----------------------------------------------------------------------------------+
//                                            |
//                                            v
//  +----------------------------------------------------------------------------------+
//  | startImu()  ->  send [INIT] PASS/FAIL  ->  runSelfCheck()  ->  LED               |
//  +----------------------------------------------------------------------------------+
//                                            |
//                                            v
//  loop()  one pass per wake-up
//  +----------------------------------------------------------------------------------+
//  | blePoll()            handle BLE events: connect, disconnect, subscribe, ...      |<-----+
//  +----------------------------------------------------------------------------------+      |
//                                            |                                               |
//                                            v                                               |
//  +----------------------------------------------------------------------------------+      |
//  | serviceImu()         acquisition and detection, when INT1 fired or the 1.5 s     |      |
//  |                      fallback poll is due (IMU offline: retry every 5 s)         |      |
//  |                                                                                  |      |
//  |    imuReadFifo()          read one batch from the FIFO (normally 52 sets = 1 s)  |      |
//  |         |                                                                        |      |
//  |         v                                                                        |      |
//  |    sampleBuffer.push()    append the raw batch to the 32 s ring buffer           |      |
//  |         |                                                                        |      |
//  |         v                                                                        |      |
//  |    processWindows()       once per 52 new sets (1 s hop):                        |      |
//  |      copyLatest()         copy the latest 208 sets (4 s) into window             |      |
//  |         |                                                                        |      |
//  |         v                                                                        |      |
//  |      extractFeatures()    acc_rms, var_rate, gyro_rms -> gate -> dom_freq        |      |
//  |         |                                                                        |      |
//  |         v                                                                        |      |
//  |      classifier.update()  score S, hit, 10-window history, state machine         |      |
//  |         |                                                                        |      |
//  |         v                                                                        |      |
//  |      handleEvent()        send [PRE] or [COLD], update LED; save after [COLD]    |      |
//  +----------------------------------------------------------------------------------+      |
//                                            |                                               |
//                                            v                                               |
//  +----------------------------------------------------------------------------------+      |
//  | classifier.tick()  ->  handleEvent()                                             |      |
//  |                      pre-alert for 5 s: snapshot + [ALARM]                       |      |
//  |                      alarm for 2 min: [COLD] and save; cooldown over: monitor    |      |
//  +----------------------------------------------------------------------------------+      |
//                                            |                                               |
//                                            v                                               |
//  +----------------------------------------------------------------------------------+      |
//  | button pressed?  --yes-->  classifier.onButton()  ->  handleEvent()              |      |
//  |                      only during pre-alert: [CANCEL], cooldown, save             |      |
//  +----------------------------------------------------------------------------------+      |
//                                            |                                               |
//                                            v                                               |
//  +----------------------------------------------------------------------------------+      |
//  | serviceSelfCheck()   every 30 s, skipped during an event: [BATTERY], [FAIL] IMU  |      |
//  +----------------------------------------------------------------------------------+      |
//                                            |                                               |
//                                            v                                               |
//  +----------------------------------------------------------------------------------+      |
//  | ledSetMode()         pre-alert > alarm > fault > BLE lost > monitoring           |      |
//  +----------------------------------------------------------------------------------+      |
//                                            |                                               |
//                                            v                                               |
//  +----------------------------------------------------------------------------------+      |
//  | sleepUntilWork()     sleep until INT1, the button or the nearest deadline        |      |
//  |                      (phone connecting: sleep in blePoll() instead)              |      |
//  +----------------------------------------------------------------------------------+      |
//                                            |                                               |
//                                            +-----------------------------------------------+
