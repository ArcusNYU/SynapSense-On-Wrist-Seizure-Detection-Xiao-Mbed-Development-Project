// Classifier: window scoring, persistence check, confidence, the state machine, and the review at the
// start of cooldown.
//
// Pure logic in standard C++: the caller passes the time in milliseconds and no hardware clock is read,
// so it can be tested on a computer with synthetic data.
// Usage: call update() once per window, tick() on every main-loop pass, and onButton() when the button is
// pressed. Each returns at most one event, which the main program turns into a BLE message and an LED change.
#pragma once

#include <stdint.h>

#include "config.h"
#include "detect/template.h"
#include "types.h"

// ------------------------------------------------------------ Window scoring, exposed separately for testing

// 0 below lo, 1 above hi, linear in between
float rampScore(float x, float lo, float hi);

// Intensity score S_I: weighted average of the acc_rms, var_rate and gyro_rms scores
float intensityScore(const FeatureVector& features);

// Rhythm score S_R: trapezoid score of the dominant frequency, full score at 4–8 Hz
float rhythmScore(float domFreq);

// Window score S = sqrt(S_I × S_R); 0 if the candidate gate did not pass. The geometric mean needs both
// intensity and rhythm to be high.
float windowScore(const FeatureVector& features);

// ------------------------------------------------------------ Classifier

// Everything the classifier learns from button outcomes: S_POS and the positive and negative templates.
// Plain data, so the main program can keep it in non-volatile memory across restarts.
struct LearnedState {
  float         sPos = cfg::S_POS_INITIAL;
  TemplateStore positive;
  TemplateStore negative;
};

// Details of the latest window's decision: the counts that drive the state machine and the confidence
struct WindowReport {
  float   score       = 0.0f;   // window score S
  bool    hit         = false;  // hit: passed the candidate gate and S ≥ S_POS
  bool    ongoing     = false;  // still convulsing: passed the gate and dom_freq ≥ RESET_FREQ_HZ; used after an alarm to detect its end
  uint8_t hits        = 0;      // hits among the last 10 windows
  uint8_t ongoings    = 0;      // "still convulsing" windows among the last 10
  uint8_t required    = 0;      // hits needed to trigger now: 7, relaxed to 6 or tightened to 9 by the templates
  uint8_t confidence  = 0;      // confidence 0–100, reported to the phone only, not used for triggering
  float   simPositive = 0.0f;   // best similarity of the current event to a positive template (past alarms)
  float   simNegative = 0.0f;   // best similarity of the current event to a negative template (past cancels)
};

class Classifier {
 public:
  // Reset: enter monitoring, clear the history and templates, and restore the initial S_POS
  void begin();

  // What has been learned so far. The main program saves it after every review (Cancelled or Cold event)
  LearnedState learned() const;

  // Bring back a saved state after begin(). An S_POS outside its limits falls back to S_POS_INITIAL
  void restore(const LearnedState& learned);

  // Call once for each new window
  DetectionEvent update(const FeatureVector& features, uint32_t nowMs);

  // Call on every main-loop pass. Runs three timers: the 5 s cancel window, the alarm time limit, and
  // cooldown (120 s after an alarm, 5 s after a cancel)
  DetectionEvent tick(uint32_t nowMs);

  // Milliseconds until tick() can next produce an event, or UINT32_MAX when no timer is running.
  // The main loop uses it to decide how long it may sleep.
  uint32_t msUntilTick(uint32_t nowMs) const;

  // Button press. Only acts during a pre-alert; ignored otherwise
  DetectionEvent onButton(uint32_t nowMs);

  // Data was interrupted (the IMU was re-initialized). Clears the history while monitoring or confirming;
  // a pre-alert or alarm carries on
  void onDataGap();

  State state() const { return state_; }
  bool  inEvent() const { return state_ == State::PreAlert || state_ == State::Alarm; }
  float sPos() const { return sPos_; }
  const WindowReport& lastWindow() const { return report_; }
  size_t positiveTemplates() const { return templates_.positiveCount(); }
  size_t negativeTemplates() const { return templates_.negativeCount(); }

 private:
  struct WindowRecord {
    float    score   = 0.0f;
    bool     hit     = false;
    bool     ongoing = false;
  };

  void           pushHistory(const WindowRecord& record);
  void           clearHistory();
  void           refreshReport(const WindowRecord& latest);
  uint8_t        computeConfidence(float simPositive, float simNegative) const;
  DetectionEvent finishEvent(uint32_t nowMs);
  void           adaptSPos(bool alarmed);
  void           enterCooldown(uint32_t nowMs, bool alarmed);
  uint16_t       secondsSincePreAlert(uint32_t nowMs) const;

  State    state_ = State::Init;
  float    sPos_  = cfg::S_POS_INITIAL;
  uint16_t alarmCount_ = 0;

  WindowRecord history_[cfg::HISTORY_LEN];
  uint8_t      historyCount_ = 0;
  uint8_t      historyNext_  = 0;
  WindowReport report_;

  uint32_t preAlertStartMs_ = 0;
  uint32_t alarmStartMs_    = 0;
  uint32_t cooldownStartMs_ = 0;
  uint32_t cooldownMs_      = cfg::COOLDOWN_MS;  // COOLDOWN_MS after an alarm, CANCEL_COOLDOWN_MS after a cancel

  TemplateMemory templates_;  // the current candidate and the learned positive and negative templates
};
