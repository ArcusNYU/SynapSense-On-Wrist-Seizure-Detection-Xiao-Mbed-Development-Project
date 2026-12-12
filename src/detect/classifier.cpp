#include "detect/classifier.h"

#include <math.h>

#include "detect/dsp.h"

// ------------------------------------------------------------ Window scoring

float rampScore(float x, float lo, float hi) { return dsp::clamp((x - lo) / (hi - lo), 0.0f, 1.0f); }

float intensityScore(const FeatureVector& f) {
  return cfg::WEIGHT_ACC_RMS * rampScore(f.accRms, cfg::ACC_RMS_LO_G, cfg::ACC_RMS_HI_G) +
         cfg::WEIGHT_VAR_RATE * rampScore(f.varRate, cfg::VAR_RATE_LO_GPS, cfg::VAR_RATE_HI_GPS) +
         cfg::WEIGHT_GYRO_RMS * rampScore(f.gyroRms, cfg::GYRO_RMS_LO_DPS, cfg::GYRO_RMS_HI_DPS);
}

float rhythmScore(float domFreq) {
  if (domFreq <= cfg::DOM_FREQ_ZERO_LO_HZ || domFreq >= cfg::DOM_FREQ_ZERO_HI_HZ) {
    return 0.0f;
  }
  if (domFreq < cfg::DOM_FREQ_FULL_LO_HZ) {
    return rampScore(domFreq, cfg::DOM_FREQ_ZERO_LO_HZ, cfg::DOM_FREQ_FULL_LO_HZ);
  }
  if (domFreq > cfg::DOM_FREQ_FULL_HI_HZ) {
    return 1.0f - rampScore(domFreq, cfg::DOM_FREQ_FULL_HI_HZ, cfg::DOM_FREQ_ZERO_HI_HZ);
  }
  return 1.0f;
}

float windowScore(const FeatureVector& f) {
  if (!f.gatePassed) {
    return 0.0f;
  }
  return sqrtf(intensityScore(f) * rhythmScore(f.domFreq));
}

// ------------------------------------------------------------ Classifier

void Classifier::begin() {
  *this = Classifier();
  state_ = State::Monitor;
}

LearnedState Classifier::learned() const {
  LearnedState learned;
  learned.sPos     = sPos_;
  learned.positive = templates_.positive();
  learned.negative = templates_.negative();
  return learned;
}

void Classifier::restore(const LearnedState& learned) {
  const bool inLimits = learned.sPos >= cfg::S_POS_MIN && learned.sPos <= cfg::S_POS_MAX;
  sPos_ = inLimits ? learned.sPos : cfg::S_POS_INITIAL;
  templates_.restore(learned.positive, learned.negative);
}

DetectionEvent Classifier::update(const FeatureVector& features, uint32_t nowMs) {
  WindowRecord record;
  record.score   = windowScore(features);
  record.hit     = features.gatePassed && record.score >= sPos_;
  record.ongoing = features.gatePassed && features.domFreq >= cfg::RESET_FREQ_HZ;
  pushHistory(record);

  // Hit windows are added to the current candidate's template vector; the first hit while monitoring
  // starts a new candidate. Nothing is learned during cooldown.
  if (record.hit && state_ != State::Cooldown) {
    if (state_ == State::Monitor) {
      templates_.clearCandidate();
    }
    templates_.addHit(features, record.score);
  }
  refreshReport(record);

  DetectionEvent event;
  switch (state_) {
    case State::Monitor:
    case State::Confirm:
      if (report_.hits == 0) {
        state_ = State::Monitor;
        templates_.clearCandidate();
      } else if (report_.hits >= report_.required) {
        state_           = State::PreAlert;
        preAlertStartMs_ = nowMs;
        event.type       = EventType::PreAlert;
        event.confidence = report_.confidence;
      } else {
        state_ = State::Confirm;
      }
      break;

    case State::Alarm:
      // Hysteresis: the end condition differs from the trigger. Triggering needs 7 hits in 10 windows;
      // ending needs the "still convulsing" count to drop to 2 or fewer
      if (report_.ongoings <= cfg::N_RESET) {
        event = finishEvent(nowMs);
      }
      break;

    case State::Init:
    case State::PreAlert:  // data is ignored in a pre-alert: unless cancelled it becomes an alarm, as the wearer may be unable to respond
    case State::Cooldown:
      break;
  }
  return event;
}

DetectionEvent Classifier::tick(uint32_t nowMs) {
  DetectionEvent event;
  switch (state_) {
    case State::PreAlert:
      if (nowMs - preAlertStartMs_ >= cfg::CANCEL_WINDOW_MS) {
        state_        = State::Alarm;
        alarmStartMs_ = nowMs;
        if (alarmCount_ < UINT16_MAX) {
          ++alarmCount_;
        }
        event.type       = EventType::Alarm;
        event.confidence = report_.confidence;
        event.alarmCount = alarmCount_;
      }
      break;

    case State::Alarm:
      if (nowMs - alarmStartMs_ >= cfg::ALARM_MAX_MS) {
        event = finishEvent(nowMs);
      }
      break;

    case State::Cooldown:
      if (nowMs - cooldownStartMs_ >= cooldownMs_) {
        state_ = State::Monitor;
        clearHistory();
        templates_.clearCandidate();
      }
      break;

    case State::Init:
    case State::Monitor:
    case State::Confirm:
      break;
  }
  return event;
}

uint32_t Classifier::msUntilTick(uint32_t nowMs) const {
  uint32_t startMs  = 0;
  uint32_t lengthMs = 0;
  switch (state_) {
    case State::PreAlert:
      startMs  = preAlertStartMs_;
      lengthMs = cfg::CANCEL_WINDOW_MS;
      break;
    case State::Alarm:
      startMs  = alarmStartMs_;
      lengthMs = cfg::ALARM_MAX_MS;
      break;
    case State::Cooldown:
      startMs  = cooldownStartMs_;
      lengthMs = cooldownMs_;
      break;
    case State::Init:
    case State::Monitor:
    case State::Confirm:
      return UINT32_MAX;
  }
  const uint32_t elapsedMs = nowMs - startMs;
  return elapsedMs >= lengthMs ? 0 : lengthMs - elapsedMs;
}

DetectionEvent Classifier::onButton(uint32_t nowMs) {
  DetectionEvent event;
  if (state_ != State::PreAlert) {
    return event;
  }
  event.type     = EventType::Cancelled;
  event.elapsedS = secondsSincePreAlert(nowMs);
  enterCooldown(nowMs, false);
  return event;
}

void Classifier::onDataGap() {
  if (state_ == State::Monitor || state_ == State::Confirm) {
    state_ = State::Monitor;
    clearHistory();
    templates_.clearCandidate();
  }
}

// ------------------------------------------------------------ Internal

void Classifier::pushHistory(const WindowRecord& record) {
  history_[historyNext_] = record;
  historyNext_           = static_cast<uint8_t>((historyNext_ + 1) % cfg::HISTORY_LEN);
  if (historyCount_ < cfg::HISTORY_LEN) {
    ++historyCount_;
  }
}

void Classifier::clearHistory() {
  historyCount_ = 0;
  historyNext_  = 0;
  report_       = WindowReport();
}

void Classifier::refreshReport(const WindowRecord& latest) {
  report_         = WindowReport();
  report_.score   = latest.score;
  report_.hit     = latest.hit;
  report_.ongoing = latest.ongoing;

  for (uint8_t i = 0; i < historyCount_; ++i) {
    const WindowRecord& r = history_[i];
    if (r.hit) {
      ++report_.hits;
    }
    if (r.ongoing) {
      ++report_.ongoings;
    }
  }

  // Confirmation: compare with the learned templates to set how many hits this event needs
  report_.simPositive = templates_.similarityToPositive();
  report_.simNegative = templates_.similarityToNegative();
  report_.required    = cfg::N_TRIGGER;
  if (report_.simPositive >= cfg::TEMPLATE_MATCH_SIM) {
    report_.required = cfg::N_TRIGGER_RELAXED;
  } else if (report_.simNegative >= cfg::TEMPLATE_MATCH_SIM) {
    report_.required = cfg::N_TRIGGER_STRICT;
  }
  report_.confidence = computeConfidence(report_.simPositive, report_.simNegative);
}

uint8_t Classifier::computeConfidence(float simPositive, float simNegative) const {
  // Mean score of the last 10 windows; while there are fewer than 10, the missing ones count as 0
  float scoreSum = 0.0f;
  for (uint8_t i = 0; i < historyCount_; ++i) {
    scoreSum += history_[i].score;
  }
  float confidence = 100.0f * scoreSum / static_cast<float>(cfg::HISTORY_LEN);

  // Template correction: add points for resembling past alarms, subtract for resembling past cancels
  const float pos = dsp::clamp((simPositive - cfg::SIM_RAMP_START) / cfg::SIM_RAMP_WIDTH, 0.0f, 1.0f);
  const float neg = dsp::clamp((simNegative - cfg::SIM_RAMP_START) / cfg::SIM_RAMP_WIDTH, 0.0f, 1.0f);
  confidence += cfg::CONF_BONUS_MAX * pos - cfg::CONF_PENALTY_MAX * neg;
  return static_cast<uint8_t>(lroundf(dsp::clamp(confidence, 0.0f, 100.0f)));
}

DetectionEvent Classifier::finishEvent(uint32_t nowMs) {
  DetectionEvent event;
  event.type     = EventType::Cold;
  event.elapsedS = secondsSincePreAlert(nowMs);
  enterCooldown(nowMs, true);
  return event;
}

void Classifier::adaptSPos(bool alarmed) {
  // Threshold adaptation: only S_POS changes, by at most S_POS_STEP per event, clamped to its limits.
  // Must run before the template review clears the candidate
  if (!alarmed) {
    sPos_ = dsp::clamp(sPos_ + cfg::S_POS_STEP, cfg::S_POS_MIN, cfg::S_POS_MAX);
  } else if (templates_.hasCandidate() && templates_.candidateMeanScore() < sPos_ + cfg::S_POS_MARGIN) {
    sPos_ = dsp::clamp(sPos_ - cfg::S_POS_STEP, cfg::S_POS_MIN, cfg::S_POS_MAX);
  }
}

void Classifier::enterCooldown(uint32_t nowMs, bool alarmed) {
  // Review, done the moment cooldown starts; it takes tens of microseconds, whatever the cooldown length.
  // alarmed is true for an alarm that was not cancelled, false for a pre-alert cancelled with the button.
  adaptSPos(alarmed);
  templates_.review(alarmed);
  state_           = State::Cooldown;
  cooldownStartMs_ = nowMs;
  cooldownMs_      = alarmed ? cfg::COOLDOWN_MS : cfg::CANCEL_COOLDOWN_MS;
}

uint16_t Classifier::secondsSincePreAlert(uint32_t nowMs) const {
  const uint32_t seconds = (nowMs - preAlertStartMs_) / 1000;
  return seconds > UINT16_MAX ? UINT16_MAX : static_cast<uint16_t>(seconds);
}
